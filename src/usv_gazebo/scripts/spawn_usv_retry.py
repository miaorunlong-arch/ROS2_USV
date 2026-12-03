#!/usr/bin/env python3
"""Spawn the USV into Gazebo with waiting and retries.

Why this exists
---------------
gazebo_ros's stock ``spawn_entity.py`` is one-shot: if the Gazebo world has
not finished loading when it calls the spawn service, the call fails and the
node exits immediately -- leaving no model in Gazebo. This is the cause of
"model missing after restart". This node instead:

  1. waits for the latched /robot_description topic,
  2. waits for the /spawn_entity and /gazebo/get_entity_state services,
  3. skips if the entity already exists (idempotent),
  4. retries the spawn until the entity is confirmed present, or times out.

Topics / services
-----------------
  subscribe : /robot_description          std_msgs/String   (transient_local)
  service   : /spawn_entity               gazebo_msgs/srv/SpawnEntity
              /gazebo/get_entity_state    gazebo_msgs/srv/GetEntityState
"""
import sys
import time

import rclpy
from gazebo_msgs.srv import GetEntityState, SpawnEntity
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import String


class SpawnWithRetry(Node):
    def __init__(self):
        super().__init__('spawn_usv_retry')

        self.declare_parameter('entity_name', 'usv')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('z', 0.28)
        self.declare_parameter('timeout', 90.0)

        self.entity_name = str(self.get_parameter('entity_name').value)
        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.z = float(self.get_parameter('z').value)
        self.timeout = float(self.get_parameter('timeout').value)

        self.robot_xml = None
        # /robot_description is latched (transient_local), so use a matching
        # QoS profile or the subscription may miss the single published frame.
        desc_qos = QoSProfile(
            depth=10,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.desc_sub = self.create_subscription(
            String, '/robot_description', self._on_desc, desc_qos)

        # gazebo_ros factory 与 state 插件的命名空间在不同版本不一致，
        # 与驱动节点同样策略：注册多个候选，哪个 ready 用哪个。
        self.spawn_clients = [
            self.create_client(SpawnEntity, '/spawn_entity'),
            self.create_client(SpawnEntity, '/gazebo/spawn_entity'),
        ]
        self.state_clients = [
            self.create_client(GetEntityState, '/gazebo/get_entity_state'),
            self.create_client(GetEntityState, '/get_entity_state'),
        ]

    def _on_desc(self, msg):
        if msg.data:
            self.robot_xml = msg.data

    def _call_sync(self, client, req, timeout=2.0):
        """Call a service synchronously, driving this node's executor."""
        future = client.call_async(req)
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if future.done():
            try:
                return future.result()
            except Exception:
                return None
        return None

    @staticmethod
    def _set_first(obj, names, value):
        """Set the first attribute that exists on obj; return True if set."""
        for name in names:
            if hasattr(obj, name):
                setattr(obj, name, value)
                return True
        return False

    def _ready_client(self, clients):
        for client in clients:
            if client.service_is_ready():
                return client
        return None

    def _entity_exists(self):
        client = self._ready_client(self.state_clients)
        if client is None:
            return False
        req = GetEntityState.Request()
        req.name = self.entity_name
        resp = self._call_sync(client, req, 2.0)
        return resp is not None and bool(getattr(resp, 'success', False))

    def run(self):
        deadline = time.monotonic() + self.timeout

        # 1) Wait for the latched robot_description.
        while self.robot_xml is None and rclpy.ok() and time.monotonic() < deadline:
            self.get_logger().info('Waiting for /robot_description ...')
            rclpy.spin_once(self, timeout_sec=0.5)
        if self.robot_xml is None:
            self.get_logger().error(
                'Timed out waiting for /robot_description. '
                'Is robot_state_publisher running?')
            return False
        self.get_logger().info(
            f'Got robot_description ({len(self.robot_xml)} chars).')

        # 2) Idempotent: skip if already spawned.
        attempt = 0
        while rclpy.ok() and time.monotonic() < deadline:
            if self._entity_exists():
                self.get_logger().info(
                    f'Entity [{self.entity_name}] already exists; skipping spawn.')
                return True

            spawn_client = self._ready_client(self.spawn_clients)
            if spawn_client is None:
                self.get_logger().info(
                    'Waiting for /spawn_entity service (Gazebo world loading) ...')
                time.sleep(0.5)
                continue

            req = SpawnEntity.Request()
            # 字段命名在不同 gazebo_msgs 版本不一致（用户系统实测字段为
            # name / xml / initial_pose / reference_frame / robot_namespace）：
            #   常见 ROS2 -> name / robot_xml / initial_pose
            #   ROS1 遗留 -> model_name / model_xml / initial_pose
            #   部分发行版 -> name / xml / initial_pose
            # 用内省兼容，避免写死字段导致 AttributeError 退出。
            msg_fields = list(req.get_fields_and_field_types().keys())
            if not self._set_first(req, ('name', 'model_name'), self.entity_name):
                self.get_logger().error(
                    f'SpawnEntity has no name field; fields={msg_fields}')
                return False
            if not self._set_first(
                    req, ('robot_xml', 'model_xml', 'xml'), self.robot_xml):
                self.get_logger().error(
                    f'SpawnEntity has no xml field; fields={msg_fields}')
                return False
            pose = Pose()
            pose.position.x = self.x
            pose.position.y = self.y
            pose.position.z = self.z
            self._set_first(req, ('initial_pose', 'pose'), pose)
            self._set_first(req, ('reference_frame',), 'world')

            attempt += 1
            self.get_logger().info(f'Spawn attempt {attempt} ...')
            resp = self._call_sync(spawn_client, req, 5.0)
            ok = resp is not None and bool(getattr(resp, 'success', False))
            if ok:
                self.get_logger().info(
                    f'Spawn service accepted entity (attempt {attempt}).')
            else:
                detail = getattr(resp, 'status_message', '') if resp else 'no response'
                self.get_logger().warn(f'Spawn failed: {detail or "world not ready"}; retrying.')

            # 3) Confirm the entity really appeared before declaring success.
            time.sleep(0.5)
            if self._entity_exists():
                self.get_logger().info(
                    f'Entity [{self.entity_name}] confirmed in Gazebo. Done.')
                return True

            time.sleep(1.0)

        self.get_logger().error(
            f'Timed out spawning entity [{self.entity_name}] after {attempt} attempts.')
        return False


def main(args=None):
    rclpy.init(args=args)
    node = SpawnWithRetry()
    ok = node.run()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if not ok:
        sys.exit(1)


if __name__ == '__main__':
    main()
