#!/usr/bin/env python3
"""Deterministic kinematic driver for the USV simulation.

Why this exists
---------------
The Gazebo differential-drive plugin generates thrust from wheel/water
friction. On this flat, wide hull the small thrusters slip on the water plane
and barely rotate: a /cmd_vel of angular.z=0.5 produced only ~0.003 rad/s of
actual /odom rotation, no matter how friction/mass/torque/collision-shape were
tuned. This node replaces that unreliable physics with a kinematic model:

    /cmd_vel -> integrate (x, y, yaw) -> gazebo state service + /odom

The model pose is driven directly by the state service, so gravity/physics
does not fight the updates. Sensors (camera/IMU/GPS/lidar) are children of the
model and follow its pose automatically.

Gazebo service compatibility
----------------------------
ROS 2 renamed the ROS 1 ``set_model_state`` service to ``set_entity_state``
(type gazebo_msgs/srv/SetEntityState, field ``name`` instead of
``model_name``). This node prefers ``/gazebo/set_entity_state`` and falls
back to ``/gazebo/set_model_state`` for environments that still expose it.

Topics / services
-----------------
  subscribe : /cmd_vel            geometry_msgs/Twist
  publish   : /odom               nav_msgs/Odometry  (feeds robot_localization EKF)
  service   : /gazebo/set_entity_state  (preferred)
              /gazebo/set_model_state   (fallback)
"""
import math

import rclpy
from geometry_msgs.msg import Quaternion, Twist
from gazebo_msgs.msg import EntityState, ModelState
from gazebo_msgs.srv import SetEntityState, SetModelState
from nav_msgs.msg import Odometry
from rclpy.node import Node


def quaternion_from_yaw(yaw):
    """Return a Quaternion representing a rotation about +Z by yaw radians."""
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0),
                      w=math.cos(yaw / 2.0))


class UsvKinematicDriver(Node):
    def __init__(self):
        super().__init__('usv_kinematic_driver')

        self.declare_parameter('model_name', 'usv')
        self.declare_parameter('initial_z', 0.28)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self.model_name = str(self.get_parameter('model_name').value)
        self.z = float(self.get_parameter('initial_z').value)
        # 存为实例属性：on_timer 及其回调闭包都要用到，不能用局部变量。
        self.rate = float(self.get_parameter('publish_rate').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        # Integrated pose in the odom frame.
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.cmd = Twist()

        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # ROS2 用 set_entity_state；不同 gazebo_ros 版本的命名空间不一，
        # 同时尝试多个候选名，连到哪个用哪个。set_model_state 为 ROS1 回退。
        self.entity_client = self.create_client(
            SetEntityState, '/gazebo/set_entity_state')
        self.entity_client_nonns = self.create_client(
            SetEntityState, '/set_entity_state')
        self.model_client = self.create_client(
            SetModelState, '/gazebo/set_model_state')

        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / self.rate, self.on_timer)

        # 诊断：服务不可用时节流打印，便于从驱动节点终端直接判断
        # “odom 在动但模型不动”是否由 gazebo state 服务未就绪导致。
        self._service_warn_count = 0
        self._model_state_error_count = 0
        self._active_api = None

        self.get_logger().info(
            f'Kinematic driver ready: model={self.model_name}, '
            f'z={self.z}, rate={self.rate}Hz')
        self.get_logger().warn(
            'Waiting for /gazebo/set_entity_state (or set_model_state) '
            'service. If this persists, the model will NOT move in Gazebo '
            '(only /odom is published).')

    def on_cmd(self, msg):
        self.cmd = msg

    def on_timer(self):
        rate = self.rate  # 供节流计数与 _on_done 闭包使用
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        # Clamp dt to avoid a huge jump if Gazebo pauses or /clock stalls.
        dt = min(max(dt, 0.0), 0.1)

        v = float(self.cmd.linear.x)
        w = float(self.cmd.angular.z)

        # Unicycle integration using the updated heading.
        self.yaw += w * dt
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt

        q = quaternion_from_yaw(self.yaw)

        # Publish odometry consumed by robot_localization.
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # Treat kinematic pose/velocity as high-confidence so the EKF tracks it.
        odom.pose.covariance[0] = 1e-3
        odom.pose.covariance[7] = 1e-3
        odom.pose.covariance[35] = 1e-3
        odom.twist.covariance[0] = 1e-3
        odom.twist.covariance[35] = 1e-3
        self.odom_pub.publish(odom)

        # Move the actual Gazebo model so sensors follow the pose.
        # 依次尝试候选服务：带/不带命名空间的 set_entity_state、set_model_state。
        entity_req = SetEntityState.Request()
        entity_req.state.name = self.model_name
        entity_req.state.pose.position.x = self.x
        entity_req.state.pose.position.y = self.y
        entity_req.state.pose.position.z = self.z
        entity_req.state.pose.orientation = q
        entity_req.state.reference_frame = 'world'

        if self.entity_client.service_is_ready():
            client, req, api = self.entity_client, entity_req, '/gazebo/set_entity_state'
        elif self.entity_client_nonns.service_is_ready():
            client, req, api = self.entity_client_nonns, entity_req, '/set_entity_state'
        elif self.model_client.service_is_ready():
            model_req = SetModelState.Request()
            model_req.model_state.model_name = self.model_name
            model_req.model_state.pose.position.x = self.x
            model_req.model_state.pose.position.y = self.y
            model_req.model_state.pose.position.z = self.z
            model_req.model_state.pose.orientation = q
            model_req.model_state.reference_frame = 'world'
            client, req, api = self.model_client, model_req, '/gazebo/set_model_state'
        else:
            # 每 ~5s 打印一次，避免刷屏；让用户能直接看到服务是否就绪。
            if self._service_warn_count % int(rate * 5) == 0:
                self.get_logger().warn(
                    'No gazebo state service is ready '
                    '(tried /gazebo/set_entity_state, /set_entity_state, '
                    '/gazebo/set_model_state) -> model NOT moving '
                    '(odom still moves). Is Gazebo running?')
            self._service_warn_count += 1
            return

        if self._active_api != api:
            self.get_logger().info(f'Using Gazebo service: {api}')
            self._active_api = api

        future = client.call_async(req)
        future.add_done_callback(self._on_done)

    def _on_done(self, future):
        # 注意：SetEntityState / SetModelState 的响应只有 success 字段，
        # 没有 status_message（ROS2 gazebo_msgs）。访问不存在的字段会在
        # 回调里抛异常并导致整个节点退出——务必用 getattr 安全取值。
        rate = self.rate
        try:
            resp = future.result()
        except Exception as exc:  # service call failed
            if self._model_state_error_count % int(rate * 5) == 0:
                self.get_logger().warn(
                    f'gazebo state service call failed: {exc}')
            self._model_state_error_count += 1
            return
        if resp is not None and not getattr(resp, 'success', False):
            # 常见情况：驱动节点比 spawn_entity 先启动，模型还没出现。
            # 这不致命，安静重试即可；spawn 完成后会自动成功。
            if self._model_state_error_count % int(rate * 5) == 0:
                detail = getattr(resp, 'status_message', '')
                self.get_logger().warn(
                    'gazebo state service returned success=false '
                    f'({detail or "entity may not be spawned yet"}) '
                    '- retrying.')
            self._model_state_error_count += 1


def main(args=None):
    rclpy.init(args=args)
    node = UsvKinematicDriver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
