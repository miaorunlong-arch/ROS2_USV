#!/usr/bin/env python3
"""Real-physics thrust controller for the WAM-V catamaran.

Replaces ``usv_kinematic_driver.py`` on the feature/wamv-thruster branch.

What changed
------------
The old branch teleported the model with ``set_entity_state`` (pure kinematics).
This node instead drives the model through Gazebo physics:

  /cmd_vel --P controller--> /thrust_wrench (geometry_msgs/Wrench)
                                  |
                          libgazebo_ros_force.so (force_frame=link)
                                  |
                     Gazebo integrates force -> real pose/velocity
                                  |
                    /gazebo/get_entity_state --read back--> /odom

Because the force is applied in the BODY frame (force_frame=link),
``wrench.force.x`` is forward thrust and ``wrench.torque.z`` is yaw torque,
matching the meaning of /cmd_vel.linear.x and /cmd_vel.angular.z. Thrust does
not rely on wheel/water friction, so the slipping problem of the differential
plugin cannot occur.

The proportional term on measured velocity (``-kp * v_actual``) also provides
hydrodynamic-like damping: when /cmd_vel stops, thrust reverses and the boat
decelerates to rest instead of coasting forever (world gravity=0, no drag).

Topics / services
-----------------
  subscribe : /cmd_vel               geometry_msgs/Twist
  publish   : /thrust_wrench         geometry_msgs/Wrench (to gazebo_ros_force)
  publish   : /odom                  nav_msgs/Odometry    (to robot_localization)
  service   : /gazebo/get_entity_state  (fallback /get_entity_state)
"""
import math

import rclpy
from geometry_msgs.msg import Twist, Wrench
from gazebo_msgs.srv import GetEntityState
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quaternion(q):
    """Extract yaw (rotation about +Z) from a quaternion, REP-103 convention."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw):
    """Return a Quaternion representing a rotation about +Z by yaw radians."""
    from geometry_msgs.msg import Quaternion
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0),
                      w=math.cos(yaw / 2.0))


def clamp(value, limit):
    return max(-limit, min(limit, value))


class WamvThrustController(Node):
    def __init__(self):
        super().__init__('wamv_thrust_controller')

        self.declare_parameter('model_name', 'wam_v')
        self.declare_parameter('control_rate', 30.0)
        self.declare_parameter('kp_linear', 300.0)     # N per (m/s) of error
        self.declare_parameter('kp_angular', 100.0)    # N*m per (rad/s) of error
        self.declare_parameter('max_force', 200.0)     # N
        self.declare_parameter('max_torque', 150.0)    # N*m
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('wrench_topic', '/thrust_wrench')

        self.model_name = str(self.get_parameter('model_name').value)
        self.rate = float(self.get_parameter('control_rate').value)
        self.kp_lin = float(self.get_parameter('kp_linear').value)
        self.kp_ang = float(self.get_parameter('kp_angular').value)
        self.f_max = float(self.get_parameter('max_force').value)
        self.t_max = float(self.get_parameter('max_torque').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.wrench_topic = str(self.get_parameter('wrench_topic').value)

        self.cmd = Twist()
        # Last measured state (world position + body-frame velocities).
        self.x = 0.0
        self.y = 0.0
        self.vx_body = 0.0
        self.wz = 0.0

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.wrench_pub = self.create_publisher(Wrench, self.wrench_topic, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # gazebo_ros_state namespaces differ across versions; register both.
        self.state_clients = [
            self.create_client(GetEntityState, '/gazebo/get_entity_state'),
            self.create_client(GetEntityState, '/get_entity_state'),
        ]
        self._pending = False
        self._warn_count = 0
        self._active_api = None

        self.timer = self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info(
            f'WAM-V thrust controller ready: model={self.model_name}, '
            f'rate={self.rate}Hz, kp_lin={self.kp_lin}, kp_ang={self.kp_ang}, '
            f'wrench={self.wrench_topic}')

    def on_cmd(self, msg):
        self.cmd = msg

    def _ready_client(self):
        for c in self.state_clients:
            if c.service_is_ready():
                return c
        return None

    def on_timer(self):
        # Skip this tick if the previous async state request has not returned,
        # so service calls never pile up.
        if self._pending:
            return
        client = self._ready_client()
        if client is None:
            if self._warn_count % int(self.rate * 5) == 0:
                self.get_logger().warn(
                    'Waiting for /gazebo/get_entity_state. Is Gazebo running '
                    'and is libgazebo_ros_state.so loaded in the world?')
            self._warn_count += 1
            return
        req = GetEntityState.Request()
        req.name = self.model_name
        self._pending = True
        future = client.call_async(req)
        future.add_done_callback(self.on_state)

    def on_state(self, future):
        self._pending = False
        try:
            resp = future.result()
        except Exception as exc:
            if self._warn_count % int(self.rate * 5) == 0:
                self.get_logger().warn(f'get_entity_state call failed: {exc}')
            self._warn_count += 1
            return
        if resp is None or not getattr(resp, 'success', False):
            # Model may not be spawned yet; harmless, just retry.
            return

        state = resp.state
        pose = state.pose
        twist = state.twist
        yaw = yaw_from_quaternion(pose.orientation)

        # Gazebo reports velocity in the WORLD frame. Project onto body axes.
        vx_w = float(twist.linear.x)
        vy_w = float(twist.linear.y)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        vx_body = vx_w * cos_y + vy_w * sin_y
        wz = float(twist.angular.z)

        # --- Thrust: proportional control on velocity error -----------------
        cmd_vx = float(self.cmd.linear.x)
        cmd_wz = float(self.cmd.angular.z)
        force_x = clamp(self.kp_lin * (cmd_vx - vx_body), self.f_max)
        torque_z = clamp(self.kp_ang * (cmd_wz - wz), self.t_max)

        wrench = Wrench()
        wrench.force.x = force_x
        wrench.torque.z = torque_z
        self.wrench_pub.publish(wrench)

        # --- Odometry: real Gazebo pose/velocity for robot_localization ------
        now = self.get_clock().now()
        self.x = float(pose.position.x)
        self.y = float(pose.position.y)
        self.vx_body = vx_body
        self.wz = wz

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = quaternion_from_yaw(yaw)
        odom.twist.twist.linear.x = vx_body
        odom.twist.twist.angular.z = wz
        # High-confidence ground truth so the EKF tracks it tightly.
        odom.pose.covariance[0] = 1e-3
        odom.pose.covariance[7] = 1e-3
        odom.pose.covariance[35] = 1e-3
        odom.twist.covariance[0] = 1e-3
        odom.twist.covariance[35] = 1e-3
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = WamvThrustController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
