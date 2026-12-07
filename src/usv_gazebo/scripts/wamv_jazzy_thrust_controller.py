#!/usr/bin/env python3
"""WAM-V thrust controller for ROS2 Jazzy + Gazebo Harmonic.

Replaces the Gazebo Classic libgazebo_ros_force.so plugin chain:

  /cmd_vel -> P controller -> ros_gz_interfaces/EntityWrench
           -> ros_gz_bridge -> /world/ocean_wamv/wrench/persistent
           -> gz::sim::systems::ApplyLinkWrench -> real physics integration

The controller also reads back the ground-truth model pose (bridged from
Gazebo) and publishes /odom for EKF. Velocity feedback provides the damping
that gravity=0 / no-water-drag world otherwise lacks.

Force convention: ApplyLinkWrench expects WORLD-frame force, so the body-frame
forward thrust is rotated by the measured yaw before publishing.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Wrench
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench


class WamvJazzyThrustController(Node):
    MODEL_TYPE = 2  # ros_gz_interfaces/msg/Entity.TYPE_MODEL

    def __init__(self):
        super().__init__('wamv_jazzy_thrust_controller')

        self.declare_parameter('model_name', 'wam_v')
        self.declare_parameter('wrench_topic', '/world/ocean_wamv/wrench/persistent')
        self.declare_parameter('pose_topic', '/world/ocean_wamv/model/wam_v/pose')
        self.declare_parameter('control_rate', 30.0)
        self.declare_parameter('kp_linear', 300.0)
        self.declare_parameter('kp_angular', 100.0)
        self.declare_parameter('max_force', 200.0)
        self.declare_parameter('max_torque', 150.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self.model_name = self.get_parameter('model_name').value
        self.wrench_topic = self.get_parameter('wrench_topic').value
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.kp_linear = float(self.get_parameter('kp_linear').value)
        self.kp_angular = float(self.get_parameter('kp_angular').value)
        self.max_force = float(self.get_parameter('max_force').value)
        self.max_torque = float(self.get_parameter('max_torque').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.cmd = Twist()
        self.have_pose = False
        self.pose = PoseStamped()
        self.vx_body = 0.0
        self.wz = 0.0

        self._wrench_pub = self.create_publisher(
            EntityWrench, self.wrench_topic, 10)
        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self._cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self._on_cmd, 10)
        self._pose_sub = self.create_subscription(
            PoseStamped, self.get_parameter('pose_topic').value,
            self._on_pose, 10)
        self._timer = self.create_timer(1.0 / self.control_rate, self._on_timer)

        self.get_logger().info(
            f'WAM-V Jazzy thrust controller ready: model={self.model_name}, '
            f'wrench={self.wrench_topic}, kp={self.kp_linear}/{self.kp_angular}')

    def _on_cmd(self, msg):
        self.cmd = msg

    @staticmethod
    def _yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _wrap_angle(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def _on_pose(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        p = msg.pose.position
        yaw = self._yaw_from_quaternion(msg.pose.orientation)

        if self.have_pose:
            dt = now - self._last_time
            if dt > 1e-4:
                vx_w = (p.x - self._last_x) / dt
                vy_w = (p.y - self._last_y) / dt
                # rotate world velocity into body frame (x forward)
                vx_body = vx_w * math.cos(yaw) + vy_w * math.sin(yaw)
                wz = self._wrap_angle(yaw - self._last_yaw) / dt
                # EMA smoothing; Gazebo pose is ground truth but discrete
                self.vx_body = 0.7 * self.vx_body + 0.3 * vx_body
                self.wz = 0.7 * self.wz + 0.3 * wz

        self._last_time = now
        self._last_x = p.x
        self._last_y = p.y
        self._last_yaw = yaw
        self.pose = msg
        self.have_pose = True

    def _on_timer(self):
        if not self.have_pose:
            return

        # P control with measured-velocity feedback = damping (no water drag).
        fx_body = self.kp_linear * (self.cmd.linear.x - self.vx_body)
        tz = self.kp_angular * (self.cmd.angular.z - self.wz)
        fx_body = max(-self.max_force, min(self.max_force, fx_body))
        tz = max(-self.max_torque, min(self.max_torque, tz))

        # ApplyLinkWrench takes WORLD-frame force; torque about z is invariant.
        p = self.pose.pose.position
        yaw = self._yaw_from_quaternion(self.pose.pose.orientation)
        fx_world = fx_body * math.cos(yaw)
        fy_world = fx_body * math.sin(yaw)

        msg = EntityWrench()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.entity = Entity()
        msg.entity.name = self.model_name
        msg.entity.type = self.MODEL_TYPE
        msg.wrench = Wrench()
        msg.wrench.force.x = float(fx_world)
        msg.wrench.force.y = float(fy_world)
        msg.wrench.torque.z = float(tz)
        self._wrench_pub.publish(msg)

        # Ground-truth odometry for EKF (EKF owns odom->base_link TF).
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose = self.pose.pose
        odom.twist.twist.linear.x = self.vx_body
        odom.twist.twist.angular.z = self.wz
        self._odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = WamvJazzyThrustController()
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
