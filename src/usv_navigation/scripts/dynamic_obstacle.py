#!/usr/bin/env python3
"""Publish a moving obstacle as a PointCloud2 for Nav2 costmap dynamic avoidance.

The obstacle sweeps laterally across the USV's planned route, forcing the
local costmap + controller to replan around it in real time. It also moves a
visible red sphere in Gazebo (dynamic_obstacle_vis) via set_entity_state, so
what you see in Gazebo matches what the costmap avoids.

Topics / services:
  /dynamic_obstacles  (sensor_msgs/PointCloud2, frame: odom)
  /gazebo/set_entity_state (or /set_entity_state) -> moves dynamic_obstacle_vis

Usage:
  ros2 run usv_navigation dynamic_obstacle.py
  ros2 run usv_navigation dynamic_obstacle.py -- --center-x 6.0 --amplitude 3.0 --speed 0.4
"""
import argparse
import math
import struct
import sys

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class DynamicObstacle(Node):
    VIS_MODEL = 'dynamic_obstacle_vis'

    def __init__(self, center_x, amplitude, speed, radius):
        super().__init__('dynamic_obstacle')
        self._publisher = self.create_publisher(PointCloud2, '/dynamic_obstacles', 10)
        self._center_x = center_x
        self._amplitude = amplitude
        self._speed = speed
        self._radius = radius
        self._t = 0.0

        # 候选服务名：不同 gazebo_ros 版本命名空间不一致，哪个 ready 用哪个。
        self._state_clients = [
            self.create_client(SetEntityState, '/gazebo/set_entity_state'),
            self.create_client(SetEntityState, '/set_entity_state'),
        ]
        self._vis_warned = False
        self._timer = self.create_timer(0.1, self._publish_obstacle)
        self.get_logger().info(
            f'Dynamic obstacle active: x={center_x}, amplitude={amplitude}, '
            f'speed={speed}, radius={radius}')

    def _move_vis(self, y):
        """Move the red Gazebo sphere to (center_x, y, z=radius)."""
        client = next((c for c in self._state_clients if c.service_is_ready()), None)
        if client is None:
            if not self._vis_warned:
                self.get_logger().warn(
                    'set_entity_state not ready; obstacle sphere will not move '
                    'in Gazebo (costmap avoidance still works).')
                self._vis_warned = True
            return
        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = self.VIS_MODEL
        # z = radius 让球体贴着水面（球心离水面一个半径）。
        req.state.pose.position.z = float(self._radius)
        req.state.pose.position.x = float(self._center_x)
        req.state.pose.position.y = float(y)
        req.state.reference_frame = 'world'
        client.call_async(req)

    def _publish_obstacle(self):
        # 横向往复运动，穿过默认航线
        y = self._amplitude * math.sin(self._t * self._speed)
        self._t += 0.1

        # 让 Gazebo 里的可见障碍球跟随点云位置
        self._move_vis(y)

        # 用一圈点表示障碍物占据区域（便于 costmap 膨胀）
        points = []
        for i in range(12):
            angle = 2.0 * math.pi * i / 12.0
            points.append((
                self._center_x + self._radius * math.cos(angle),
                y + self._radius * math.sin(angle),
                0.0,
            ))

        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        # 与 costmap/nav2 的 global_frame 保持一致，避免额外依赖 map->odom TF。
        msg.header.frame_id = 'odom'
        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.is_dense = True
        msg.data = b''.join(struct.pack('<fff', *p) for p in points)

        self._publisher.publish(msg)


def parse_args(argv):
    parser = argparse.ArgumentParser()
    parser.add_argument('--center-x', type=float, default=6.0)
    parser.add_argument('--amplitude', type=float, default=3.0)
    parser.add_argument('--speed', type=float, default=0.4)
    parser.add_argument('--radius', type=float, default=0.6)
    return parser.parse_known_args(argv)[0]


def main(argv=sys.argv[1:]):
    rclpy.init(args=argv)
    args = parse_args(argv)
    node = DynamicObstacle(args.center_x, args.amplitude, args.speed, args.radius)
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
