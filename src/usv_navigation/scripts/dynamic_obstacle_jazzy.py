#!/usr/bin/env python3
"""Moving obstacle for the WAM-V Jazzy / Gazebo Harmonic stack.

Publishes the obstacle as a PointCloud2 on /dynamic_obstacles (odom frame)
for Nav2's costmap, and moves the visible red sphere in Gazebo Harmonic via
the bridged SetEntityPose service. This replaces the Classic-only
/gazebo/set_entity_state calls in dynamic_obstacle.py.
"""
import argparse
import math
import struct
import sys

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class DynamicObstacleJazzy(Node):
    VIS_MODEL = 'dynamic_obstacle_vis'
    SET_POSE_SERVICE = '/world/ocean_wamv/set_pose'

    def __init__(self, center_x, amplitude, speed, radius):
        super().__init__('dynamic_obstacle_jazzy')
        self._publisher = self.create_publisher(PointCloud2, '/dynamic_obstacles', 10)
        self._center_x = center_x
        self._amplitude = amplitude
        self._speed = speed
        self._radius = radius
        self._t = 0.0
        self._pose_client = self.create_client(SetEntityPose, self.SET_POSE_SERVICE)
        self._warned = False
        self._timer = self.create_timer(0.1, self._publish_obstacle)
        self.get_logger().info(
            f'Dynamic obstacle (Jazzy) active: x={center_x}, amplitude={amplitude}, '
            f'speed={speed}, radius={radius}')

    def _move_vis(self, y):
        if not self._pose_client.service_is_ready():
            if not self._warned:
                self.get_logger().warn(
                    f'{self.SET_POSE_SERVICE} not ready; visible sphere will not '
                    'move (costmap avoidance still works).')
                self._warned = True
            return
        req = SetEntityPose.Request()
        req.entity.name = self.VIS_MODEL
        req.entity.type = 2  # MODEL
        req.pose = Pose()
        req.pose.position.x = float(self._center_x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(self._radius)
        self._pose_client.call_async(req)

    def _publish_obstacle(self):
        y = self._amplitude * math.sin(self._t * self._speed)
        self._t += 0.1
        self._move_vis(y)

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
    node = DynamicObstacleJazzy(args.center_x, args.amplitude, args.speed, args.radius)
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
