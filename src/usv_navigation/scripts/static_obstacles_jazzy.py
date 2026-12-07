#!/usr/bin/env python3
"""Publish static obstacles as a PointCloud2 for Nav2 costmap (Jazzy branch).

On Gazebo Harmonic we no longer run the Classic ray-sensor plugin, so /scan
does not exist. This node publishes the known static obstacles from the world
file as an odom-frame point cloud, which the obstacle layer consumes exactly
like the moving obstacle cloud. Positions match ocean_wamv_jazzy.sdf.
"""
import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


# (center_x, center_y, radius) - same as ocean_wamv_jazzy.sdf obstacles.
OBSTACLES = [
    (4.0, 4.0, 0.3),
    (8.0, -4.0, 0.3),
    (13.0, 0.0, 1.6),   # 3.0 x 1.5 barge -> enclosing radius
]


class StaticObstacles(Node):
    def __init__(self):
        super().__init__('static_obstacles_jazzy')
        self._pub = self.create_publisher(
            PointCloud2, '/static_obstacles', QoSProfile(
                depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._timer = self.create_timer(1.0, self._publish)
        self._publish()
        self.get_logger().info(
            f'Static obstacle cloud active: {len(OBSTACLES)} obstacles on /static_obstacles')

    def _publish(self):
        points = []
        for cx, cy, radius in OBSTACLES:
            for i in range(24):
                angle = 2.0 * math.pi * i / 24.0
                points.append((
                    cx + radius * math.cos(angle),
                    cy + radius * math.sin(angle),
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
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = StaticObstacles()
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
