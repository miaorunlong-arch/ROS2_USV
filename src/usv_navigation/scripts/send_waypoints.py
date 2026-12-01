#!/usr/bin/env python3
"""Send a mission to Nav2 FollowWaypoints action server.

Usage:
  ros2 run usv_navigation send_waypoints.py
  # custom mission:
  ros2 run usv_navigation send_waypoints.py -- --waypoints 3,0 6,2.5 9,0 6,-2.5 0,0
"""
import argparse
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from rclpy.node import Node


class WaypointClient(Node):
    def __init__(self):
        super().__init__('usv_waypoint_client')
        self._action_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')

    def send_waypoints(self, coords, frame_id='map'):
        goal_msg = FollowWaypoints.Goal()
        for x, y in coords:
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            goal_msg.poses.append(pose)

        self.get_logger().info(f'Waiting for FollowWaypoints action server ...')
        self._action_client.wait_for_server()
        self.get_logger().info(f'Sending {len(coords)} waypoints in frame [{frame_id}]')

        send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected by the action server.')
            rclpy.shutdown()
            return
        self.get_logger().info('Goal accepted, executing mission ...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        current = feedback_msg.feedback.current_waypoint
        self.get_logger().info(f'Reached / executing waypoint index: {current}')

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(
            f'Mission finished. Missed waypoints: {result.missed_waypoints}')
        rclpy.shutdown()


def parse_args(argv):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--waypoints', nargs='+', default=None,
        help='List of "x,y" pairs, e.g. 3,0 6,2.5 9,0')
    parser.add_argument('--frame', default='map', help='Frame of the waypoints (default: map)')
    return parser.parse_known_args(argv)[0]


def main(argv=sys.argv[1:]):
    rclpy.init(args=argv)
    args = parse_args(argv)

    if args.waypoints:
        coords = [tuple(float(v) for v in pair.split(',')) for pair in args.waypoints]
    else:
        # 默认航线：绕开 ocean.world 中 (5,1.5)、(7,-2)、(10,0) 处的障碍物
        coords = [(3.0, 0.0), (6.0, 3.0), (9.0, 1.0), (12.0, -2.0), (0.0, 0.0)]

    node = WaypointClient()
    node.send_waypoints(coords, args.frame)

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
