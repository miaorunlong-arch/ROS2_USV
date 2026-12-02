#!/usr/bin/env python3
"""Send a mission to Nav2 FollowWaypoints action server.

Usage:
  ros2 run usv_navigation send_waypoints.py
  # custom mission:
  ros2 run usv_navigation send_waypoints.py -- --waypoints 3,0 6,2.5 9,0 6,-2.5 0,0

默认航线是一条绕开世界浮标、驳船以及动态障碍扫掠范围的闭合矩形，
航点均位于 odom 帧。世界障碍物已移到航线附近但不在膨胀禁入区内，
经典 5 航点示例同样是可达的。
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
        self._coords = []
        self._last_index = -1

    def send_waypoints(self, coords, frame_id='odom'):
        self._coords = list(coords)

        goal_msg = FollowWaypoints.Goal()
        for x, y in coords:
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            goal_msg.poses.append(pose)

        self.get_logger().info('Waiting for FollowWaypoints action server ...')
        self._action_client.wait_for_server()
        self.get_logger().info(
            f'Sending {len(coords)} waypoints in frame [{frame_id}]')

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
        # current_waypoint 表示"正在执行"的航点索引（从 0 开始），不是已到达数量。
        # Nav2 会高频重复同一反馈，只在索引变化时打印，避免日志刷屏。
        if current == self._last_index:
            return
        self._last_index = current

        total = len(self._coords)
        if 0 <= current < total:
            x, y = self._coords[current]
            target = f'({x:.1f}, {y:.1f})'
        else:
            target = 'unknown'
        self.get_logger().info(
            f'Executing waypoint {current + 1}/{total} '
            f'(index {current}), target {target}')

    def get_result_callback(self, future):
        result = future.result().result
        missed = list(result.missed_waypoints)
        if missed:
            self.get_logger().error(
                f'Mission finished. Missed waypoints: {missed}')
        else:
            self.get_logger().info(
                'Mission finished successfully. Missed waypoints: []')
        rclpy.shutdown()


def parse_args(argv):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--waypoints', nargs='+', default=None,
        help='List of "x,y" pairs, e.g. 3,0 6,2.5 9,0 6,-2.5 0,0')
    parser.add_argument('--frame', default='odom', help='Frame of the waypoints (default: odom)')
    return parser.parse_known_args(argv)[0]


def main(argv=sys.argv[1:]):
    rclpy.init(args=argv)
    args = parse_args(argv)

    if args.waypoints:
        coords = [tuple(float(v) for v in pair.split(',')) for pair in args.waypoints]
    else:
        # 绕开 ocean.world 中的 (4,4)、(8,-4)、(13,0) 静态障碍物，
        # 以及 dynamic_obstacle.py 在 x≈6、y∈[-3,3] 的扫掠范围。
        # 膨胀层半径 1.2 + robot_radius 0.65，因此走 y=±7、x=18 外围。
        coords = [
            (2.0, 0.0),
            (0.0, 7.0),
            (18.0, 7.0),
            (18.0, -7.0),
            (0.0, -7.0),
            (0.0, 0.0),
        ]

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
