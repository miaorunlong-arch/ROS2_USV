#!/usr/bin/env python3
"""Bridge RViz's 2D Goal Pose (/goal_pose) to Nav2 NavigateToPose action.

RViz's built-in "2D Goal Pose" tool publishes a geometry_msgs/PoseStamped on
/goal_pose; Nav2's bt_navigator listens to an action, not that topic. This node
subscribes to /goal_pose and forwards it as a NavigateToPose goal, explicitly
attaching the USV behaviour tree (no Spin/BackUp recovery) so a clicked goal
does not make the boat spin in place like the Nav2 default tree would.

Usage:
  ros2 run usv_navigation rviz_goal_bridge_wamv.py
"""
import os
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

try:
    from ament_index_python.packages import get_package_share_directory
    _SHARE = get_package_share_directory('usv_navigation')
except Exception:
    _SHARE = ''

POSE_BT = os.path.join(_SHARE, 'behavior_trees', 'usv_to_pose_wamv.xml') if _SHARE else ''


class RvizGoalBridge(Node):
    def __init__(self):
        super().__init__('rviz_goal_bridge_wamv')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self._on_goal, 10)
        self._active_handle = None
        bt = POSE_BT if POSE_BT and os.path.isfile(POSE_BT) else ''
        self.get_logger().info(
            'RViz goal bridge ready: /goal_pose -> navigate_to_pose; '
            f'behaviour_tree={bt or "Nav2 default"}')

    def _on_goal(self, msg):
        if not self._client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('navigate_to_pose action server not ready; ignoring goal.')
            return
        # 点选目标若来自 RViz 的 base_link 视图，frame 会是 base_link，
        # Nav2 需要 odom。统一改写为 odom 帧并补时间戳。
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        frame = msg.header.frame_id or 'odom'
        pose.header.frame_id = 'odom' if frame == 'base_link' else frame
        pose.pose = msg.pose

        goal = NavigateToPose.Goal()
        goal.pose = pose
        if POSE_BT and os.path.isfile(POSE_BT):
            goal.behavior_tree = POSE_BT

        # 若上一个目标还在执行，先取消，避免残留 goal 卡住 bt_navigator。
        if self._active_handle is not None:
            try:
                self._active_handle.cancel_goal_async()
                self.get_logger().info('Cancelled previous navigate_to_pose goal.')
            except Exception:
                pass
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_accepted)

    def _on_goal_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('navigate_to_pose goal rejected by server.')
            return
        self._active_handle = handle
        p = handle.request.pose.pose.position
        self.get_logger().info(
            f'Navigating to RViz goal ({p.x:.2f}, {p.y:.2f}).')
        handle.get_result_async().add_done_callback(self._on_goal_done)

    def _on_goal_done(self, future):
        error_code = getattr(future.result().result, 'error_code', None)
        if error_code is not None and int(error_code) != 0:
            self.get_logger().error(f'RViz goal finished with error_code={int(error_code)}')
        else:
            self.get_logger().info('RViz goal reached.')
        self._active_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = RvizGoalBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node._active_handle is not None:
            try:
                node._active_handle.cancel_goal_async()
            except Exception:
                pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
