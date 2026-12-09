#!/usr/bin/env python3
"""Send a smooth, continuous multi-waypoint mission to Nav2.

Closed-loop routes are supported. The USV can enter a route like
a rounded loop starting and ending at (2,0), and return to the start.

Why two legs for a closed loop
------------------------------
Nav2's controller goal_checker checks the distance to the LAST pose of the
current path. For a closed loop that last pose equals the boat's start pose,
so the goal is considered "reached" at t=0 and the boat never moves.

This client detects that situation from the ROUTE itself (first waypoint close
to last waypoint, NOT from the live odom position) and executes:
  leg 1: NavigateThroughPoses over all waypoints EXCEPT the closing one
         -> one continuous path, no per-waypoint stop, smooth motion
  leg 2: NavigateToPose back to the route's starting waypoint
         -> one short final leg, only one extra goal switch at the very end

Open routes are sent as a single NavigateThroughPoses goal with no second leg.

Two other problems this client handles
--------------------------------------
* A waypoint already within xy_goal_tolerance of the live start is reported as
  "already reached" and removed. Nav2's default RemovePassedGoals radius is
  0.7 m, smaller than our 1.0 m arrival tolerance; a waypoint 0.7~1.0 m away
  is therefore never deleted and the boat keeps circling back to it. The
  custom BT XML installed with this package also fixes that mismatch.
* The goals explicitly request the USV behaviour trees installed with this
  package. They disable the default Spin/BackUp recovery actions, which make
  a USV spin in place near a waypoint whenever tracking briefly fails.

Usage:
  ros2 run usv_navigation send_path.py
  ros2 run usv_navigation send_path.py -- --waypoints 3,0 6,2.5 9,0 6,-2.5 0,0
"""
import argparse
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

# Must be larger than xy_goal_tolerance in nav2_params.yaml (currently 1.0 m),
# so a closed route is detected even if the boat happens to spawn elsewhere.
CLOSE_LOOP_TOL = 2.0
# Same value as xy_goal_tolerance: a waypoint this close to the live start is
# already "arrived" as far as Nav2 is concerned.
ARRIVAL_TOL = 1.0

# WAM-V behaviour trees (feature/wamv-thruster). If the package share is
# not available (e.g. running from source), leave behavior_tree empty so Nav2
# falls back to its default trees.
try:
    from ament_index_python.packages import get_package_share_directory
    _SHARE = get_package_share_directory('usv_navigation')
except Exception:
    _SHARE = ''

THROUGH_BT = os.path.join(_SHARE, 'behavior_trees', 'usv_through_poses_wamv.xml')
POSE_BT = os.path.join(_SHARE, 'behavior_trees', 'usv_to_pose_wamv.xml')


def _bt(path):
    """Return the path only when the installed file actually exists."""
    return path if path and os.path.isfile(path) else ''


class ThroughPosesClient(Node):
    def __init__(self):
        super().__init__('usv_through_poses_client')

        # CRITICAL: Nav2/Gazebo run on /clock (sim time). Without this the goal
        # poses get a wall-clock timestamp (~1.8e9 s) that Nav2 cannot match to
        # any TF transform, so it silently treats every goal as the robot's
        # current pose (0,0): distance=0 and all waypoints "reach" instantly
        # while the boat never moves. Force sim time so stamps share the TF clock.
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        # 先初始化全部状态，再创建订阅/定时器/TF 监听。
        # TransformListener(spin_thread=True) 会立刻起一个线程 spin 本节点，
        # 若订阅先于字段赋值，回调可能在构造完成前触发，报
        # "ThroughPosesClient has no attribute '_start_xy'" 的线程异常。
        self._start_xy = None
        self._coords = []
        self._frame = 'odom'
        self._total = 0
        self._last_remaining = None
        self._last_recoveries = 0
        self._closing_xy = None
        self._running = False
        self._latest = None
        self._tf_warned = False
        self._last_watch_xy = None
        # 记录控制器实际发出的速度，便于区分「Nav2 不给速度」与
        # 「速度给了但模型/里程计没动」两类卡死。
        self._cmd = (0.0, 0.0)

        self._through_client = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses')
        self._pose_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')
        self._odom_sub = self.create_subscription(
            Odometry, '/odometry/local', self._on_odom, 10)
        self._cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self._on_cmd, 10)

        # Nav2 的 costmap 依赖 odom->base_link TF。EKF 刚启动时该 TF 可能还没发布，
        # 直接发 goal 会看到 "frame does not exist" 刷屏；先等它就绪。
        # 不用独立 spin 线程：shutdown 后该线程仍 spin 会抛
        # "failed to initialize wait set: rcl_shutdown() was called"，且与主线程
        # 的 spin_once 竞争。用 spin_thread=False，靠 _wait_for_tf/_wait_for_start
        # 和主循环 spin 驱动即可。
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)

        # 保存 goal handle，退出时主动 cancel。否则 Ctrl+C 掐断客户端后，
        # bt_navigator 里的 goal 仍挂 executing，下一个 goal 抢占后卡在旧 BT
        # 状态，导致 /cmd_vel 长期无数据、船不动。
        self._through_handle = None
        self._pose_handle = None

        self._watchdog = self.create_timer(10.0, self._on_watchdog)

        self.get_logger().info(
            f'Behaviour trees: through={_bt(THROUGH_BT) or "Nav2 default"}, '
            f'pose={_bt(POSE_BT) or "Nav2 default"}')

    def cancel_active_goal(self, timeout=3.0):
        """显式取消仍在执行的 goal，并等待 server 确认。

        只发 cancel 请求就立刻 shutdown，请求可能来不及送达，goal 仍挂在
        bt_navigator 的 executing 状态，下一次发 goal 就会卡住不动。
        """
        pending = []
        for client, handle, label in (
                (self._through_client, self._through_handle, 'through_poses'),
                (self._pose_client, self._pose_handle, 'to_pose')):
            if handle is None:
                continue
            try:
                future = handle.cancel_goal_async()
                pending.append((future, label))
                self.get_logger().info(f'Cancel requested: {label} goal')
            except Exception:
                pass
        self._running = False
        if not pending:
            return
        # spin 足够久，确保 cancel 请求送达并收到确认
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            if all(f.done() for f, _ in pending):
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        for future, label in pending:
            if future.done():
                try:
                    resp = future.result()
                    if getattr(resp, 'accepted', False):
                        self.get_logger().info(f'Cancel accepted: {label} goal')
                except Exception:
                    pass

    def _on_odom(self, msg):
        if self._start_xy is None:
            pos = msg.pose.pose.position
            self._start_xy = (pos.x, pos.y)

    def _on_cmd(self, msg):
        self._cmd = (float(msg.linear.x), float(msg.angular.z))

    def _wait_for_start(self, timeout=5.0):
        deadline = time.monotonic() + timeout
        while self._start_xy is None and rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self._start_xy

    def _wait_for_tf(self, timeout=60.0):
        """Wait until odom->base_link exists in TF (EKF warm-up)."""
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            try:
                # timeout 必须是 Duration 对象；传 float 会在 tf2_ros 里抛
                # TypeError，若被静默吞掉就会空等到超时并误报"TF 不可用"。
                if self._tf_buffer.can_transform(
                        self._frame, 'base_link', Time(),
                        timeout=Duration(seconds=0.5)):
                    self.get_logger().info(
                        f'TF {self._frame} -> base_link is available.')
                    return True
            except Exception as exc:
                # 只在开头打印一次，避免刷屏；正常等待期间 tf2 会抛
                # "target_frame does not exist" 等异常，属于预期情况。
                if not self._tf_warned:
                    self.get_logger().warn(
                        f'TF lookup pending ({type(exc).__name__}: {exc})')
                    self._tf_warned = True
            rclpy.spin_once(self, timeout_sec=0.2)
        self.get_logger().error(
            f'TF {self._frame} -> base_link never became available. '
            'Check ekf_local_node and /odometry/local before sending a mission.')
        return False

    def send_mission(self, coords, frame_id='odom'):
        self._coords = list(coords)
        self._frame = frame_id

        if not self._wait_for_tf():
            return False

        start = self._wait_for_start()
        if start is None:
            self.get_logger().warn(
                'No /odometry/local received; using the first waypoint as the '
                'start reference.')
            start = coords[0]

        first, last = coords[0], coords[-1]
        closed = (len(coords) >= 3 and
                  math.hypot(last[0] - first[0], last[1] - first[1])
                  < CLOSE_LOOP_TOL)
        self.get_logger().info(
            f'Mission start ({start[0]:.2f}, {start[1]:.2f}); '
            f'route {"CLOSED" if closed else "OPEN"}, '
            f'{len(coords)} waypoints.')

        # Drop leading waypoints the boat has already reached. Do not drop the
        # closing waypoint here: the closed-loop branch below handles it.
        limit = len(coords) - 1 if closed else len(coords)
        i = 0
        while i < limit and math.hypot(coords[i][0] - start[0],
                                       coords[i][1] - start[1]) < ARRIVAL_TOL:
            self.get_logger().info(
                f'Waypoint ({coords[i][0]:.1f}, {coords[i][1]:.1f}) is '
                f'{math.hypot(coords[i][0] - start[0], coords[i][1] - start[1]):.2f} m '
                f'from start (< {ARRIVAL_TOL:.1f} m) - already reached, skipping.')
            i += 1
        remaining = coords[i:]

        if closed:
            # Return to the route's declared origin when the boat spawned near
            # it; otherwise return to where the boat actually started.
            if math.hypot(first[0] - start[0], first[1] - start[1]) < CLOSE_LOOP_TOL:
                self._closing_xy = first
            else:
                self._closing_xy = start
            through_goals = remaining[:-1]
            self.get_logger().info(
                'Closed loop: leg 1 follows the route without the closing '
                f'pose; leg 2 returns to ({self._closing_xy[0]:.2f}, '
                f'{self._closing_xy[1]:.2f}).')
        else:
            self._closing_xy = None
            through_goals = remaining
            self.get_logger().info(
                'Open route: sending all pending waypoints as one continuous path.')

        if not through_goals:
            if self._closing_xy is not None:
                self.get_logger().warn('Leg 1 empty; running only the closing leg.')
                self._send_to_pose(self._closing_xy)
            elif remaining:
                self.get_logger().warn(
                    'Only one pending waypoint; using NavigateToPose.')
                self._send_to_pose(remaining[-1])
            else:
                self.get_logger().info('Mission finished: no pending waypoint.')
        else:
            self._send_through(through_goals)
        return True

    def _make_pose(self, xy):
        pose = PoseStamped()
        pose.header.frame_id = self._frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(xy[0])
        pose.pose.position.y = float(xy[1])
        pose.pose.orientation.w = 1.0
        return pose

    # ---------------------------------------------------------------- leg 1
    def _send_through(self, coords):
        self._total = len(coords)
        self._last_remaining = None
        self._last_recoveries = 0
        self._running = True
        goal_msg = NavigateThroughPoses.Goal()
        for xy in coords:
            goal_msg.poses.append(self._make_pose(xy))
        goal_msg.behavior_tree = _bt(THROUGH_BT)

        self.get_logger().info(
            'Waiting for navigate_through_poses action server ...')
        self._through_client.wait_for_server()
        self.get_logger().info(
            f'Leg 1: {self._total} poses as ONE continuous path (no per-point stop)')

        future = self._through_client.send_goal_async(
            goal_msg, feedback_callback=self._on_through_feedback)
        future.add_done_callback(self._on_through_goal)

    def _on_through_feedback(self, feedback_msg):
        feedback = feedback_msg.feedback
        remaining = int(feedback.number_of_poses_remaining)
        distance = float(feedback.distance_remaining)
        recoveries = int(feedback.number_of_recoveries)
        pos = feedback.current_pose.pose.position
        self._latest = (remaining, distance, pos.x, pos.y)
        if recoveries != self._last_recoveries:
            self.get_logger().warn(
                f'Nav2 recovery triggered (count={recoveries}); '
                f'poses remaining={remaining}, distance={distance:.2f} m')
            self._last_recoveries = recoveries
        if remaining == self._last_remaining:
            return
        self._last_remaining = remaining
        self.get_logger().info(
            f'Leg 1 poses remaining: {remaining}/{self._total}, '
            f'distance to goal: {distance:.2f} m')

    def _on_watchdog(self):
        if not self._running:
            return
        lx, az = self._cmd
        # 发了 goal 却从未收到 feedback：Nav2 侧卡住（残留 goal / BT 不 tick），
        # 此时 _latest 为 None，旧版会直接 return，导致什么诊断都看不到。
        if self._latest is None:
            self.get_logger().warn(
                'WATCH: no feedback yet; cmd=(lin %.2f, ang %.2f). '
                'If /cmd_vel stays empty, bt_navigator is stuck (stale goal) '
                '-> restart the sim.' % (lx, az))
            return
        remaining, distance, x, y = self._latest
        # 一行内给出全部判据：剩余航点、剩余路程、实际位置、控制器输出。
        # cmd 有值但 boat 不动 -> 执行层/Gazebo 实体问题；cmd 全 0 -> Nav2 侧问题。
        tag = ''
        if self._last_watch_xy is not None:
            moved = math.hypot(x - self._last_watch_xy[0],
                               y - self._last_watch_xy[1])
            if moved < 0.3:
                tag = '  <-- STUCK: boat barely moved in 10 s'
        self._last_watch_xy = (x, y)
        self.get_logger().info(
            f'WATCH: poses={remaining} dist={distance:.2f}m '
            f'boat=({x:.2f},{y:.2f}) cmd=(lin {lx:.2f}, ang {az:.2f}){tag}')

    def _on_through_goal(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Leg 1 goal rejected by action server.')
            self._running = False
            rclpy.shutdown()
            return
        self._through_handle = handle
        handle.get_result_async().add_done_callback(self._on_through_result)

    def _on_through_result(self, future):
        # Humble result has only an Empty field; Jazzy+ has error_code.
        error_code = getattr(future.result().result, 'error_code', None)
        self._running = False
        if error_code is not None and int(error_code) != 0:
            self.get_logger().error(
                f'Leg 1 finished with error_code={int(error_code)}')
            rclpy.shutdown()
            return

        if self._closing_xy is not None:
            self.get_logger().info(
                'Leg 1 done. Leg 2: closing the loop by returning to start.')
            self._send_to_pose(self._closing_xy)
        else:
            self.get_logger().info(
                'Mission finished successfully through all poses.')
            rclpy.shutdown()

    # ---------------------------------------------------------------- leg 2
    def _send_to_pose(self, xy):
        self._running = True
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._make_pose(xy)
        goal_msg.behavior_tree = _bt(POSE_BT)

        self.get_logger().info('Waiting for navigate_to_pose action server ...')
        self._pose_client.wait_for_server()
        self.get_logger().info(
            f'Leg 2: returning to ({xy[0]:.2f}, {xy[1]:.2f})')

        future = self._pose_client.send_goal_async(goal_msg)
        future.add_done_callback(self._on_pose_goal)

    def _on_pose_goal(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Leg 2 goal rejected by action server.')
            self._running = False
            rclpy.shutdown()
            return
        self._pose_handle = handle
        handle.get_result_async().add_done_callback(self._on_pose_result)

    def _on_pose_result(self, future):
        error_code = getattr(future.result().result, 'error_code', None)
        self._running = False
        if error_code is not None and int(error_code) != 0:
            self.get_logger().error(
                f'Leg 2 finished with error_code={int(error_code)}')
        else:
            self.get_logger().info(
                'Closed-loop mission finished: USV returned to start.')
        rclpy.shutdown()


def parse_args(argv):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--waypoints', nargs='+', default=None,
        help='List of "x,y" pairs. A closed loop (last == first) is supported.')
    parser.add_argument(
        '--frame', default='odom', help='Frame of the poses (default: odom)')
    return parser.parse_known_args(argv)[0]


def main(argv=sys.argv[1:]):
    rclpy.init(args=argv)
    args = parse_args(argv)

    if args.waypoints:
        coords = [tuple(float(v) for v in pair.split(','))
                  for pair in args.waypoints]
    else:
        # Rounded closed loop: the last point equals the first, so the client
        # runs it in two legs. All turns are <= ~60 deg -- a pure-pursuit
        # controller cannot follow hairpin turns such as (2,0)->(0,7): the
        # lookahead point flips between path segments and the USV orbits the
        # corner instead of driving through it.
        coords = [
            (2.0, 0.0),
            (4.0, 0.0),
            (6.5, 0.5),
            (8.0, 2.0),
            (8.0, 5.0),
            (10.0, 7.0),
            (14.0, 7.0),
            (16.5, 5.0),
            (17.0, 2.0),
            (17.0, -2.0),
            (16.0, -5.0),
            (13.0, -6.5),
            (9.0, -6.5),
            (5.5, -6.0),
            (3.0, -4.5),
            (2.0, -2.0),
            (2.0, 0.0),
        ]

    node = ThroughPosesClient()
    if not node.send_mission(coords, args.frame):
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # 用户中断时显式 cancel goal，防止 bt_navigator 残留 executing 状态
        # 卡住后续任务（表现为 /cmd_vel 长期无数据、船不动）。
        # cancel_active_goal() 内部会 spin 等待 server 确认送达。
        node.cancel_active_goal()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
