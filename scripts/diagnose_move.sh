#!/usr/bin/env bash
# 一次性诊断「Nav2 不发速度」还是「有速度但船不动」。
# 用 ros2 topic hz / ros2 topic echo --once 短超时，避免 xmlrpc 退出异常刷屏。
source ~/usv_ws/install/setup.bash 2>/dev/null || true

# ros2 daemon 卡死会让 node list / topic echo 抛 xmlrpc.client.Fault，先重启它。
# 这不影响已运行的节点，只重建 CLI 的发现缓存。
if ros2 node list 2>&1 | grep -q "xmlrpc.client.Fault"; then
  echo ">>> ros2 daemon 异常，正在重启 daemon ..."
  ros2 daemon stop 2>/dev/null || true
  ros2 daemon start 2>/dev/null || true
fi

echo "========== 1) Nav2 action 是否还在执行 =========="
ros2 action list -t 2>/dev/null | grep -E "navigate_(through_poses|to_pose)" || echo "  (none)"

echo "========== 2) /cmd_vel 频率（看 Nav2 是否发速度）=========="
timeout 5 ros2 topic hz /cmd_vel 2>&1 | grep -vE "Traceback|xmlrpc|rclpy.ok|Fault" || echo "  NO DATA on /cmd_vel"

echo "========== 3) /cmd_vel 当前内容 =========="
timeout 5 ros2 topic echo /cmd_vel --once 2>/dev/null || echo "  NO MESSAGE"

echo "========== 4) 底层 /odom 频率（运动学驱动是否活着）=========="
timeout 5 ros2 topic hz /odom 2>&1 | grep -vE "Traceback|xmlrpc|rclpy.ok|Fault" || echo "  NO DATA on /odom"

echo "========== 5) 融合位姿 /odometry/local 内容 =========="
timeout 5 ros2 topic echo /odometry/local --once 2>/dev/null || echo "  NO MESSAGE"

echo "========== 6) 关键节点是否在 =========="
ros2 node list 2>/dev/null | grep -E "bt_navigator|controller_server|usv_kinematic|ekf_local|dynamic_obstacle" || echo "  (none)"

echo "========== 判读 =========="
echo "  /cmd_vel 无数据或全 0       -> Nav2 侧卡住，重启仿真"
echo "  /cmd_vel 有值但 /odom 无数据 -> 运动学驱动没在积分/没订阅到 cmd_vel"
echo "  /odom 有数据但船位不变       -> set_entity_state 没生效，检查驱动日志"
echo "  /odometry/local 位姿不动     -> EKF/TF 问题"
