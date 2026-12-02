#!/usr/bin/env bash
# 诊断 Nav2 报 "Invalid frame ID odom / frame does not exist" 的根因。
# 前提：sim.launch.py 已在另一个终端运行。
# 用法：bash ~/diagnose_tf.sh
# 不使用 -u：ROS2 setup.bash 可能引用未设置的 COLCON_TRACE 等可选变量。
set -o pipefail
source "$HOME/usv_ws/install/setup.bash"

echo "==> [1/5] 关键节点"
ros2 node list | grep -E "ekf_local|ekf_global|usv_kinematic_driver|controller_server|bt_navigator" || true

echo
echo "==> [2/5] /odom 频率（运动学驱动 -> EKF 的输入）"
timeout 6 ros2 topic hz /odom 2>&1 | tail -4

echo
echo "==> [3/5] /odometry/local 频率（EKF 输出 -> Nav2 使用）"
timeout 6 ros2 topic hz /odometry/local 2>&1 | tail -4

echo
echo "==> [4/5] /tf 实际发布的变换"
timeout 6 ros2 topic echo /tf --once 2>&1 | head -35

echo
echo "==> [5/5] odom -> base_link 是否可查询"
timeout 6 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -20

echo
echo "==> 首帧内容（核对 frame_id 与时间戳）"
echo "-- /odom --"
timeout 6 ros2 topic echo /odom --once 2>&1 | head -22
echo "-- /odometry/local --"
timeout 6 ros2 topic echo /odometry/local --once 2>&1 | head -22

echo
echo "==> 判读"
echo "  /odom 无数据        -> 运动学驱动没发里程计，看启动终端 [usv_kinematic_driver] 日志"
echo "  /odom 有但 EKF 无   -> EKF 没收到/没配置好 odom0，看 [ekf_local_node] 日志"
echo "  两者都有但 /tf 空   -> EKF publish_tf 未生效，检查 ekf.yaml 的 world_frame/publish_tf"
echo "  tf2_echo 正常       -> 只是启动瞬态，重新跑 send_path.py 即可"
