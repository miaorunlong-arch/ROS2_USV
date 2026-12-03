#!/usr/bin/env bash
# 一键同步本地改动到 WSL 工作空间 + 重新编译 + 静态验证
# 用法：复制到 WSL home 目录后执行  bash ~/sync_and_verify.sh
# 注意：不要加 -u。ROS2/colcon 的 setup.bash 会引用 COLCON_TRACE 等可选变量，
# 在 set -u 下会直接报 "unbound variable" 并中断脚本。
set -eo pipefail

BASE="/mnt/d/WorkBuddy工作空间/ROS2"
WS="$HOME/usv_ws"
SRC="$WS/src"

echo "==> [1/4] 同步改动文件"
cp "$BASE/src/usv_description/urdf/usv.urdf.xacro" "$SRC/usv_description/urdf/"
cp "$BASE/src/usv_gazebo/worlds/ocean.world" "$SRC/usv_gazebo/worlds/"
cp "$BASE/src/usv_gazebo/launch/gazebo_spawn.launch.py" "$SRC/usv_gazebo/launch/"
# RViz 配置：Fixed Frame=odom、2D Goal 工具、costmap/plan 显示
mkdir -p "$SRC/usv_description/rviz"
cp "$BASE/src/usv_description/rviz/usv_view.rviz" "$SRC/usv_description/rviz/"
# 运动学驱动：新增脚本 + 构建/依赖声明 + 定位配置
mkdir -p "$SRC/usv_gazebo/scripts"
cp "$BASE/src/usv_gazebo/scripts/usv_kinematic_driver.py" "$SRC/usv_gazebo/scripts/"
cp "$BASE/src/usv_gazebo/scripts/spawn_usv_retry.py" "$SRC/usv_gazebo/scripts/"
cp "$BASE/src/usv_gazebo/CMakeLists.txt" "$SRC/usv_gazebo/"
cp "$BASE/src/usv_gazebo/package.xml" "$SRC/usv_gazebo/"
cp "$BASE/src/usv_localization/config/ekf.yaml" "$SRC/usv_localization/config/"
cp "$BASE/src/usv_navigation/config/nav2_params.yaml" "$SRC/usv_navigation/config/"
cp "$BASE/src/usv_navigation/scripts/send_waypoints.py" "$SRC/usv_navigation/scripts/"
cp "$BASE/src/usv_navigation/scripts/send_path.py" "$SRC/usv_navigation/scripts/"
cp "$BASE/src/usv_navigation/scripts/dynamic_obstacle.py" "$SRC/usv_navigation/scripts/"
cp "$BASE/src/usv_navigation/scripts/rviz_goal_bridge.py" "$SRC/usv_navigation/scripts/"
cp "$BASE/src/usv_navigation/CMakeLists.txt" "$SRC/usv_navigation/"
cp "$BASE/src/usv_navigation/package.xml" "$SRC/usv_navigation/"
# 自定义行为树：关闭 Spin 恢复动作，并把 RemovePassedGoals 半径对齐到达容差
mkdir -p "$SRC/usv_navigation/behavior_trees"
cp "$BASE/src/usv_navigation/behavior_trees/usv_through_poses.xml" "$SRC/usv_navigation/behavior_trees/"
cp "$BASE/src/usv_navigation/behavior_trees/usv_to_pose.xml" "$SRC/usv_navigation/behavior_trees/"
cp "$BASE/scripts/validate_mission.sh" "$HOME/validate_mission.sh"
cp "$BASE/scripts/diagnose_tf.sh" "$HOME/diagnose_tf.sh"
cp "$BASE/scripts/respawn_usv.sh" "$HOME/respawn_usv.sh"
cp "$BASE/scripts/diagnose_move.sh" "$HOME/diagnose_move.sh"
chmod +x "$SRC/usv_navigation/scripts/send_waypoints.py" \
         "$SRC/usv_navigation/scripts/send_path.py" \
         "$SRC/usv_navigation/scripts/dynamic_obstacle.py" \
         "$SRC/usv_navigation/scripts/rviz_goal_bridge.py" \
         "$SRC/usv_gazebo/scripts/usv_kinematic_driver.py" \
         "$SRC/usv_gazebo/scripts/spawn_usv_retry.py" \
         "$SRC/usv_gazebo/launch/gazebo_spawn.launch.py" \
         "$HOME/validate_mission.sh" \
         "$HOME/diagnose_tf.sh" \
         "$HOME/respawn_usv.sh" \
         "$HOME/diagnose_move.sh"
echo "    已同步 15 个源文件 + 3 个诊断脚本（含 2 个自定义行为树）"

echo "==> [2/4] colcon build"
cd "$WS"
colcon build --symlink-install

echo "==> [3/4] 加载环境"
source install/setup.bash

echo "==> [4/4] 静态验证"
echo "-- 世界障碍物位置（应为 4,4 / 8,-4 / 13,0）--"
grep -nE "4\.0 4\.0|8\.0 -4\.0|13\.0 0" "$SRC/usv_gazebo/worlds/ocean.world"
echo "-- 帧一致性（三处 global_frame 应为 odom）--"
grep -n "global_frame:" "$SRC/usv_navigation/config/nav2_params.yaml"
echo "-- 运动学驱动：URDF 应为非 static、gravity=0，差速插件已注释 --"
grep -n "<static>false</static>\|libgazebo_ros_diff_drive.so" "$SRC/usv_description/urdf/usv.urdf.xacro"
grep -n "<gravity>0 0 0</gravity>" "$SRC/usv_gazebo/worlds/ocean.world"
echo "-- 运动学驱动节点已在 launch 中启动 --"
grep -n "usv_kinematic_driver.py" "$SRC/usv_gazebo/launch/gazebo_spawn.launch.py"
test -x "$SRC/usv_gazebo/scripts/usv_kinematic_driver.py" && echo "    驱动脚本可执行 OK"
echo "-- 驱动应使用 set_entity_state，world 应加载 gazebo_ros_state 插件 --"
grep -n "set_entity_state\|set_model_state" "$SRC/usv_gazebo/scripts/usv_kinematic_driver.py" | head -8
grep -n "libgazebo_ros_state.so" "$SRC/usv_gazebo/worlds/ocean.world"
echo "-- spawn 应为带重试的 spawn_usv_retry.py（非一次性 spawn_entity.py）--"
grep -n "spawn_usv_retry.py\|spawn_entity.py" "$SRC/usv_gazebo/launch/gazebo_spawn.launch.py"
test -x "$SRC/usv_gazebo/scripts/spawn_usv_retry.py" && echo "    spawn 重试脚本可执行 OK"
echo "-- spawn z 应为 0.28 --"
grep -n "default_value='0.28'" "$SRC/usv_gazebo/launch/gazebo_spawn.launch.py"
echo "-- TF 发布（仅 EKF 应为 true）--"
grep -n "publish_tf:" "$SRC/usv_localization/config/ekf.yaml"
echo "-- EKF 不融合 IMU（imu0_config 全 false）--"
grep -n -A3 "imu0_config:" "$SRC/usv_localization/config/ekf.yaml"
echo "-- costmap（rolling_window 应为 true，width/height 40）--"
grep -nE "rolling_window:|width: 40|height: 40|track_unknown_space" "$SRC/usv_navigation/config/nav2_params.yaml" | head -8
echo "-- 连续路径客户端 send_path.py（NavigateThroughPoses，无逐点停顿）--"
grep -n "NavigateThroughPoses\|navigate_through_poses\|send_path.py" \
  "$SRC/usv_navigation/scripts/send_path.py" \
  "$SRC/usv_navigation/CMakeLists.txt" | head -8
test -x "$SRC/usv_navigation/scripts/send_path.py" && echo "    send_path.py 可执行 OK"
echo "-- 闭环判定应基于首末航点，且跳过已到达航点 --"
grep -n "CLOSE_LOOP_TOL\|ARRIVAL_TOL\|first\[0\] - last\[0\]\|already reached\|closing_xy" \
  "$SRC/usv_navigation/scripts/send_path.py" | head -12
echo "-- 默认航线应为圆滑闭合回路（最大转角 45°，避开障碍）--"
grep -n "(6.5, 0.5)\|(16.0, -5.0)\|(3.0, -4.5)" "$SRC/usv_navigation/scripts/send_path.py"
echo "-- 卡死诊断应打印 cmd_vel 与 STUCK 标记 --"
grep -n "WATCH:\|_on_cmd\|STUCK" "$SRC/usv_navigation/scripts/send_path.py" | head -8
echo "-- 两个易死锁开关必须为 false（预瞄死锁 cmd 全零 / 弯道绕圈）--"
grep -n "use_rotate_to_heading\|use_velocity_scaled_lookahead_dist\|min_lookahead_dist\|xy_goal_tolerance" \
  "$SRC/usv_navigation/config/nav2_params.yaml" | head -10
echo "-- 自定义行为树：radius > xy_goal_tolerance，global_frame=odom，无 Spin/BackUp --"
grep -n "RemovePassedGoals\|global_frame\|Spin\|BackUp" \
  "$SRC/usv_navigation/behavior_trees/usv_through_poses.xml" \
  "$SRC/usv_navigation/behavior_trees/usv_to_pose.xml"
grep -n "behavior_trees" "$SRC/usv_navigation/CMakeLists.txt"
echo "-- 航点/动态障碍一致性 --"
grep -n "goal_checker_plugins\|desired_linear_vel\|min_approach_linear_velocity\|approach_velocity_scaling_dist\|use_collision_detection\|use_regulated_linear_velocity_scaling\|max_angular_accel\|allow_reversing\|lookahead_dist\|use_velocity_scaled_lookahead_dist\|waypoint_pause_duration\|bt_default_timeout\|required_movement_radius\|movement_time_allowance\|xy_goal_tolerance\|yaw_goal_tolerance\|use_rotate_to_heading\|obstacle_min_range" "$SRC/usv_navigation/config/nav2_params.yaml"
grep -n "frame_id =" "$SRC/usv_navigation/scripts/dynamic_obstacle.py"
echo "-- 可见障碍球：world 模型与脚本联动 --"
grep -n "dynamic_obstacle_vis" "$SRC/usv_gazebo/worlds/ocean.world" \
  "$SRC/usv_navigation/scripts/dynamic_obstacle.py"
echo "-- costmap 动态障碍应 clearing:true（否则留下永久墙）--"
grep -n -A8 "dynamic_obstacles:" "$SRC/usv_navigation/config/nav2_params.yaml" | grep -E "dynamic_obstacles:|clearing:|data_type:"
echo "-- RViz 点选目标：Fixed Frame=odom + SetGoal(发布/goal_pose) + 桥接脚本 --"
grep -n "Fixed Frame\|rviz_default_plugins/SetGoal\|/goal_pose" "$SRC/usv_description/rviz/usv_view.rviz"
grep -n "goal_pose\|NavigateToPose\|behavior_tree" "$SRC/usv_navigation/scripts/rviz_goal_bridge.py" | head -8
echo "-- xacro 展开 --"
xacro "$SRC/usv_description/urdf/usv.urdf.xacro" > "$HOME/usv.urdf"
echo "    xacro OK ($(wc -c < "$HOME/usv.urdf") bytes)"

echo
echo "✅ 编译与静态验证完成"
echo "下一步：终端A执行  ros2 launch usv_bringup sim.launch.py"
echo "        终端B执行  bash ~/validate_mission.sh"
