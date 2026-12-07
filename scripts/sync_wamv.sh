#!/usr/bin/env bash
# 同步 feature/wamv-thruster 分支的 WAM-V 文件到 WSL 工作空间 + 编译 + 静态验证
# 用法：复制到 WSL home 目录后执行  bash ~/sync_wamv.sh
# 不会覆盖 main 分支的运动学驱动文件；WAM-V 使用独立的文件名。
set -eo pipefail

BASE="/mnt/d/WorkBuddy工作空间/ROS2"
WS="$HOME/usv_ws"
SRC="$WS/src"

# WAM-V 力推进依赖 Gazebo Classic 插件 libgazebo_ros_force.so，
# 该插件只有 Humble 发布（Jazzy 只保留 gazebo_msgs）。
# 若机器上同时装了 Jazzy，必须显式切回 Humble，否则编译虽过、运行必失败。
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi
echo ">>> 当前 ROS_DISTRO=$ROS_DISTRO（本分支必须为 humble）"

echo "==> [1/4] 同步 WAM-V 分支文件（独立文件名，不覆盖 main）"
# 按各包 CMakeLists 的 install(DIRECTORY) 清单，整目录同步：
# 目录缺失会让 ament_cmake_symlink_install_directory() 直接报错中断构建。
# 用整目录同步而非逐点列举，避免再次漏拷 urdf/launch/rviz/config 等。
for spec in \
  "usv_description urdf launch rviz" \
  "usv_gazebo worlds launch config" \
  "usv_localization config launch" \
  "usv_navigation behavior_trees config launch" \
  "usv_bringup launch"; do
  set -- $spec
  pkg=$1
  shift
  for d in "$@"; do
    mkdir -p "$SRC/$pkg/$d"
    cp -r "$BASE/src/$pkg/$d/." "$SRC/$pkg/$d/"
  done
done
mkdir -p "$SRC/usv_gazebo/scripts" "$SRC/usv_navigation/scripts"

# 每个 ROS2 包都必须有 package.xml + CMakeLists.txt，否则 colcon 直接报
# "File .../package.xml does not exist" 并中断整个构建。
# 这里统一补齐所有包的元数据，避免工作区被部分同步后留下残缺包。
for pkg in usv_description usv_gazebo usv_localization usv_navigation usv_bringup; do
  mkdir -p "$SRC/$pkg"
  [ -f "$BASE/src/$pkg/package.xml" ] && cp "$BASE/src/$pkg/package.xml" "$SRC/$pkg/"
  [ -f "$BASE/src/$pkg/CMakeLists.txt" ] && cp "$BASE/src/$pkg/CMakeLists.txt" "$SRC/$pkg/"
done

# WAM-V 双体船模型
cp "$BASE/src/usv_description/urdf/wam_v.urdf.xacro" "$SRC/usv_description/urdf/"
# WAM-V 世界（重力 0，含障碍）
cp "$BASE/src/usv_gazebo/worlds/ocean_wamv.world" "$SRC/usv_gazebo/worlds/"
# 推力控制节点（替换运动学驱动）
cp "$BASE/src/usv_gazebo/scripts/wamv_thrust_controller.py" "$SRC/usv_gazebo/scripts/"
# launch
cp "$BASE/src/usv_gazebo/launch/wamv_spawn.launch.py" "$SRC/usv_gazebo/launch/"
cp "$BASE/src/usv_bringup/launch/wamv_sim.launch.py" "$SRC/usv_bringup/launch/"
# ---- 导航 / 航路规划 / 动态避障（WAM-V 专用，独立文件名）----
cp "$BASE/src/usv_navigation/config/nav2_params_wamv.yaml" "$SRC/usv_navigation/config/"
cp "$BASE/src/usv_navigation/behavior_trees/usv_through_poses_wamv.xml" "$SRC/usv_navigation/behavior_trees/"
cp "$BASE/src/usv_navigation/behavior_trees/usv_to_pose_wamv.xml" "$SRC/usv_navigation/behavior_trees/"
cp "$BASE/src/usv_navigation/launch/navigation_wamv.launch.py" "$SRC/usv_navigation/launch/"
cp "$BASE/src/usv_navigation/scripts/send_path_wamv.py" "$SRC/usv_navigation/scripts/"
cp "$BASE/src/usv_navigation/scripts/rviz_goal_bridge_wamv.py" "$SRC/usv_navigation/scripts/"
# CMakeLists 的 install(PROGRAMS) 同时安装 main 与 WAM-V 的全部脚本；
# 只同步 WAM-V 脚本会导致 ament_cmake_symlink_install_programs() 报 can't find。
cp "$BASE/src/usv_navigation/scripts/"*.py "$SRC/usv_navigation/scripts/"
cp "$BASE/src/usv_gazebo/scripts/"*.py "$SRC/usv_gazebo/scripts/"
cp "$BASE/scripts/validate_wamv_mission.sh" "$HOME/validate_wamv_mission.sh"

chmod +x "$SRC/usv_gazebo/scripts/"*.py \
         "$SRC/usv_gazebo/launch/wamv_spawn.launch.py" \
         "$SRC/usv_bringup/launch/wamv_sim.launch.py" \
         "$SRC/usv_navigation/launch/navigation_wamv.launch.py" \
         "$SRC/usv_navigation/scripts/"*.py \
         "$HOME/validate_wamv_mission.sh"

echo "==> [2/4] colcon build"
cd "$WS"
colcon build --symlink-install

echo "==> [3/4] 加载环境"
source install/setup.bash

echo "==> [4/4] 静态验证"
echo "-- WAM-V 模型：应有 force 插件 + 双浮筒，无差速/运动学依赖 --"
grep -n "libgazebo_ros_force.so\|force_frame\|pontoon_port\|thruster_port" \
  "$SRC/usv_description/urdf/wam_v.urdf.xacro" | head -12
echo "-- xacro 展开 --"
xacro "$SRC/usv_description/urdf/wam_v.urdf.xacro" > "$HOME/wam_v.urdf"
echo "    xacro OK ($(wc -c < "$HOME/wam_v.urdf") bytes)"
echo "-- 推力控制器已安装 --"
ros2 pkg executables usv_gazebo | grep wamv_thrust_controller || true
test -x "$SRC/usv_gazebo/scripts/wamv_thrust_controller.py" && echo "    控制脚本可执行 OK"
echo "-- ROS2 force 插件存在 --"
if [ "$ROS_DISTRO" != "humble" ]; then
  echo "    [错误] 当前 ROS_DISTRO=$ROS_DISTRO；WAM-V 力插件仅 Humble 发布，请先切回 Humble"
elif ls /opt/ros/$ROS_DISTRO/lib/libgazebo_ros_force.so >/dev/null 2>&1; then
  echo "    libgazebo_ros_force.so OK"
else
  echo "    [警告] 未找到 libgazebo_ros_force.so，请 sudo apt install ros-humble-gazebo-ros-pkgs"
fi
echo "-- WAM-V 导航配置：船体尺寸/预瞄/避障参数应为 WAM-V 值 --"
grep -nE "robot_radius: 1.15|inflation_radius: 1.6|lookahead_dist: 2.2|obstacle_min_range: 1.3" \
  "$SRC/usv_navigation/config/nav2_params_wamv.yaml" | head -8
echo "-- 行为树 RemovePassedGoals radius 应 1.5 且 global_frame=odom --"
grep -n "RemovePassedGoals" "$SRC/usv_navigation/behavior_trees/usv_through_poses_wamv.xml"
echo "-- WAM-V 导航脚本已安装 --"
ros2 pkg executables usv_navigation | grep -E "send_path_wamv|rviz_goal_bridge_wamv" || true
echo "-- wamv_sim 应引用 navigation_wamv.launch.py --"
grep -n "navigation_wamv.launch.py" "$SRC/usv_bringup/launch/wamv_sim.launch.py"
echo "-- launch 文件可解析 --"
ros2 launch usv_bringup wamv_sim.launch.py --show-args 2>&1 | head -20 || true

echo
echo "✅ WAM-V 分支同步与编译完成"
echo "下一步：终端A执行  ros2 launch usv_bringup wamv_sim.launch.py"
echo "        终端B执行  bash ~/validate_wamv_mission.sh"
