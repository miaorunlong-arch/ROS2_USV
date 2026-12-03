#!/usr/bin/env bash
# 同步 feature/wamv-thruster 分支的 WAM-V 文件到 WSL 工作空间 + 编译 + 静态验证
# 用法：复制到 WSL home 目录后执行  bash ~/sync_wamv.sh
# 不会覆盖 main 分支的运动学驱动文件；WAM-V 使用独立的文件名。
set -eo pipefail

BASE="/mnt/d/WorkBuddy工作空间/ROS2"
WS="$HOME/usv_ws"
SRC="$WS/src"

echo "==> [1/4] 同步 WAM-V 分支文件（独立文件名，不覆盖 main）"
mkdir -p "$SRC/usv_description/urdf" "$SRC/usv_gazebo/worlds" \
         "$SRC/usv_gazebo/launch" "$SRC/usv_gazebo/scripts" \
         "$SRC/usv_bringup/launch"

# WAM-V 双体船模型
cp "$BASE/src/usv_description/urdf/wam_v.urdf.xacro" "$SRC/usv_description/urdf/"
# WAM-V 世界（重力 0，含障碍）
cp "$BASE/src/usv_gazebo/worlds/ocean_wamv.world" "$SRC/usv_gazebo/worlds/"
# 推力控制节点（替换运动学驱动）
cp "$BASE/src/usv_gazebo/scripts/wamv_thrust_controller.py" "$SRC/usv_gazebo/scripts/"
# launch
cp "$BASE/src/usv_gazebo/launch/wamv_spawn.launch.py" "$SRC/usv_gazebo/launch/"
cp "$BASE/src/usv_bringup/launch/wamv_sim.launch.py" "$SRC/usv_bringup/launch/"
# 构建声明（安装新脚本）
cp "$BASE/src/usv_gazebo/CMakeLists.txt" "$SRC/usv_gazebo/"

chmod +x "$SRC/usv_gazebo/scripts/wamv_thrust_controller.py" \
         "$SRC/usv_gazebo/launch/wamv_spawn.launch.py" \
         "$SRC/usv_bringup/launch/wamv_sim.launch.py"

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
ls "$ROS_DISTRO" >/dev/null 2>&1 || true
if ls /opt/ros/$ROS_DISTRO/lib/libgazebo_ros_force.so >/dev/null 2>&1; then
  echo "    libgazebo_ros_force.so OK"
else
  echo "    [警告] 未找到 libgazebo_ros_force.so，请 sudo apt install ros-$ROS_DISTRO-gazebo-ros-pkgs"
fi
echo "-- 新 launch 文件 --"
ros2 launch usv_bringup wamv_sim.launch.py --show-args 2>&1 | head -20 || true

echo
echo "✅ WAM-V 分支同步与编译完成"
echo "下一步：终端A执行  ros2 launch usv_bringup wamv_sim.launch.py"
echo "        终端B执行  bash ~/validate_mission.sh"
