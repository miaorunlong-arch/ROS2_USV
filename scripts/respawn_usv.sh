#!/usr/bin/env bash
# 检查并在必要时重新生成 Gazebo 中的 USV 模型。
# 用法：bash ~/respawn_usv.sh
# 不使用 -u：ROS2 setup.bash 可能引用未设置的 COLCON_TRACE 等可选变量。
set -o pipefail
source "$HOME/usv_ws/install/setup.bash"

echo "==> [1/4] 检查是否有残留的旧进程"
ps -ef | grep -E "gzserver|gzclient|spawn_entity|usv_kinematic_driver" | grep -v grep || true

echo
echo "==> [2/4] 查询 usv 实体当前状态"
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'usv', reference_frame: 'world'}"

echo
echo "==> [3/4] 删除可能残留的同名实体（失败可忽略）"
ros2 service call /gazebo/delete_entity gazebo_msgs/srv/DeleteEntity \
  "{name: 'usv'}" || true
sleep 2

echo
echo "==> [4/4] 重新 spawn（等待 robot_description 就绪）"
ros2 run gazebo_ros spawn_entity.py \
  -topic robot_description -entity usv -x 0 -y 0 -z 0.28

echo
echo "==> 再次确认实体"
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'usv', reference_frame: 'world'}"

echo
echo "提示：若实体 pose 立刻跳到旧任务终点（如 18,-7），说明旧的"
echo "      usv_kinematic_driver 进程还在，请 Ctrl+C 整个 launch 后干净重启。"
