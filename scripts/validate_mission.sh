#!/usr/bin/env bash
# 自动发航点并用数据判定船是否真的在走（无需肉眼盯 Gazebo）
# 前提：sim.launch.py 已在另一个终端运行
# 用法：bash ~/validate_mission.sh
# 不使用 -u：ROS2 setup.bash 可能引用未设置的 COLCON_TRACE 等可选变量。
set -o pipefail
source "$HOME/usv_ws/install/setup.bash"

echo "==> 检查导航节点与生命周期状态"
for n in controller_server planner_server behavior_server bt_navigator waypoint_follower; do
    printf "    %-20s " "$n"
    ros2 lifecycle get "/$n" 2>/dev/null || echo "NO NODE"
done

echo
echo "==> 发航点（odom 帧，默认，绕开障碍物膨胀区）"
timeout 30 ros2 run usv_navigation send_waypoints.py -- \
    --waypoints 3,0 6,2.5 9,0 6,-2.5 0,0 2>&1 | tee /tmp/mission.log &
MITEM_PID=$!

echo "==> 采集 /cmd_vel 12 秒（后台）"
timeout 12 ros2 topic echo /cmd_vel > /tmp/cmd_vel_check.log 2>&1 &
sleep 12
kill "$MITEM_PID" 2>/dev/null || true
wait "$MITEM_PID" 2>/dev/null || true

echo
echo "==> 判定结果"
# 只统计 linear 段内的 x 分量；旧写法把 "linear:" 行头也算进去，会误判 PASS。
NONZERO=$(awk '
    /^linear:/ {in_linear=1; next}
    /^angular:/ {in_linear=0}
    in_linear && $1 == "x:" && ($2 + 0) > 0.05 {n++}
    END {print n+0}
' /tmp/cmd_vel_check.log 2>/dev/null || echo 0)
SAMPLES=$(grep -c '^linear:' /tmp/cmd_vel_check.log 2>/dev/null || echo 0)
echo "    /cmd_vel 样本数: $SAMPLES"
echo "    非零 linear.x 出现次数: $NONZERO"
echo "    航点日志:"
sed 's/^/        /' /tmp/mission.log | tail -12

echo
if [ "$NONZERO" -gt 3 ]; then
    echo "✅ PASS — controller 持续发出非零前进速度，船应已在移动"
else
    echo "❌ FAIL — cmd_vel 几乎全零，controller 仍判定已到达或目标不可达"
    echo "   请把航点日志贴出，并回看导航终端 controller_server 的报错"
fi
