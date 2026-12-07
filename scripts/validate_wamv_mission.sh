#!/usr/bin/env bash
# WAM-V 分支一键实跑验证：推力链 -> 自主导航 -> 航路规划 -> 动态避障
# 前提：终端 A 已运行 ros2 launch usv_bringup wamv_sim.launch.py
# 用法：bash ~/validate_wamv_mission.sh
# 不使用 -u：ROS2 setup.bash 可能引用未设置的 COLCON_TRACE 等可选变量。
set -o pipefail
source "$HOME/usv_ws/install/setup.bash"

echo "========== 1) 导航节点生命周期 =========="
for n in controller_server planner_server behavior_server bt_navigator waypoint_follower; do
    printf "    %-22s " "$n"
    ros2 lifecycle get "/$n" 2>/dev/null || echo "NO NODE"
done

echo
echo "========== 2) WAM-V 推力链 =========="
printf "    thrust controller 节点: "
ros2 node list 2>/dev/null | grep -q wamv_thrust_controller && echo "OK" || echo "MISSING"
printf "    gazebo_ros_force 话题:  "
timeout 4 ros2 topic hz /thrust_wrench 2>&1 | head -2 | tail -1 || echo "NO DATA"

echo
echo "========== 3) 启动动态避障节点（后台）=========="
ros2 run usv_navigation dynamic_obstacle.py -- --center-x 8.0 --amplitude 3.0 --speed 0.5 --radius 0.6 \
    > /tmp/wamv_dyn_obs.log 2>&1 &
OBS_PID=$!
sleep 2
printf "    /dynamic_obstacles 频率: "
timeout 4 ros2 topic hz /dynamic_obstacles 2>&1 | head -2 | tail -1 || echo "NO DATA"

echo
echo "========== 4) 发送闭环航线（后台，最长 180s）=========="
timeout 180 ros2 run usv_navigation send_path_wamv.py 2>&1 | tee /tmp/wamv_mission.log &
MISSION_PID=$!

echo "    采集 /cmd_vel 20 秒用于判定..."
timeout 20 ros2 topic echo /cmd_vel > /tmp/wamv_cmd_check.log 2>&1

echo
echo "========== 5) 判定结果 =========="
NONZERO=$(awk '
    /^linear:/ {in_linear=1; next}
    /^angular:/ {in_linear=0}
    in_linear && $1 == "x:" && ($2 + 0) > 0.05 {n++}
    END {print n+0}
' /tmp/wamv_cmd_check.log 2>/dev/null || echo 0)
SAMPLES=$(grep -c '^linear:' /tmp/wamv_cmd_check.log 2>/dev/null || echo 0)
echo "    /cmd_vel 样本数: $SAMPLES"
echo "    非零 linear.x 次数: $NONZERO"
echo "--- 任务日志尾部 ---"
tail -15 /tmp/wamv_mission.log | sed 's/^/        /'
echo "--- 动态障碍日志 ---"
tail -5 /tmp/wamv_dyn_obs.log | sed 's/^/        /'

echo
if [ "$NONZERO" -gt 3 ]; then
    echo "✅ PASS — controller 持续发出非零前进速度，WAM-V 应在移动"
else
    echo "❌ FAIL — cmd_vel 几乎全零"
    echo "   排查顺序："
    echo "   1. thrust controller 日志是否有 get_entity_state 报错"
    echo "   2. /thrust_wrench 的 force.x 是否非零（非零但船不动=力方向或模型问题）"
    echo "   3. 航点日志是否提示 already reached 或 goal rejected"
fi

echo
echo "========== 清理 =========="
kill "$MISSION_PID" 2>/dev/null || true
kill "$OBS_PID" 2>/dev/null || true
wait "$MISSION_PID" 2>/dev/null || true
wait "$OBS_PID" 2>/dev/null || true
echo "done"
