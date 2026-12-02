#!/usr/bin/env bash
# USV 仿真环境一键验证脚本（在 WSL2 / Ubuntu 22.04 中运行）
#
# 用法:
#   chmod +x scripts/verify_on_linux.sh
#   ./scripts/verify_on_linux.sh            # 完整验证：编译 + 分层启动 + 话题/TF 检查
#   ./scripts/verify_on_linux.sh --build-only   # 仅编译
#
# 产物:
#   - 终端实时输出每一项 PASS / FAIL
#   - verify_report.txt 验证报告（保存在工作空间根目录）

# 不使用 -u：ROS2 setup.bash 可能引用未设置的 COLCON_TRACE 等可选变量。
set -o pipefail
WORKSPACE="${USV_WS:-$HOME/usv_ws}"
REPORT="$(cd "$(dirname "$0")/.." && pwd)/verify_report.txt"
BUILD_ONLY=false
[ "${1:-}" = "--build-only" ] && BUILD_ONLY=true

PASS=0
FAIL=0
PIDS=""

log() { echo "$1" | tee -a "$REPORT"; }
check() {
  local desc="$1"; shift
  if "$@" >/dev/null 2>&1; then
    log "  [PASS] $desc"; PASS=$((PASS+1))
  else
    log "  [FAIL] $desc"; FAIL=$((FAIL+1))
  fi
}
wait_topic() {
  local topic="$1" timeout="${2:-40}" i=0
  while [ "$i" -lt "$timeout" ]; do
    ros2 topic list 2>/dev/null | grep -Fxq "$topic" && return 0
    sleep 1; i=$((i+1))
  done
  return 1
}
cleanup() {
  [ -n "$PIDS" ] && kill $PIDS 2>/dev/null || true
}
trap cleanup EXIT

: > "$REPORT"
log "=========================================="
log " USV 仿真环境验证报告  $(date '+%Y-%m-%d %H:%M:%S')"
log " 工作空间: $WORKSPACE"
log "=========================================="

# ---------- 前置检查 ----------
log ""
log "[0/5] 环境前置检查"
check "Ubuntu 22.04 (jammy)" bash -c 'grep -q jammy /etc/os-release'
check "ROS2 Humble 已 source" bash -c 'test -d /opt/ros/humble'
check "colcon 可用" bash -c 'command -v colcon'
check "gazebo11 可用" bash -c 'command -v gazebo'
check "工程源码存在" bash -c "test -d $WORKSPACE/src"

# ---------- 编译 ----------
log ""
log "[1/5] 编译工程 (colcon build)"
cd "$WORKSPACE" || { log "  [FAIL] 无法进入工作空间"; exit 1; }
BUILD_LOG="$WORKSPACE/colcon_build.log"
colcon build --symlink-install 2>&1 | tee "$BUILD_LOG"
if [ "${PIPESTATUS[0]}" -eq 0 ]; then
  log "  [PASS] colcon build 成功"
  PASS=$((PASS+1))
else
  log "  [FAIL] colcon build 失败，详见 $BUILD_LOG"
  FAIL=$((FAIL+1))
  log "------------------------------------------"
  log " 结果: PASS=$PASS  FAIL=$FAIL"
  exit 1
fi

if $BUILD_ONLY; then
  log "------------------------------------------"
  log " (仅编译模式) 结果: PASS=$PASS  FAIL=$FAIL"
  exit 0
fi

# shellcheck disable=SC1090
source "$WORKSPACE/install/setup.bash"

log ""
log "[2/5] 包与模型检查"
for p in usv_description usv_gazebo usv_localization usv_navigation usv_bringup; do
  check "包 $p 已安装" bash -c "ros2 pkg prefix $p"
done
check "xacro 可展开 URDF" bash -c "xacro $WORKSPACE/src/usv_description/urdf/usv.urdf.xacro > /dev/null"

# ---------- 启动仿真 ----------
log ""
log "[3/5] 启动 Gazebo + 传感器话题检查"
ros2 launch usv_gazebo gazebo_spawn.launch.py > /tmp/usv_gazebo.log 2>&1 &
PIDS="$PIDS $!"
sleep 20
for t in /camera/image_raw /camera/camera_info /imu/data /gps/fix /scan /odom; do
  check "话题 $t 发布" bash -c "wait_topic() { for i in \$(seq 1 40); do ros2 topic list 2>/dev/null | grep -Fxq \"\$1\" && return 0; sleep 1; done; return 1; }; wait_topic $t"
done
check "odom 有数据" bash -c "timeout 10 ros2 topic hz /odom"

# ---------- 启动定位 ----------
log ""
log "[4/5] 启动定位并检查融合话题/TF"
ros2 launch usv_localization localization.launch.py > /tmp/usv_localization.log 2>&1 &
PIDS="$PIDS $!"
sleep 12
for t in /odometry/local /odometry/gps /odometry/filtered; do
  check "话题 $t 发布" bash -c "for i in \$(seq 1 40); do ros2 topic list 2>/dev/null | grep -Fxq \"\$1\" && exit 0; sleep 1; done; exit 1" _ "$t"
done
check "TF map->odom 可用" bash -c "timeout 15 ros2 run tf2_ros tf2_echo map odom"
check "TF odom->base_link 可用" bash -c "timeout 15 ros2 run tf2_ros tf2_echo odom base_link"

# ---------- 启动导航 ----------
log ""
log "[5/5] 启动 Nav2 + 航点任务 + 动态避障"
ros2 launch usv_navigation navigation.launch.py > /tmp/usv_navigation.log 2>&1 &
PIDS="$PIDS $!"
sleep 20
check "controller_server 激活" bash -c "timeout 10 ros2 lifecycle get /controller_server | grep -q active"
check "planner_server 激活" bash -c "timeout 10 ros2 lifecycle get /planner_server | grep -q active"
check "全局路径话题 /plan 存在" bash -c "for i in \$(seq 1 30); do ros2 topic list 2>/dev/null | grep -Fxq /plan && exit 0; sleep 1; done; exit 1"

ros2 run usv_navigation dynamic_obstacle.py > /tmp/usv_dynamic_obstacle.log 2>&1 &
PIDS="$PIDS $!"
sleep 5
check "动态障碍物话题 /dynamic_obstacles 发布" bash -c "for i in \$(seq 1 20); do ros2 topic list 2>/dev/null | grep -Fxq /dynamic_obstacles && exit 0; sleep 1; done; exit 1"

ros2 run usv_navigation send_waypoints.py > /tmp/usv_waypoints.log 2>&1 &
PIDS="$PIDS $!"
sleep 15
check "航点任务已接收" bash -c "grep -q 'Goal accepted' /tmp/usv_waypoints.log"
check "融合位姿 /odometry/filtered 有数据输出" bash -c "timeout 12 ros2 topic echo /odometry/filtered > /tmp/usv_odom_echo.log 2>&1; grep -q 'header' /tmp/usv_odom_echo.log"

log ""
log "------------------------------------------"
log " 最终结果:  PASS=$PASS   FAIL=$FAIL"
log " 详细报告: $REPORT"
log " 日志: /tmp/usv_gazebo.log /tmp/usv_localization.log /tmp/usv_navigation.log"
log "------------------------------------------"
[ "$FAIL" -eq 0 ]
