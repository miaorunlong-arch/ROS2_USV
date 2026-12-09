#!/usr/bin/env bash
# 同步 WAM-V 的 Jazzy / Gazebo Harmonic 适配到 WSL 工作空间 + 编译 + 静态验证
# 用法：cp 到 WSL home 后执行  bash ~/sync_wamv_jazzy.sh
# 不改动 main 分支文件；Jazzy 专用文件均为独立文件名。
set -eo pipefail

BASE="/mnt/d/WorkBuddy工作空间/ROS2"
WS="$HOME/usv_ws"
SRC="$WS/src"

# 显式 source Jazzy，避免终端里残留其它 ROS 版本
if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
fi
echo ">>> 当前 ROS_DISTRO=$ROS_DISTRO（本脚本需要 jazzy）"

echo "==> [0/4] 清理残留的 VRX 波浪插件 GUI 配置"
# 之前若装过 VRX / RobotX，Gazebo 会把 vrx::WaveVisual 存进默认 gui.config，
# 但当前系统没有 libWaveVisual.so，每次启动都会刷
#   Failed to load system plugin [libWaveVisual.so]
# 备份后删除，让 Gazebo 下次启动自动重建干净的默认 GUI 配置。
for cfg in "$HOME"/.gz/sim/*/gui.config "$HOME"/.gz/sim/*/playback_gui.config; do
  [ -f "$cfg" ] || continue
  if grep -q "WaveVisual\|vrx::" "$cfg"; then
    cp -f "$cfg" "$cfg.bak-vrx"
    rm -f "$cfg"
    echo "    已清理并备份: $cfg -> $cfg.bak-vrx"
  fi
done
echo "    (无输出即表示默认 GUI 配置本来就干净)"

echo "==> [1/4] 全量同步包元数据与目录（按 CMakeLists 安装清单）"
for spec in \
  "usv_description urdf launch rviz meshes" \
  "usv_gazebo worlds launch config" \
  "usv_localization config launch" \
  "usv_navigation behavior_trees config launch" \
  "usv_bringup launch"; do
  set -- $spec
  pkg=$1
  shift
  for d in "$@"; do
    mkdir -p "$SRC/$pkg/$d"
    # meshes 目录可能不在仓库里（二进制按需下载），源不存在时跳过而非中断
    if [ -d "$BASE/src/$pkg/$d" ]; then
      cp -r "$BASE/src/$pkg/$d/." "$SRC/$pkg/$d/"
    fi
  done
done
for pkg in usv_description usv_gazebo usv_localization usv_navigation usv_bringup; do
  mkdir -p "$SRC/$pkg"
  [ -f "$BASE/src/$pkg/package.xml" ] && cp "$BASE/src/$pkg/package.xml" "$SRC/$pkg/"
  [ -f "$BASE/src/$pkg/CMakeLists.txt" ] && cp "$BASE/src/$pkg/CMakeLists.txt" "$SRC/$pkg/"
done

# 防呆：整目录同步会把 main 的旧 sim.launch.py 也带进来，它加载的是旧平板船 +
# ocean.world。误用 `ros2 launch usv_bringup sim.launch.py` 会看到旧船却以为
# WAM-V 没生效。这里直接改名禁用，让旧命令明确失败；回退 main 时重跑 main 的
# 同步脚本即可把 sim.launch.py 恢复。
if [ -f "$SRC/usv_bringup/launch/sim.launch.py" ]; then
  mv "$SRC/usv_bringup/launch/sim.launch.py" "$SRC/usv_bringup/launch/sim.launch.py.main-disabled"
  echo "    已禁用 main 旧 launch: sim.launch.py -> sim.launch.py.main-disabled"
fi

echo "==> [2/4] 同步 WAM-V Jazzy 专用文件"

# --- VRX 官方 WAM-V mesh / 贴图（从 jsdelivr CDN 下载，WSL 里稳定） ---
# 二进制不入库，同步时按需下载到 src/usv_description/meshes/wamv。
# 目录布局与 VRX 官方一致，因为 engine/propeller 的 DAE 内嵌
# ../../WAM-V-Base/mesh/WamV.png 相对路径。已存在且大小正确的文件会跳过。
MESH_DIR="$SRC/usv_description/meshes/wamv"
mkdir -p "$MESH_DIR/WAM-V-Base/mesh" "$MESH_DIR/engine/mesh" "$MESH_DIR/propeller/mesh"
VRX_CDN="https://cdn.jsdelivr.net/gh/osrf/vrx@7609d1bd90ce7edb29d040a082f949e8b089c864/vrx_urdf/wamv_description/models"
# 格式: "相对路径:期望字节数"
MESH_MANIFEST="
WAM-V-Base/mesh/WAM-V-Base.dae:911707
WAM-V-Base/mesh/WAM-V_Albedo.png:6636672
WAM-V-Base/mesh/WAM-V_Normal.png:5036763
WAM-V-Base/mesh/WAM-V_Roughness.png:3134399
WAM-V-Base/mesh/WAM-V_Metalness.png:240962
WAM-V-Base/mesh/WamV.png:1959532
engine/mesh/engine.dae:39419
propeller/mesh/propeller.dae:26446
"
echo "$MESH_MANIFEST" | while read -r line; do
  [ -z "$line" ] && continue
  rel="${line%%:*}"; expect="${line##*:}"
  dst="$MESH_DIR/$rel"
  if [ -f "$dst" ] && [ "$(wc -c < "$dst")" -eq "$expect" ]; then
    echo "    mesh 已存在跳过: $rel"
    continue
  fi
  echo "    mesh 下载: $rel"
  curl -fsSL --retry 3 --max-time 180 "$VRX_CDN/$rel" -o "$dst" || \
    echo "    [警告] 下载失败: $rel（可手动重跑本脚本）"
done

mkdir -p "$SRC/usv_gazebo/scripts" "$SRC/usv_navigation/scripts"
cp "$BASE/src/usv_description/urdf/wam_v_jazzy.urdf.xacro" "$SRC/usv_description/urdf/"
cp "$BASE/src/usv_gazebo/worlds/ocean_wamv_jazzy.sdf" "$SRC/usv_gazebo/worlds/"
cp "$BASE/src/usv_gazebo/config/bridge_wamv_jazzy.yaml" "$SRC/usv_gazebo/config/"
cp "$BASE/src/usv_gazebo/launch/wamv_jazzy_spawn.launch.py" "$SRC/usv_gazebo/launch/"
cp "$BASE/src/usv_localization/launch/localization_jazzy.launch.py" "$SRC/usv_localization/launch/"
cp "$BASE/src/usv_navigation/config/nav2_params_wamv_jazzy.yaml" "$SRC/usv_navigation/config/"
cp "$BASE/src/usv_navigation/launch/navigation_jazzy.launch.py" "$SRC/usv_navigation/launch/"
cp "$BASE/src/usv_bringup/launch/wamv_jazzy_sim.launch.py" "$SRC/usv_bringup/launch/"
# RViz 专用配置：默认 usv_view.rviz 读 /home/miao/usv.urdf（main 旧平板船），
# 本分支用独立配置指向 /home/miao/wam_v_jazzy.urdf，避免 RViz 里显示旧船。
cp "$BASE/src/usv_description/rviz/usv_view_wamv_jazzy.rviz" "$SRC/usv_description/rviz/"
cp "$BASE/src/usv_gazebo/scripts/"*.py "$SRC/usv_gazebo/scripts/"
cp "$BASE/src/usv_navigation/scripts/"*.py "$SRC/usv_navigation/scripts/"
cp "$BASE/scripts/validate_wamv_mission.sh" "$HOME/validate_wamv_mission.sh"

# 防呆：Windows 端编辑器可能把 .py/.sh 写成 CRLF，拷进 WSL 后 shebang 变成
# "#!/usr/bin/env python3\r"，ros2 run 会报 "/usr/bin/env: 'python3\r': No such
# file or directory"。统一去掉行尾 CR，避免这类启动失败。
find "$SRC" -type f \( -name '*.py' -o -name '*.sh' \) -exec sed -i 's/\r$//' {} +
sed -i 's/\r$//' "$HOME/validate_wamv_mission.sh" 2>/dev/null || true

chmod +x "$SRC/usv_gazebo/scripts/"*.py \
         "$SRC/usv_navigation/scripts/"*.py \
         "$SRC/usv_gazebo/launch/wamv_jazzy_spawn.launch.py" \
         "$SRC/usv_navigation/launch/navigation_jazzy.launch.py" \
         "$SRC/usv_bringup/launch/wamv_jazzy_sim.launch.py" \
         "$HOME/validate_wamv_mission.sh"

echo "==> [3/4] colcon build"
cd "$WS"
colcon build --symlink-install
source install/setup.bash

# 防呆第二层：--symlink-install 会在 install 里创建 sim.launch.py 符号链接，
# 即使源文件已改名，链接名仍是 sim.launch.py，旧命令照样能启动旧船。
# 编译后删除 install 里的旧链接，让 `ros2 launch usv_bringup sim.launch.py`
# 明确报 file not found；wamv_jazzy_sim.launch.py 不受影响。
if [ -e "$WS/install/usv_bringup/share/usv_bringup/launch/sim.launch.py" ]; then
  rm -f "$WS/install/usv_bringup/share/usv_bringup/launch/sim.launch.py"
  echo "    已从 install 移除旧 sim.launch.py 链接（防误启动旧船）"
fi

echo "==> [4/4] 静态验证"
echo "-- ros_gz 关键包 --"
for pkg in ros_gz_sim ros_gz_bridge ros_gz_interfaces; do
  ros2 pkg prefix "$pkg" >/dev/null 2>&1 && echo "    $pkg OK" || \
    echo "    [缺] $pkg -> sudo apt install ros-jazzy-ros-gz"
done
echo "-- Harmonic 力插件 --"
if [ -f /usr/lib/x86_64-linux-gnu/gz-sim-8/plugins/libgz-sim-apply-link-wrench-system.so ] || \
   find /opt/ros/jazzy /usr -name 'libgz-sim-apply-link-wrench-system.so' 2>/dev/null | grep -q .; then
  echo "    ApplyLinkWrench 插件 OK"
else
  echo "    [警告] 未找到 ApplyLinkWrench 插件，请 sudo apt install ros-jazzy-gz-sim"
fi
echo "-- VRX 官方 WAM-V mesh / 贴图完整性（8 个文件，缺一会导致模型显示异常）--"
MESH_DIR="$SRC/usv_description/meshes/wamv"
for m in \
  "WAM-V-Base/mesh/WAM-V-Base.dae" \
  "engine/mesh/engine.dae" \
  "propeller/mesh/propeller.dae" \
  "WAM-V-Base/mesh/WAM-V_Albedo.png" \
  "WAM-V-Base/mesh/WAM-V_Normal.png" \
  "WAM-V-Base/mesh/WAM-V_Roughness.png" \
  "WAM-V-Base/mesh/WAM-V_Metalness.png" \
  "WAM-V-Base/mesh/WamV.png"; do
  if [ -s "$MESH_DIR/$m" ]; then
    echo "    OK  $m ($(wc -c < "$MESH_DIR/$m") bytes)"
  else
    echo "    [缺] $m -> 重新运行同步脚本，确认 Windows 端 meshes/wamv 目录已拷入"
  fi
done
echo "-- xacro 展开（含 $(env HOME) 绝对路径，mesh 引用应指向上面的目录）--"
xacro "$SRC/usv_description/urdf/wam_v_jazzy.urdf.xacro" > "$HOME/wam_v_jazzy.urdf"
echo "    xacro OK ($(wc -c < "$HOME/wam_v_jazzy.urdf") bytes)"
grep -c "\.dae" "$HOME/wam_v_jazzy.urdf" | xargs echo "    展开后 mesh 引用数 (应为 3):"
echo "-- world 应含 ApplyLinkWrench，且无 Classic 插件 --"
grep -n "gz-sim-apply-link-wrench-system\|world name=\"ocean_wamv\"" \
  "$SRC/usv_gazebo/worlds/ocean_wamv_jazzy.sdf"
echo "-- bridge 配置三条链路 --"
grep -n "wrench/persistent\|model/wam_v/pose\|set_pose" \
  "$SRC/usv_gazebo/config/bridge_wamv_jazzy.yaml"
echo "-- costmap 应无 scan，静态障碍点云已接入 --"
grep -n "observation_sources\|static_obstacles:" \
  "$SRC/usv_navigation/config/nav2_params_wamv_jazzy.yaml" | head -8
echo "-- Nav2 插件名必须为 Jazzy 的 :: 格式（/ 格式会在启动时报 plugin does not exist）--"
if grep -n "plugin:.*\/" "$SRC/usv_navigation/config/nav2_params_wamv_jazzy.yaml"; then
  echo "    [错误] 仍有 / 格式插件名，planner_server 会 FATAL！请重新同步脚本。"
else
  echo "    OK 所有插件名为 :: 格式"
fi
echo "-- 新脚本已安装 --"
ros2 pkg executables usv_gazebo | grep wamv_jazzy_thrust_controller || true
ros2 pkg executables usv_navigation | grep -E "static_obstacles_jazzy|dynamic_obstacle_jazzy" || true
echo "-- launch 可解析 --"
ros2 launch usv_bringup wamv_jazzy_sim.launch.py --show-args 2>&1 | head -20 || true

echo
echo "✅ WAM-V Jazzy 同步与编译完成"
echo "下一步：终端A  ros2 launch usv_bringup wamv_jazzy_sim.launch.py"
echo "        终端B  ros2 run usv_navigation dynamic_obstacle_jazzy.py -- --center-x 8.0 --amplitude 3.0 --speed 0.5"
