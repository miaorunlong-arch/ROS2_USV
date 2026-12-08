#!/usr/bin/env bash
# 为 WAM-V Jazzy 仿真接入 VRX 动态波浪（第一阶段：仅视觉，不开浮力）
# 用法：先跑过 bash ~/sync_wamv_jazzy.sh（基础环境），再在 WSL 执行本脚本。
#
# 本脚本做三件事：
#   1) 如果 VRX 还没编译，clone + 编译 osrf/vrx (jazzy 分支)，提供
#      libWaveVisual.so / libPublisherPlugin.so 等 Gazebo 系统插件；
#   2) 从 jsdelivr 下载 VRX coast_waves 的 13MB 水面网格 + 着色器 + DDS 贴图
#      到 WSL 工作区的 meshes/coast_waves（二进制不入库）；
#   3) 同步波浪版 world / launch 文件并重新编译 usv_ws。
set -eo pipefail

WS="$HOME/usv_ws"
SRC="$WS/src"
BASE="/mnt/d/WorkBuddy工作空间/ROS2"
VRX_WS="$HOME/vrx_ws"
VRX_REF="7609d1bd90ce7edb29d040a082f949e8b089c864"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
fi
echo ">>> ROS_DISTRO=$ROS_DISTRO（需要 jazzy）"

echo "==> [1/4] 编译 VRX（提供波浪插件），已编译则跳过"
if [ -f "$VRX_WS/install/setup.bash" ] && \
   find "$VRX_WS/install" -name 'libWaveVisual.so' 2>/dev/null | grep -q .; then
  echo "    VRX 已编译，跳过"
else
  mkdir -p "$VRX_WS/src"
  if [ ! -d "$VRX_WS/src/vrx/.git" ]; then
    echo "    克隆 osrf/vrx（jazzy 分支，浅克隆）..."
    git clone --depth 1 --branch jazzy https://github.com/osrf/vrx.git "$VRX_WS/src/vrx"
  else
    echo "    vrx 源码已存在"
  fi
  echo "    安装 rosdep 依赖（可能需要 sudo 密码）..."
  cd "$VRX_WS"
  rosdep update || true
  rosdep install --from-paths src --ignore-src -r -y || \
    echo "    [警告] rosdep 有依赖未装好，编译可能失败，请看日志"
  echo "    colcon build --merge-install（约 20-40 分钟）..."
  colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF
  echo "    VRX 编译完成"
fi
source "$VRX_WS/install/setup.bash"

echo "==> [2/4] 下载 VRX coast_waves 波浪资源（jsdelivr，带大小校验）"
WAVE_DIR="$SRC/usv_description/meshes/coast_waves"
mkdir -p "$WAVE_DIR/meshes" "$WAVE_DIR/materials/programs" "$WAVE_DIR/materials/textures"
CDN="https://cdn.jsdelivr.net/gh/osrf/vrx@${VRX_REF}/vrx_gz/models/coast_waves"
# 先尝试从 Windows 端已下载的副本拷贝（若有），避免重复下载
if [ -d "$BASE/src/usv_description/meshes/coast_waves" ]; then
  echo "    从 Windows 端拷贝已下载资源..."
  cp -r "$BASE/src/usv_description/meshes/coast_waves/." "$WAVE_DIR/"
fi
# model.config 是手写的文本（含中文注释），不同来源字节数不同，只判非空
if [ ! -s "$WAVE_DIR/model.config" ]; then
  cat > "$WAVE_DIR/model.config" <<'EOF'
<?xml version='1.0'?>
<model>
  <name>Coast Waves</name>
  <version>1.0</version>
  <sdf version='1.7'>model.sdf</sdf>
  <description>Vendored from osrf/vrx for WAM-V Jazzy waves (visual only).</description>
</model>
EOF
fi
# 格式: "相对路径:期望字节数"
WAVE_MANIFEST="
model.sdf:1118
meshes/waterlow.dae:13323357
materials/programs/GerstnerWaves_vs_330.glsl:4097
materials/programs/GerstnerWaves_fs_330.glsl:2159
materials/textures/wave_normals.dds:262271
materials/textures/skybox_lowres.dds:786560
"
echo "$WAVE_MANIFEST" | while read -r line; do
  [ -z "$line" ] && continue
  rel="${line%%:*}"; expect="${line##*:}"
  dst="$WAVE_DIR/$rel"
  if [ -f "$dst" ] && [ "$(wc -c < "$dst")" -eq "$expect" ]; then
    echo "    已存在跳过: $rel"
    continue
  fi
  echo "    下载: $rel"
  curl -fsSL --retry 4 --retry-all-errors --max-time 300 "$CDN/$rel" -o "$dst" || \
    echo "    [警告] 下载失败: $rel（可手动重跑，或检查网络）"
done

echo "==> [3/4] 同步波浪版 world / launch 并编译 usv_ws"
cp "$BASE/src/usv_gazebo/worlds/ocean_wamv_jazzy_waves.sdf" "$SRC/usv_gazebo/worlds/"
cp "$BASE/src/usv_gazebo/launch/wamv_jazzy_spawn_waves.launch.py" "$SRC/usv_gazebo/launch/"
cp "$BASE/src/usv_bringup/launch/wamv_jazzy_waves_sim.launch.py" "$SRC/usv_bringup/launch/"
chmod +x "$SRC/usv_gazebo/launch/wamv_jazzy_spawn_waves.launch.py" \
         "$SRC/usv_bringup/launch/wamv_jazzy_waves_sim.launch.py"
cd "$WS"
colcon build --symlink-install
source install/setup.bash

echo "==> [4/4] 静态验证"
echo "-- VRX 波浪插件 --"
for so in libWaveVisual.so libPublisherPlugin.so; do
  if find "$VRX_WS/install" /opt/ros/jazzy -name "$so" 2>/dev/null | grep -q .; then
    echo "    $so OK"
  else
    echo "    [缺] $so -> VRX 未装好，波浪无法显示"
  fi
done
echo "-- 波浪资源完整性（8 个文件）--"
for m in \
  "model.sdf" "model.config" \
  "meshes/waterlow.dae" \
  "materials/programs/GerstnerWaves_vs_330.glsl" \
  "materials/programs/GerstnerWaves_fs_330.glsl" \
  "materials/textures/wave_normals.dds" \
  "materials/textures/skybox_lowres.dds"; do
  if [ -s "$WAVE_DIR/$m" ]; then
    echo "    OK  $m ($(wc -c < "$WAVE_DIR/$m") bytes)"
  else
    echo "    [缺] $m"
  fi
done
echo "-- 波浪 world 关键项 --"
grep -n "coast_waves\|libPublisherPlugin\|gravity" \
  "$SRC/usv_gazebo/worlds/ocean_wamv_jazzy_waves.sdf" | head -10
echo "-- launch 可解析 --"
ros2 launch usv_bringup wamv_jazzy_waves_sim.launch.py --show-args 2>&1 | head -10 || true

echo
echo "✅ 波浪接入完成（第一阶段：仅水面视觉，船不随浪摇）"
echo "启动：先 source ~/vrx_ws/install/setup.bash，再"
echo "  终端A  ros2 launch usv_bringup wamv_jazzy_waves_sim.launch.py"
echo "  终端B  rviz2 -d ~/usv_ws/src/usv_description/rviz/usv_view_wamv_jazzy.rviz"
