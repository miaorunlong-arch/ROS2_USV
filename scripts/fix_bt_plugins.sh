#!/usr/bin/env bash
# 自动清理 nav2_params.yaml 中系统未安装的 BT 插件名。
# 背景：不同 Nav2 版本的 plugin_lib_names 不同，写了不存在的库会导致
#       bt_navigator configure 抛异常，进而 lifecycle_manager 中止 bringup。
# 用法：bash scripts/fix_bt_plugins.sh   （在 WSL 中执行）

set -e
YAML="$HOME/usv_ws/src/usv_navigation/config/nav2_params.yaml"
LIBDIR=/opt/ros/humble/lib

echo "=== 1. 系统已安装的 BT 插件库 ==="
if ! ls "$LIBDIR" 2>/dev/null | grep -q '_bt_node'; then
  echo "!! 未找到任何 *_bt_node.so —— 请先安装："
  echo "   sudo apt install -y ros-humble-nav2-behavior-tree ros-humble-nav2-bt-navigator"
  echo "   安装完成后重新执行本脚本。"
  exit 1
fi
ls "$LIBDIR" | grep '_bt_node' | sort

echo
echo "=== 2. 清理 yaml 中不存在的插件名 ==="
python3 - <<'PY'
import os, re
p = os.path.expanduser('~/usv_ws/src/usv_navigation/config/nav2_params.yaml')
libdir = '/opt/ros/humble/lib'
lines = open(p, encoding='utf-8').readlines()
out, removed, kept, in_list = [], [], 0, False

for line in lines:
    if 'plugin_lib_names:' in line:
        in_list = True
        out.append(line)
        continue
    if in_list:
        m = re.match(r'^(\s*)-\s+(\S+)\s*$', line.rstrip('\n'))
        if m:
            name = m.group(2)
            so = os.path.join(libdir, 'lib' + name + '.so')
            if os.path.exists(so):
                out.append(line)
                kept += 1
            else:
                removed.append(name)
            continue
        if line.strip() == '' or line.lstrip().startswith('#'):
            out.append(line)
            continue
        in_list = False
    out.append(line)

if kept == 0:
    print('!! 清理后没有保留任何插件，终止写入。请检查 BT 插件包是否装全。')
    raise SystemExit(1)

open(p, 'w', encoding='utf-8').writelines(out)
print('已删除（系统中不存在）:', removed)
print('保留插件数:', kept)
PY

echo
echo "=== 3. 重新编译 usv_navigation ==="
cd "$HOME/usv_ws"
colcon build --symlink-install --packages-select usv_navigation
source install/setup.bash
echo
echo "完成。请关掉旧的导航 launch，重新运行："
echo "  ros2 launch usv_navigation navigation.launch.py"
