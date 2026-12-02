#!/usr/bin/env bash
# 一次性修复 Nav2 bt_navigator 的 "Node not recognized: XXX" 错误。
#
# 原理：bt_navigator 加载默认行为树 XML 时，XML 里每个节点都需要对应的
#       pluginlib 库被加载。原 yaml 的 plugin_lib_names 列表不全（漏了
#       RemovePassedGoals 等），旧脚本按"系统存在"裁剪仍会漏。
#       本脚本改为穷举：扫描系统里所有已安装的 nav2 BT 插件库，全部写入。
#
# 用法（在 WSL 终端）：
#   cp "/mnt/d/WorkBuddy工作空间/ROS2/scripts/fix_bt_plugins_v2.sh" ~/usv_ws/
#   bash ~/usv_ws/fix_bt_plugins_v2.sh

set -e
LIBDIR=/opt/ros/humble/lib
YAML="$HOME/usv_ws/src/usv_navigation/config/nav2_params.yaml"

echo "=== 1. 扫描系统已安装的 nav2 BT 插件库 ==="
mapfile -t libs < <(ls "$LIBDIR" 2>/dev/null \
  | grep -E '^libnav2_.*_(bt_node|condition|timer_condition)\.so$' \
  | sed -E 's/^lib//; s/\.so$//' \
  | sort)

if [ "${#libs[@]}" -eq 0 ]; then
  echo "!! 未找到任何 nav2 BT 插件库，请先安装："
  echo "   sudo apt install -y ros-humble-nav2-behavior-tree ros-humble-nav2-bt-navigator"
  exit 1
fi
printf '  %s\n' "${libs[@]}"
echo "共 ${#libs[@]} 个"

echo
echo "=== 2. 检查关键节点插件是否齐全 ==="
missing=0
for key in \
  nav2_remove_passed_goals_action_bt_node \
  nav2_goal_updated_condition_bt_node \
  nav2_compute_path_through_poses_action_bt_node; do
  if [ -f "$LIBDIR/lib${key}.so" ]; then
    echo "  OK   $key"
  else
    echo "  MISS $key  <-- 缺失"
    missing=1
  fi
done
if [ "$missing" -ne 0 ]; then
  echo
  echo "!! 上面的 MISS 项说明 nav2-behavior-tree 没装全，执行："
  echo "   sudo apt install --reinstall -y ros-humble-nav2-behavior-tree ros-humble-nav2-bt-navigator"
  echo "   装完后重新运行本脚本。"
  exit 1
fi

echo
echo "=== 3. 用系统实际存在的库重写 yaml 的 plugin_lib_names ==="
python3 - "$YAML" "${libs[@]}" <<'PY'
import sys
p = sys.argv[1]
libs = sys.argv[2:]
lines = open(p, encoding='utf-8').readlines()
out, i, replaced = [], 0, False
while i < len(lines):
    line = lines[i]
    if 'plugin_lib_names:' in line:
        indent = line[:len(line) - len(line.lstrip())]
        out.append(line)
        i += 1
        # 跳过旧的列表项
        while i < len(lines) and lines[i].lstrip().startswith('- '):
            i += 1
        for lib in libs:
            out.append(f"{indent}  - {lib}\n")
        replaced = True
        continue
    out.append(line)
    i += 1
if not replaced:
    print("!! 未找到 plugin_lib_names:，终止写入")
    raise SystemExit(1)
open(p, 'w', encoding='utf-8').writelines(out)
print(f"已写入 {len(libs)} 个插件库到 {p}")
PY

echo
echo "=== 4. 重新编译 usv_navigation ==="
cd "$HOME/usv_ws"
colcon build --symlink-install --packages-select usv_navigation
source install/setup.bash
echo
echo "完成。关掉旧的导航 launch，重新运行："
echo "  ros2 launch usv_navigation navigation.launch.py"
echo "然后检查：ros2 lifecycle get /bt_navigator  应为 active [3]"
