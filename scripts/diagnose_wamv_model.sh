#!/usr/bin/env bash
# 诊断「启动了 WAM-V launch 却仍看到旧平板船」
# 用法：bash ~/diagnose_wamv_model.sh（仿真开着或关着都能跑，第 9 项需仿真运行时才有数据）
source /opt/ros/jazzy/setup.bash 2>/dev/null || true
source "$HOME/usv_ws/install/setup.bash" 2>/dev/null || true

echo "================ 1) 工作区 src 的 launch 文件 ================"
ls -la "$HOME/usv_ws/src/usv_bringup/launch/"

echo "================ 2) install 里的 launch 文件 ================"
ls -la "$HOME/usv_ws/install/usv_bringup/share/usv_bringup/launch/" 2>/dev/null || echo "(install 中没有 usv_bringup launch 目录)"

echo "================ 3) src spawn launch 引用的模型 / world ================"
grep -n "xacro_file\|world =\|wam_v_jazzy\|ocean_wamv_jazzy\|sim.launch" \
  "$HOME/usv_ws/src/usv_gazebo/launch/wamv_jazzy_spawn.launch.py" 2>/dev/null || echo "(文件不存在)"

echo "================ 4) install spawn launch 引用的模型 / world ================"
grep -n "xacro_file\|world =\|wam_v_jazzy\|ocean_wamv_jazzy\|sim.launch" \
  "$HOME/usv_ws/install/usv_gazebo/share/usv_gazebo/launch/wamv_jazzy_spawn.launch.py" 2>/dev/null || echo "(install 中没有此文件)"

echo "================ 5) 模型文件特征：pontoon 出现次数（WAM-V 应 >0，旧船为 0） ================"
echo -n "src    : "
grep -c "pontoon" "$HOME/usv_ws/src/usv_description/urdf/wam_v_jazzy.urdf.xacro" 2>/dev/null || echo "(文件不存在)"
echo -n "install: "
grep -c "pontoon" "$HOME/usv_ws/install/usv_description/share/usv_description/urdf/wam_v_jazzy.urdf.xacro" 2>/dev/null || echo "(install 中没有此文件)"

echo "================ 6) 实际生效的包路径（应指向 ~/usv_ws） ================"
ros2 pkg prefix usv_bringup 2>/dev/null || echo "(pkg prefix 失败)"
ros2 pkg prefix usv_description 2>/dev/null || echo "(pkg prefix 失败)"

echo "================ 7) 当前 Gazebo 进程加载的 world ================"
ps -ef | grep -iE "gz.*sim|ign gazebo" | grep -v grep || echo "(无 Gazebo 进程)"

echo "================ 8) Gazebo 当前模型列表 ================"
gz model -l 2>/dev/null || echo "(gz model -l 不可用，可能 Gazebo 未启动)"

echo "================ 9) /robot_description 里的模型 link（需仿真运行时） ================"
# ros2 topic echo 输出中双引号被转义为 \"，需同时匹配带/不带反斜杠两种形式
DESC=$(timeout 6 ros2 topic echo /robot_description --once 2>/dev/null || true)
echo "$DESC" | grep -oE '<link name=\\?"[^"\\]+' | head -20 \
  || echo "(话题无数据 —— 仿真未运行或 robot_state_publisher 没起)"
echo "-- 是否含 WAM-V 浮筒: $(echo "$DESC" | grep -c 'pontoon_port\|pontoon_starboard') (应为 2)"

echo "================ 9b) WAM-V 是否成功 spawn ================"
timeout 5 ros2 topic echo /world/ocean_wamv/model/wam_v/pose --once 2>/dev/null \
  | head -12 || echo "(pose 话题无数据 —— WAM-V 未 spawn 成功)"

echo "================ 10) 环境变量 ================"
echo "ROS_DISTRO=$ROS_DISTRO"
echo "AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH"
