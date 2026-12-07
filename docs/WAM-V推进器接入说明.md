# WAM-V 推进器插件分支（feature/wamv-thruster）

本分支把 main 上的「平板船体 + 运动学驱动（`set_entity_state` 瞬移）」替换为
**WAM-V 双体船 + 真实物理推进器插件**。位姿不再由脚本直接写入，而是由
Gazebo 物理引擎根据推力积分得到——这是与 main 分支的本质区别。

## 为什么不用 uuv_simulator 原生的 ThrusterROSPlugin

调研结论（2026-12）：

- `uuv_simulator` 主要支持 ROS1（Kinetic/Melodic/Noetic）；ROS2 移植
  （`uuv_simulator_ros2`）功能不完整，且默认搭配 **Gazebo Fortress/Ignition**，
  而本项目环境是 **ROS2 Humble + Gazebo Classic 11**，插件 API 不兼容。
- 完整接入需要编译 `uuv_gazebo_ros_plugins`、`uuv_control` 等多个 C++ 包，
  并引入 Fossen 水动力学、thruster allocation matrix 等大量调参依赖，
  对当前「先把导航跑通」的目标风险过高。
- 本分支采用 Gazebo Classic 原生自带的 `libgazebo_ros_force.so`（ROS2 Humble
  `gazebo-ros-pkgs` 内置，零额外编译），实现等效的「推力 → 物理位姿」链路，
  传感器话题与 Nav2 配置完全不变，可直接复用已调通的导航栈。

> 如果后续确实需要 uuv_simulator 的水动力学精度，可在本分支基础上把
> `libgazebo_ros_force.so` 换成 `ThrusterROSPlugin`，并把推力接口改为
> `std_msgs/FloatStamped`，导航层无需改动。

## 架构对比

| 项目 | main 分支 | 本分支（WAM-V） |
|------|-----------|-----------------|
| 船体 | 平板 box | WAM-V 双浮筒 catamaran |
| 推进 | 运动学积分 + `set_entity_state` 瞬移 | `/cmd_vel` → P 控制 → Wrench → 力插件 → 物理积分 |
| `/odom` 来源 | 积分指令（开环） | Gazebo 真实位姿回读（闭环） |
| 传感器 | 相机/IMU/GPS/激光 | 完全一致（话题不变） |
| Nav2 / EKF | — | 完全一致，无需改动 |

推进链路：

```
/cmd_vel ──P控制──> /thrust_wrench ──> libgazebo_ros_force.so
                                            │ (force_frame=link, 本体坐标系)
                                            ▼
                              Gazebo 物理积分 → 真实位姿
                                            │
                              /gazebo/get_entity_state 回读
                                            ▼
                                         /odom ──> EKF ──> Nav2
```

`force_frame=link` 是关键：力施加在 base_link 本体坐标系，
`force.x` = 前进推力，`torque.z` = 偏航力矩，与 `/cmd_vel` 的
`linear.x` / `angular.z` 一一对应。若误设为 `world`，船转向后推力方向不会跟着转。

P 控制中的 `-kp * v_actual` 项提供类水阻尼：world 设 `gravity=0` 无浮力/阻力，
当 `/cmd_vel` 归零时推力反向，船会减速停下，不会无限滑行。

## 新增文件

| 文件 | 作用 |
|------|------|
| `src/usv_description/urdf/wam_v.urdf.xacro` | WAM-V 双体船模型 + 力插件 + 传感器 |
| `src/usv_gazebo/worlds/ocean_wamv.world` | 重力 0 的海洋世界（含静态/动态障碍） |
| `src/usv_gazebo/scripts/wamv_thrust_controller.py` | 推力 P 控制器 + 真实位姿 odom 发布 |
| `src/usv_gazebo/launch/wamv_spawn.launch.py` | 启动 Gazebo + spawn WAM-V + 推力控制器 |
| `src/usv_bringup/launch/wamv_sim.launch.py` | 一键启动仿真 + 定位 + 导航 |
| `scripts/sync_wamv.sh` | 同步到 WSL + 编译 + 静态验证 |
| `docs/WAM-V推进器接入说明.md` | 本文档 |

修改：`src/usv_gazebo/CMakeLists.txt`（安装新脚本）。

> 所有 WAM-V 文件都用**独立文件名**，不会覆盖 main 分支的运动学文件，
> 两个分支可在同一工作空间共存。

## 操作步骤（WSL2）

### 1. 同步并编译

```bash
cp "/mnt/d/WorkBuddy工作空间/ROS2/scripts/sync_wamv.sh" ~/sync_wamv.sh
bash ~/sync_wamv.sh
```

确认输出含 `libgazebo_ros_force.so OK` 和 `xacro OK`。若提示缺插件：

```bash
sudo apt install ros-$ROS_DISTRO-gazebo-ros-pkgs
```

### 2. 启动仿真（终端 A）

```bash
source ~/usv_ws/install/setup.bash
ros2 launch usv_bringup wamv_sim.launch.py
```

### 3. 验证推进器链路（终端 B）

```bash
source ~/usv_ws/install/setup.bash
# 施加一个前向速度指令，应看到 /thrust_wrench 出现非零 force.x
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.4}, angular: {z: 0.0}}" -r 10 &
ros2 topic echo /thrust_wrench
```

另一个终端观察船是否真的在 Gazebo 中前进：

```bash
ros2 topic echo /odom --field pose.pose.position
```

应看到 x 持续增大。停掉 `cmd_vel` 后船应在若干秒内减速停下。

### 4. 一键验证「导航 + 航路规划 + 动态避障」（终端 B）

```bash
source ~/usv_ws/install/setup.bash
bash ~/validate_wamv_mission.sh
```

该脚本会：检查 5 个导航节点生命周期 → 确认推力链 → 启动动态障碍
（红球横扫航线）→ 发送 17 点闭环航线 → 采集 `/cmd_vel` 判定是否真在动。
末尾输出 `✅ PASS` 即表示 controller 持续发出非零前进速度。

### 5. 手动跑闭环航线（可选，终端 C）

```bash
source ~/usv_ws/install/setup.bash
ros2 run usv_navigation send_path_wamv.py
```

注意用 **`send_path_wamv.py`**（不是 main 的 `send_path.py`）：它显式指定
WAM-V 专用行为树 `usv_through_poses_wamv.xml`（`RemovePassedGoals radius=1.5`，
适配长船体）。`poses remaining` 应单调递减。

### 6. RViz 点选目标

```bash
# 终端 D：WAM-V 桥接节点
source ~/usv_ws/install/setup.bash
ros2 run usv_navigation rviz_goal_bridge_wamv.py
# 终端 E：RViz
source ~/usv_ws/install/setup.bash
rviz2 -d ~/usv_ws/src/usv_description/rviz/usv_view.rviz
```

用工具栏 `2D Goal Pose` 点选目标（不是 `Nav2 Goal`）。桥接用
`rviz_goal_bridge_wamv.py`，附 WAM-V 专用单目标行为树。

## WAM-V 导航/避障适配参数

`nav2_params_wamv.yaml` 相对 main 的 `nav2_params.yaml` 只改了船体相关量，
控制逻辑（RPP、闭环两段、恢复动作）完全沿用已调通的版本：

| 参数 | main | WAM-V | 原因 |
|------|------|-------|------|
| `robot_radius` | 0.65 | **1.15** | WAM-V 半宽 = 浮筒 y(0.85)+r(0.24) = 1.09m |
| `inflation_radius` | 1.2 | **1.6** | 大船需要更大安全膨胀区 |
| `lookahead_dist` | 1.2 | **2.2** | 船长 3.6m，1.2m 预瞄过短会剧烈打舵 |
| `min/max_lookahead_dist` | 0.8/2.5 | **1.5/3.5** | 下限须 > 到达容差 1.0m，避免 rotate-to-heading 死锁 |
| 激光 `obstacle_min_range` | 2.0 | **1.3** | 激光在桅杆中部，到浮筒约 0.61m；1.3m 滤自身回波又不漏检障碍 |
| `RemovePassedGoals radius` | 1.1 | **1.5** | 须 > 到达容差 1.0，且适配长船 |

动态避障用 `dynamic_obstacle.py` 发布 `/dynamic_obstacles` 点云（odom 帧），
`clearing: true` 让障碍扫过后旧位置被清除，不留永久墙。可见红球由同一节点
通过 `set_entity_state` 同步移动，与 costmap 避障一致。

若船在转弯处绕圈/停顿，优先调 `lookahead_dist`（±0.4）和 `kp_angular`
（见上一节）；若贴障碍太近，调大 `inflation_radius`。

## 调参

推力控制器参数在 `wamv_spawn.launch.py` 的 `thrust_controller` 节点中：

| 参数 | 默认 | 含义 | 调整方向 |
|------|------|------|----------|
| `kp_linear` | 300 | 前进推力比例 (N/(m/s)) | 加速慢则增大；震荡则减小 |
| `kp_angular` | 100 | 偏航力矩比例 (N·m/(rad/s)) | 转向慢则增大 |
| `max_force` | 200 | 最大推力 (N) | 上限，一般不动 |
| `max_torque` | 150 | 最大偏航力矩 (N·m) | 上限，一般不动 |
| `control_rate` | 30 | 控制频率 (Hz) | 与 Gazebo 步长匹配，一般不动 |

船体总质量约 230 kg（180 主体 + 2×20 浮筒 + 传感器）。若响应过慢，
优先增大 `kp_linear`/`kp_angular`，而不是改质量。

## 常见问题

**Q：船完全不动？**
1. 确认终端 A 打印 `WAM-V thrust controller ready`。
2. `ros2 topic echo /thrust_wrench` 在发 `cmd_vel` 时应有非零值。
3. 若 Wrench 有值但船不动，检查 `grep force_frame wam_v.urdf.xacro` 是否为 `link`。

**Q：`get_entity_state call failed` 刷屏？**
world 缺少 `libgazebo_ros_state.so` 插件。`ocean_wamv.world` 已包含，
确认 WSL 中同步的是本分支的世界文件。

**Q：船转向后不再直线前进？**
`force_frame` 被设成了 `world`。必须是 `link`，推力才会随船体朝向旋转。

**Q：船停不下来？**
增大 `kp_linear`（阻尼项随之增大）。注意 world 为 `gravity=0`，无自然水阻。

**Q：想回退到 main 的运动学方案？**
直接 `git checkout main`（或 GitHub 切回 main 分支启动），
main 的 `usv_kinematic_driver.py` 与 `gazebo_spawn.launch.py` 未受影响。
