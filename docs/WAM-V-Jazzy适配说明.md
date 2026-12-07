# WAM-V 在 ROS2 Jazzy / Gazebo Harmonic 上的适配

## 为什么需要单独适配

`libgazebo_ros_force.so` 等 Gazebo Classic 插件在 ROS2 Jazzy 上**没有发布**
（ROS 索引中 Jazzy 只保留 `gazebo_msgs`，其余 `gazebo_ros_pkgs` 被 bloom-ignored）。
Jazzy 官方配套的是 Gazebo Harmonic，插件体系完全不同。

因此本适配不再使用 Classic 插件：

| 功能 | Classic 分支 | Jazzy 分支 |
|---|---|---|
| 推力 | `libgazebo_ros_force.so` | `gz::sim::systems::ApplyLinkWrench` + `ros_gz_bridge` |
| 位姿回读 | `libgazebo_ros_state.so` | 桥接 `/world/ocean_wamv/model/wam_v/pose` |
| 静态障碍 | 激光 `/scan` | `/static_obstacles` 点云 |
| 移动障碍 | `/gazebo/set_entity_state` | `ros_gz_interfaces/srv/SetEntityPose` |
| 定位 | EKF + navsat + 全局 EKF | 仅本地 EKF（odom 帧） |

物理推进仍是真实的：`/cmd_vel` 经 P 控制转成 `EntityWrench`，由 Harmonic 的
`ApplyLinkWrench` 系统按世界坐标系施加力/力矩，位姿由物理引擎积分得到。

## 安装依赖

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-robot-localization ros-jazzy-nav2-bringup
```

## 同步、编译、启动

```bash
cp "/mnt/d/WorkBuddy工作空间/ROS2/scripts/sync_wamv_jazzy.sh" ~/sync_wamv_jazzy.sh
bash ~/sync_wamv_jazzy.sh
```

静态验证应看到：`ros_gz_sim/bridge/interfaces OK`、`ApplyLinkWrench 插件 OK`、
`xacro OK`、costmap 无 `scan`。

终端 A 一键启动：

```bash
source /opt/ros/jazzy/setup.bash
source ~/usv_ws/install/setup.bash
ros2 launch usv_bringup wamv_jazzy_sim.launch.py
```

终端 B 启动动态障碍（可选）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/usv_ws/install/setup.bash
ros2 run usv_navigation dynamic_obstacle_jazzy.py -- --center-x 8.0 --amplitude 3.0 --speed 0.5
```

闭环航线 / RViz 点选目标沿用分支里的 WAM-V 脚本：

```bash
ros2 run usv_navigation send_path_wamv.py
# 或
ros2 run usv_navigation rviz_goal_bridge_wamv.py
```

## 关键参数

推力控制在 `wamv_jazzy_spawn.launch.py`：

- `kp_linear=300`：加速太慢则加大
- `kp_angular=100`：转向太慢则加大
- `max_force=200`、`max_torque=150`：上限，防止数值发散

`ApplyLinkWrench` 接受**世界坐标系**的力，控制器已按实测 yaw 把本体前向推力旋转到世界系；
力矩绕 z 轴在世界系与本体系等价。

## 排错

| 现象 | 检查 |
|---|---|
| Gazebo 里没有船 | `ros2 topic echo /robot_description --once` 是否有数据；`ros2 pkg prefix ros_gz_sim` |
| `/odom` 无数据 | `ros2 topic echo /world/ocean_wamv/model/wam_v/pose --once`；桥接节点日志 |
| 船不动 | `ros2 topic echo /world/ocean_wamv/wrench/persistent --once` 是否有非零 force；确认 world 名是 `ocean_wamv` |
| 静态障碍不进 costmap | `ros2 topic hz /static_obstacles`；参数文件 `observation_sources` 是否含 `static_obstacles` |
| 可见红球不动 | `ros2 service list | grep set_pose`；桥接配置里的 service 项是否加载 |

## 回退

本适配全部使用独立文件名（`*_jazzy.*`），没有覆盖 Classic 分支文件。需要回到
Gazebo Classic 方案时，直接切分支或改回 `wamv_sim.launch.py` 即可。
