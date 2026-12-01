# ROS2 无人艇（USV）仿真环境

基于 **WSL2 + Ubuntu 22.04 + ROS2 Humble + Gazebo Classic 11** 的无人艇仿真工程，覆盖光电设备、惯性导航、GPS 定位三类传感器，以及自主导航、航路规划、动态避障三项能力。

> 完整分步教程见 [`docs/环境搭建教程.md`](docs/环境搭建教程.md)，本文为工程总览与速查。

## 1. 系统架构

```
                         ┌─────────────────────────────────────────────┐
                         │              USV 仿真栈 (ROS2 Humble)         │
  感知层  ────────────────┼─────────────────────────────────────────────┤
   · 光电摄像头(/camera/image_raw)   · IMU(/imu/data)                    │
   · GPS(/gps/fix)                   · 2D 激光雷达(/scan)                │
  ─────────────────────────┼─────────────────────────────────────────────┤
  定位层  ─────────────────┤  ekf_local (/odometry/local)                │
                         │       + navsat_transform (/odometry/gps)    │
                         │       + ekf_global (/odometry/filtered)     │
  ─────────────────────────┼─────────────────────────────────────────────┤
  导航层  ─────────────────┤  Nav2: planner + controller + BT navigator  │
                         │  航路点: FollowWaypoints action              │
                         │  避障: costmap(scan + dynamic_obstacles)     │
  ─────────────────────────┼─────────────────────────────────────────────┤
  仿真层  ─────────────────┤  Gazebo Classic 11 + ocean.world            │
                         └─────────────────────────────────────────────┘
```

**坐标系**：`map → odom → base_link → {camera_link, imu_link, gps_link, laser_link}`

## 2. 包的职责

| 包名 | 职责 |
|------|------|
| `usv_description` | URDF/xacro 无人艇模型（船体+双推进器+光电云台+IMU+GPS+激光雷达） |
| `usv_gazebo` | 水面 world、Gazebo 插件、模型 spawn launch |
| `usv_localization` | robot_localization 双 EKF + NavSat 变换 |
| `usv_navigation` | Nav2 参数、航路点发送脚本、动态障碍物发布脚本 |
| `usv_bringup` | 一键启动全部节点的顶层 launch |

## 3. 快速开始（WSL2 中）

```bash
# 0) 前置：WSL2 Ubuntu 22.04 + ROS2 Humble + Gazebo Classic（见教程 1~3 节）

# 1) 安装依赖
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-robot-localization \
                 ros-humble-nav2-bringup ros-humble-xacro \
                 python3-colcon-common-extensions -y

# 2) 编译（在本工程根目录下，即含 src 的目录）
cd ~/usv_ws          # 假设已把本工程 src 复制至此
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

# 3) 一键启动仿真
ros2 launch usv_bringup sim.launch.py

# 4) 另开终端发送航路点任务
source ~/usv_ws/install/setup.bash
ros2 run usv_navigation send_waypoints.py

# 5) 再开终端发布动态障碍物（验证动态避障）
source ~/usv_ws/install/setup.bash
ros2 run usv_navigation dynamic_obstacle.py
```

## 4. 分步验证命令速查

```bash
# 单独检查模型
ros2 launch usv_description check_model.launch.py

# 单独启动 Gazebo
ros2 launch usv_gazebo gazebo_spawn.launch.py

# 检查传感器话题
ros2 topic hz /camera/image_raw
ros2 topic echo /imu/data
ros2 topic echo /gps/fix
ros2 topic hz /scan

# 检查定位融合结果与 TF
ros2 topic echo /odometry/filtered
ros2 run tf2_tools view_frames

# 单独启动导航
ros2 launch usv_navigation navigation.launch.py
```

## 5. 已知限制与进阶方向

- **水面模型简化**：当前把水面建成平面 + 差速驱动模型，优先保证导航链路可跑通；未启用浮力与波浪水动力学。
- **进阶水动力学**：需要真实浮力/波浪时，可接入 `uuv_simulator` 或 WAM-V 模型，替换推进器插件。
- **光电设备**：当前输出 RGB 图像，未接目标检测算法；可接入 YOLO + `cv_bridge` 实现视觉目标识别。
- **避碰规则**：当前为几何避障，未实现 COLREGs（国际海上避碰规则）语义层。
- **GPS 原点**：仿真中 datum 为 `[0,0,0]`；真实部署需改为当地经纬度与磁偏角。
