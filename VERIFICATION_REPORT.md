# ROS2 USV CI 编译验证报告

由 GitHub Actions 在 Ubuntu 22.04 + ROS2 Humble 容器中自动生成
时间: 2026-12-01 05:01:38 UTC
Commit: 0e02de06c8851e07c8cb647149fc3c5bab646f57

## colcon build 输出
```
Starting >>> usv_description
Starting >>> usv_localization
Starting >>> usv_navigation
Finished <<< usv_description [0.91s]
Starting >>> usv_gazebo
Finished <<< usv_localization [0.92s]
Finished <<< usv_navigation [0.93s]
Finished <<< usv_gazebo [0.68s]
Starting >>> usv_bringup
Finished <<< usv_bringup [0.68s]

Summary: 5 packages finished [2.43s]
```

## 静态验证输出
```
=== installed packages ===
usv_bringup
usv_description
usv_gazebo
usv_localization
usv_navigation
=== xacro expansion ===
xacro OK (12164 bytes)
=== launch file syntax ===
OK /__w/ROS2_USV/ROS2_USV/src/usv_bringup/launch/sim.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_localization/launch/localization.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_description/launch/check_model.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_navigation/launch/navigation.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_gazebo/launch/gazebo_spawn.launch.py
```
