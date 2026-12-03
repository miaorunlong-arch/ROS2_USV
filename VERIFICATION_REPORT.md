# ROS2 USV CI 编译验证报告

由 GitHub Actions 在 Ubuntu 22.04 + ROS2 Humble 容器中自动生成
时间: 2026-12-03 14:35:54 UTC
Commit: 6e551656a7c19b10e3eec7eae00e5bd548f3f1f7

## colcon build 输出
```
Starting >>> hector_gazebo_plugins
Starting >>> usv_description
Starting >>> usv_localization
Starting >>> usv_navigation
Finished <<< usv_description [0.59s]
Starting >>> usv_gazebo
Finished <<< usv_localization [0.60s]
Finished <<< usv_navigation [0.62s]
Finished <<< usv_gazebo [0.45s]
Starting >>> usv_bringup
Finished <<< usv_bringup [0.46s]
Finished <<< hector_gazebo_plugins [22.1s]
Starting >>> hector_gazebo_worlds
Finished <<< hector_gazebo_worlds [0.65s]
Starting >>> hector_gazebo
Finished <<< hector_gazebo [0.42s]

Summary: 8 packages finished [23.2s]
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
xacro OK (16992 bytes)
=== launch file syntax ===
OK /__w/ROS2_USV/ROS2_USV/src/usv_bringup/launch/sim.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_localization/launch/localization.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_description/launch/check_model.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_navigation/launch/navigation.launch.py
OK /__w/ROS2_USV/ROS2_USV/src/usv_gazebo/launch/gazebo_spawn.launch.py
[INFO] [launch]: All log files can be found below /github/home/.ros/log/2026-12-03-14-35-46-141025-f6dd58a89dda-10923
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [robot_state_publisher-1]: process started with pid [10925]
[INFO] [joint_state_publisher-2]: process started with pid [10927]
[robot_state_publisher-1] [WARN] [1796308546.247109812] [kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL does not support a root link with an inertia.  As a workaround, you can add an extra dummy link to your URDF.
[robot_state_publisher-1] [INFO] [1796308546.247197412] [robot_state_publisher]: got segment base_link
[robot_state_publisher-1] [INFO] [1796308546.247243390] [robot_state_publisher]: got segment camera_link
[robot_state_publisher-1] [INFO] [1796308546.247247837] [robot_state_publisher]: got segment deck_link
[robot_state_publisher-1] [INFO] [1796308546.247251673] [robot_state_publisher]: got segment gimbal_link
[robot_state_publisher-1] [INFO] [1796308546.247254477] [robot_state_publisher]: got segment gps_link
[robot_state_publisher-1] [INFO] [1796308546.247256820] [robot_state_publisher]: got segment imu_link
[robot_state_publisher-1] [INFO] [1796308546.247259074] [robot_state_publisher]: got segment laser_link
[robot_state_publisher-1] [INFO] [1796308546.247261367] [robot_state_publisher]: got segment left_thruster_link
[robot_state_publisher-1] [INFO] [1796308546.247263761] [robot_state_publisher]: got segment right_thruster_link
[joint_state_publisher-2] [INFO] [1796308546.404434077] [joint_state_publisher]: Waiting for robot_description to be published on the robot_description topic...
LAUNCH_SMOKE_OK
```
