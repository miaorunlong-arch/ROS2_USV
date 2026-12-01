# ROS2 USV CI 编译验证报告

由 GitHub Actions 在 Ubuntu 22.04 + ROS2 Humble 容器中自动生成
时间: 2026-12-01 14:09:33 UTC
Commit: 1f2356f2ee58feb8aa022cac573f501304516d9f

## colcon build 输出
```
Starting >>> usv_description
Starting >>> usv_localization
Starting >>> usv_navigation
Finished <<< usv_navigation [1.21s]
Finished <<< usv_localization [1.23s]
Finished <<< usv_description [1.25s]
Starting >>> usv_gazebo
Finished <<< usv_gazebo [1.00s]
Starting >>> usv_bringup
Finished <<< usv_bringup [1.01s]

Summary: 5 packages finished [3.44s]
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
[INFO] [launch]: All log files can be found below /github/home/.ros/log/2026-12-01-14-09-25-134107-16a004785103-9783
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [robot_state_publisher-1]: process started with pid [9785]
[INFO] [joint_state_publisher-2]: process started with pid [9787]
[robot_state_publisher-1] [WARN] [1796134165.313215667] [kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL does not support a root link with an inertia.  As a workaround, you can add an extra dummy link to your URDF.
[robot_state_publisher-1] [INFO] [1796134165.313373197] [robot_state_publisher]: got segment base_link
[robot_state_publisher-1] [INFO] [1796134165.313453900] [robot_state_publisher]: got segment camera_link
[robot_state_publisher-1] [INFO] [1796134165.313466078] [robot_state_publisher]: got segment deck_link
[robot_state_publisher-1] [INFO] [1796134165.313475382] [robot_state_publisher]: got segment gimbal_link
[robot_state_publisher-1] [INFO] [1796134165.313483405] [robot_state_publisher]: got segment gps_link
[robot_state_publisher-1] [INFO] [1796134165.313492799] [robot_state_publisher]: got segment imu_link
[robot_state_publisher-1] [INFO] [1796134165.313501011] [robot_state_publisher]: got segment laser_link
[robot_state_publisher-1] [INFO] [1796134165.313509324] [robot_state_publisher]: got segment left_thruster_link
[robot_state_publisher-1] [INFO] [1796134165.313518137] [robot_state_publisher]: got segment right_thruster_link
[joint_state_publisher-2] [INFO] [1796134165.601050974] [joint_state_publisher]: Waiting for robot_description to be published on the robot_description topic...
LAUNCH_SMOKE_OK
```
