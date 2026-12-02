# ROS2 USV CI 编译验证报告

由 GitHub Actions 在 Ubuntu 22.04 + ROS2 Humble 容器中自动生成
时间: 2026-12-02 15:46:46 UTC
Commit: dd433664915d353d0bdd8f4d1b25ad4945cddb53

## colcon build 输出
```
Starting >>> hector_gazebo_plugins
Starting >>> usv_description
Starting >>> usv_localization
Starting >>> usv_navigation
Finished <<< usv_description [0.73s]
Starting >>> usv_gazebo
Finished <<< usv_localization [0.75s]
Finished <<< usv_navigation [0.75s]
Finished <<< usv_gazebo [0.53s]
Starting >>> usv_bringup
Finished <<< usv_bringup [0.51s]
Finished <<< hector_gazebo_plugins [24.3s]
Starting >>> hector_gazebo_worlds
Finished <<< hector_gazebo_worlds [0.81s]
Starting >>> hector_gazebo
Finished <<< hector_gazebo [0.50s]

Summary: 8 packages finished [25.7s]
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
[INFO] [launch]: All log files can be found below /github/home/.ros/log/2026-12-02-15-46-38-315501-c794b2aa30d7-10921
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [robot_state_publisher-1]: process started with pid [10923]
[INFO] [joint_state_publisher-2]: process started with pid [10925]
[robot_state_publisher-1] [WARN] [1796226398.427420726] [kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL does not support a root link with an inertia.  As a workaround, you can add an extra dummy link to your URDF.
[robot_state_publisher-1] [INFO] [1796226398.427531689] [robot_state_publisher]: got segment base_link
[robot_state_publisher-1] [INFO] [1796226398.427582782] [robot_state_publisher]: got segment camera_link
[robot_state_publisher-1] [INFO] [1796226398.427589830] [robot_state_publisher]: got segment deck_link
[robot_state_publisher-1] [INFO] [1796226398.427593713] [robot_state_publisher]: got segment gimbal_link
[robot_state_publisher-1] [INFO] [1796226398.427597729] [robot_state_publisher]: got segment gps_link
[robot_state_publisher-1] [INFO] [1796226398.427601341] [robot_state_publisher]: got segment imu_link
[robot_state_publisher-1] [INFO] [1796226398.427604930] [robot_state_publisher]: got segment laser_link
[robot_state_publisher-1] [INFO] [1796226398.427608585] [robot_state_publisher]: got segment left_thruster_link
[robot_state_publisher-1] [INFO] [1796226398.427612218] [robot_state_publisher]: got segment right_thruster_link
[joint_state_publisher-2] [INFO] [1796226398.602735061] [joint_state_publisher]: Waiting for robot_description to be published on the robot_description topic...
LAUNCH_SMOKE_OK
```
