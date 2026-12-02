# ROS2 USV CI 编译验证报告

由 GitHub Actions 在 Ubuntu 22.04 + ROS2 Humble 容器中自动生成
时间: 2026-12-02 15:37:39 UTC
Commit: 7d0e558a699248fc19d17ca8c9fe39a24371ff49

## colcon build 输出
```
Starting >>> hector_gazebo_plugins
Starting >>> usv_description
Starting >>> usv_localization
Starting >>> usv_navigation
Finished <<< usv_localization [1.31s]
Finished <<< usv_description [1.41s]
Finished <<< usv_navigation [1.47s]
Starting >>> usv_gazebo
Finished <<< usv_gazebo [1.22s]
Starting >>> usv_bringup
Finished <<< usv_bringup [0.96s]
Finished <<< hector_gazebo_plugins [30.4s]
Starting >>> hector_gazebo_worlds
Finished <<< hector_gazebo_worlds [1.16s]
Starting >>> hector_gazebo
Finished <<< hector_gazebo [0.74s]

Summary: 8 packages finished [32.4s]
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
[INFO] [launch]: All log files can be found below /github/home/.ros/log/2026-12-02-15-37-31-918396-c4c520b7d027-10916
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [robot_state_publisher-1]: process started with pid [10918]
[INFO] [joint_state_publisher-2]: process started with pid [10920]
[robot_state_publisher-1] [WARN] [1796225852.048857820] [kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL does not support a root link with an inertia.  As a workaround, you can add an extra dummy link to your URDF.
[robot_state_publisher-1] [INFO] [1796225852.048931259] [robot_state_publisher]: got segment base_link
[robot_state_publisher-1] [INFO] [1796225852.048984928] [robot_state_publisher]: got segment camera_link
[robot_state_publisher-1] [INFO] [1796225852.048994032] [robot_state_publisher]: got segment deck_link
[robot_state_publisher-1] [INFO] [1796225852.049000661] [robot_state_publisher]: got segment gimbal_link
[robot_state_publisher-1] [INFO] [1796225852.049007071] [robot_state_publisher]: got segment gps_link
[robot_state_publisher-1] [INFO] [1796225852.049011467] [robot_state_publisher]: got segment imu_link
[robot_state_publisher-1] [INFO] [1796225852.049015623] [robot_state_publisher]: got segment laser_link
[robot_state_publisher-1] [INFO] [1796225852.049019900] [robot_state_publisher]: got segment left_thruster_link
[robot_state_publisher-1] [INFO] [1796225852.049024356] [robot_state_publisher]: got segment right_thruster_link
[joint_state_publisher-2] [INFO] [1796225852.270359945] [joint_state_publisher]: Waiting for robot_description to be published on the robot_description topic...
LAUNCH_SMOKE_OK
```
