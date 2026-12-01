"""Launch EKF-based localization stack.

Pipeline:
  /odom + /imu/data        -> ekf_local_node   -> /odometry/local (odom frame)
  /gps/fix + /odometry/local -> navsat_transform -> /odometry/gps
  /odometry/local + /odometry/gps -> ekf_global -> /odometry/filtered (map frame)

Usage:
  ros2 launch usv_localization localization.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_localization')
    params_file = os.path.join(pkg_share, 'config', 'ekf.yaml')

    ekf_local = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_node',
        parameters=[params_file],
        output='screen',
        # 局部 EKF 默认输出 /odometry/filtered，重命名为 /odometry/local
        # 供 navsat_transform 与全局 EKF 使用，避免话题冲突
        remappings=[('/odometry/filtered', '/odometry/local')],
    )

    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        parameters=[params_file],
        output='screen',
        remappings=[('/odometry/filtered', '/odometry/local')],
    )

    ekf_global = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global_node',
        parameters=[params_file],
        output='screen',
    )

    return LaunchDescription([
        ekf_local,
        navsat_transform,
        ekf_global,
    ])
