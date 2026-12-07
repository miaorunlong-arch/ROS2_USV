"""Localization for the Jazzy branch: EKF on /odom only.

The Jazzy/Gazebo Harmonic model does not publish the Classic GPS/IMU plugins,
so navsat_transform and the global EKF are omitted here. Nav2 runs entirely
in the odom frame; /odometry/local is still published for tooling.
If you later bridge Gazebo IMU/GPS into ROS, use localization.launch.py instead.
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
        remappings=[('/odometry/filtered', '/odometry/local')],
        output='screen',
    )
    return LaunchDescription([ekf_local])
