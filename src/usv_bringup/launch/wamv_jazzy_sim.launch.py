"""One-command bring-up of the WAM-V simulation on ROS2 Jazzy + Gazebo Harmonic.

Starts:
  1. Gazebo Harmonic + WAM-V + ros_gz_bridge + real thrust controller
  2. EKF localization on /odom (no GPS/IMU plugins in this branch)
  3. Nav2 with static + dynamic point-cloud obstacles

Usage:
  ros2 launch usv_bringup wamv_jazzy_sim.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _include(package, launch_file):
    share_dir = get_package_share_directory(package)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share_dir, 'launch', launch_file))
    )


def generate_launch_description():
    return LaunchDescription([
        _include('usv_gazebo', 'wamv_jazzy_spawn.launch.py'),
        _include('usv_localization', 'localization_jazzy.launch.py'),
        _include('usv_navigation', 'navigation_jazzy.launch.py'),
    ])
