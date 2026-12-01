"""One-command bring-up of the complete USV simulation stack.

Starts:
  1. Gazebo + ocean world + USV model
  2. EKF localization (IMU + wheel odometry + GPS)
  3. Nav2 navigation / waypoint following / costmaps

Usage:
  ros2 launch usv_bringup sim.launch.py

Then in another terminal, send a mission:
  ros2 run usv_navigation send_waypoints.py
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
        # 1) Simulation (Gazebo + spawn USV)
        _include('usv_gazebo', 'gazebo_spawn.launch.py'),

        # 2) Localization (EKF + NavSat)
        _include('usv_localization', 'localization.launch.py'),

        # 3) Navigation (Nav2 stack)
        _include('usv_navigation', 'navigation.launch.py'),
    ])
