"""One-command bring-up of the WAM-V USV simulation stack.

Feature branch: feature/wamv-thruster.

Starts:
  1. Gazebo + ocean_wamv world + WAM-V catamaran + thrust controller
  2. EKF localization (IMU + real-physics odometry + GPS)
  3. Nav2 navigation / waypoint following / costmaps

Usage:
  ros2 launch usv_bringup wamv_sim.launch.py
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
        # 1) Simulation (Gazebo + spawn WAM-V + thrust controller)
        _include('usv_gazebo', 'wamv_spawn.launch.py'),

        # 2) Localization (EKF + NavSat) - unchanged from main branch
        _include('usv_localization', 'localization.launch.py'),

        # 3) Navigation (Nav2 stack) - WAM-V tuned config (larger hull/lookahead)
        _include('usv_navigation', 'navigation_wamv.launch.py'),
    ])
