"""One-command bring-up of the WAM-V simulation WITH animated VRX waves.

Starts the same stack as wamv_jazzy_sim.launch.py but with the wave world:
  1. Gazebo Harmonic + animated Gerstner waves + WAM-V + bridge + thrust
  2. EKF localization on /odom
  3. Nav2 with static + dynamic point-cloud obstacles

Boat dynamics are unchanged (gravity=0, no buoyancy); only the water moves.
Requires VRX sourced first: source ~/vrx_ws/install/setup.bash

Usage:
  ros2 launch usv_bringup wamv_jazzy_waves_sim.launch.py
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
        _include('usv_gazebo', 'wamv_jazzy_spawn_waves.launch.py'),
        _include('usv_localization', 'localization_jazzy.launch.py'),
        _include('usv_navigation', 'navigation_jazzy.launch.py'),
    ])
