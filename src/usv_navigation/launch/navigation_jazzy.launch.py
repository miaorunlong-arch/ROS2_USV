"""Nav2 stack tuned for the WAM-V on ROS2 Jazzy + Gazebo Harmonic.

Uses nav2_params_wamv_jazzy.yaml (no /scan; static obstacles arrive as a
PointCloud2 from static_obstacles_jazzy.py). Behaviour trees are the WAM-V
ones already on this branch (RemovePassedGoals radius 1.5, global_frame=odom).

Usage:
  ros2 launch usv_navigation navigation_jazzy.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_navigation')
    params_file = os.path.join(pkg_share, 'config', 'nav2_params_wamv_jazzy.yaml')

    nodes = [
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', parameters=[params_file], output='screen'),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', parameters=[params_file], output='screen'),
        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', parameters=[params_file], output='screen'),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', parameters=[params_file], output='screen'),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', parameters=[params_file], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', parameters=[params_file],
             output='screen'),
        Node(package='usv_navigation', executable='static_obstacles_jazzy.py',
             name='static_obstacles_jazzy', output='screen'),
    ]
    return LaunchDescription(nodes)
