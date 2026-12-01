"""Launch robot_state_publisher + joint_state_publisher to inspect the USV model.

Usage:
  ros2 launch usv_description check_model.launch.py
Then in another terminal:
  ros2 run rviz2 rviz2   # add RobotModel display, Fixed Frame = base_link
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'usv.urdf.xacro')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
    ])
