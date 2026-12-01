"""Start Gazebo (Classic) with the ocean world and spawn the USV.

Usage:
  ros2 launch usv_gazebo gazebo_spawn.launch.py

Useful arguments:
  x:=0.0 y:=0.0 z:=0.2     initial spawn pose
  world:=/path/to/world     override the world file
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    desc_share = get_package_share_directory('usv_description')
    gazebo_share = get_package_share_directory('usv_gazebo')

    default_world = os.path.join(gazebo_share, 'worlds', 'ocean.world')
    xacro_file = os.path.join(desc_share, 'urdf', 'usv.urdf.xacro')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    # ---- launch arguments ----
    arg_world = DeclareLaunchArgument(
        'world', default_value=default_world,
        description='Absolute path to the Gazebo world file.')
    arg_x = DeclareLaunchArgument('x', default_value='0.0', description='Initial X position.')
    arg_y = DeclareLaunchArgument('y', default_value='0.0', description='Initial Y position.')
    arg_z = DeclareLaunchArgument('z', default_value='0.2', description='Initial Z position.')

    # ---- Gazebo ----
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'verbose': 'true',
        }.items(),
    )

    # ---- robot state publisher ----
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # ---- spawn entity ----
    spawn_usv = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_usv',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'usv',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
        ],
        output='screen',
    )

    return LaunchDescription([
        arg_world, arg_x, arg_y, arg_z,
        gazebo,
        robot_state_pub,
        spawn_usv,
    ])
