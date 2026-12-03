"""Start Gazebo (Classic) with the ocean world and spawn the WAM-V catamaran.

Feature branch: feature/wamv-thruster.

This is the WAM-V counterpart of gazebo_spawn.launch.py. The differences:
  * xacro model      : wam_v.urdf.xacro (two pontoons + force plugin)
  * world            : ocean_wamv.world
  * propulsion node  : wamv_thrust_controller.py (REAL physics, /cmd_vel ->
                       Wrench -> libgazebo_ros_force -> integrated pose)
  * NO kinematic driver (no set_entity_state teleport)

Usage:
  ros2 launch usv_gazebo wamv_spawn.launch.py

Useful arguments:
  x:=0.0 y:=0.0 z:=0.30   initial spawn pose (pontoons sit just above water)
  world:=/path/to/world   override the world file
"""
import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    desc_share = get_package_share_directory('usv_description')
    gazebo_share = get_package_share_directory('usv_gazebo')

    default_world = os.path.join(gazebo_share, 'worlds', 'ocean_wamv.world')
    xacro_file = os.path.join(desc_share, 'urdf', 'wam_v.urdf.xacro')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    # hector GPS plugin is built from source; add its lib dir to the plugin path.
    try:
        hector_lib = os.path.join(
            get_package_prefix('hector_gazebo_plugins'), 'lib'
        )
        gz_plugin_path = AppendEnvironmentVariable(
            'GAZEBO_PLUGIN_PATH', hector_lib
        )
    except PackageNotFoundError:
        gz_plugin_path = None

    # ---- launch arguments ----
    arg_world = DeclareLaunchArgument(
        'world', default_value=default_world,
        description='Absolute path to the Gazebo world file.')
    arg_x = DeclareLaunchArgument('x', default_value='0.0', description='Initial X position.')
    arg_y = DeclareLaunchArgument('y', default_value='0.0', description='Initial Y position.')
    arg_z = DeclareLaunchArgument(
        'z', default_value='0.30',
        description='Initial Z position; pontoon bottom ~= 0.06 above water plane.')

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

    # joint_state_publisher gives TF for the non-fixed gimbal joint.
    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # ---- spawn entity (with retry) ----
    spawn_usv = Node(
        package='usv_gazebo',
        executable='spawn_usv_retry.py',
        name='spawn_wamv',
        parameters=[{
            'entity_name': 'wam_v',
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'z': LaunchConfiguration('z'),
            'timeout': 90.0,
        }],
        output='screen',
    )

    # ---- thrust controller (replaces kinematic driver) ----
    # P controller on measured velocity -> Wrench -> libgazebo_ros_force.
    # Also reads back the true Gazebo pose and publishes /odom for the EKF.
    thrust_controller = Node(
        package='usv_gazebo',
        executable='wamv_thrust_controller.py',
        name='wamv_thrust_controller',
        parameters=[{
            'model_name': 'wam_v',
            'control_rate': 30.0,
            'kp_linear': 300.0,
            'kp_angular': 100.0,
            'max_force': 200.0,
            'max_torque': 150.0,
            'wrench_topic': '/thrust_wrench',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'use_sim_time': True,
        }],
        output='screen',
    )

    launch_actions = [arg_world, arg_x, arg_y, arg_z]
    if gz_plugin_path is not None:
        launch_actions.append(gz_plugin_path)
    launch_actions += [
        gazebo,
        robot_state_pub,
        joint_state_pub,
        spawn_usv,
        thrust_controller,
    ]
    return LaunchDescription(launch_actions)
