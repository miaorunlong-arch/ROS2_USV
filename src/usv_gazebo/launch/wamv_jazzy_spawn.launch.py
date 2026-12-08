"""Gazebo Harmonic (ROS2 Jazzy) bring-up for the WAM-V catamaran.

Pipeline:
  1. ros_gz_sim gz_sim.launch.py  -> Gazebo Harmonic with ocean_wamv_jazzy.sdf
  2. ros_gz_sim create            -> spawn WAM-V from /robot_description
  3. ros_gz_bridge                -> EntityWrench thrust, true pose, set_pose
  4. wamv_jazzy_thrust_controller -> /cmd_vel -> real physics -> /odom

Usage:
  ros2 launch usv_gazebo wamv_jazzy_spawn.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('usv_description')
    gazebo_share = get_package_share_directory('usv_gazebo')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world = os.path.join(gazebo_share, 'worlds', 'ocean_wamv_jazzy.sdf')
    xacro_file = os.path.join(desc_share, 'urdf', 'wam_v_jazzy.urdf.xacro')
    bridge_cfg = os.path.join(gazebo_share, 'config', 'bridge_wamv_jazzy.yaml')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + world}.items(),
    )

    # 节点名加 wamv_ 前缀，避免与残留的 main 版同名节点冲突被 ROS 关闭。
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='wamv_robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='wamv_joint_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # 关键：用 string 参数直接传展开后的 URDF，而不是订阅 /robot_description 话题。
    # create.cpp 中 string 优先级高于 topic；旧 sim.launch.py 若残留，其
    # robot_state_publisher 会在 /robot_description 上锁存旧平板船 URDF，
    # spawn 从话题读就会拿到旧船 —— 这正是 Gazebo 里出现旧船的根因。
    # 传 string 后 spawn 完全不依赖话题，彻底避免污染。
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_wamv',
        parameters=[{
            'world': 'ocean_wamv',
            'string': robot_description,
            'name': 'wam_v',
            'x': 0.0,
            'y': 0.0,
            'z': 0.30,
            'allow_renaming': False,
        }],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='wamv_gz_bridge',
        arguments=['--ros-args', '-p', 'config_file:=' + bridge_cfg],
        output='screen',
    )

    thrust_controller = Node(
        package='usv_gazebo',
        executable='wamv_jazzy_thrust_controller.py',
        name='wamv_thrust_controller',
        parameters=[{
            'model_name': 'wam_v',
            'wrench_topic': '/world/ocean_wamv/wrench/persistent',
            'pose_topic': '/world/ocean_wamv/model/wam_v/pose',
            'control_rate': 30.0,
            'kp_linear': 300.0,
            'kp_angular': 100.0,
            'max_force': 200.0,
            'max_torque': 150.0,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        gazebo,
        robot_state_pub,
        joint_state_pub,
        spawn,
        bridge,
        thrust_controller,
    ])
