"""Gazebo Harmonic (ROS2 Jazzy) bring-up for the WAM-V catamaran WITH VRX waves.

Identical to wamv_jazzy_spawn.launch.py except the world file is the animated
Gerstner-wave variant (ocean_wamv_jazzy_waves.sdf). gravity stays 0 and no
buoyancy is attached, so boat dynamics / thrust / Nav2 are unchanged -- only
the water surface animates.

Requires VRX built and sourced so libWaveVisual.so + libPublisherPlugin.so are
on GZ_SIM_SYSTEM_PLUGIN_PATH:
  source ~/vrx_ws/install/setup.bash

Usage:
  ros2 launch usv_gazebo wamv_jazzy_spawn_waves.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('usv_description')
    gazebo_share = get_package_share_directory('usv_gazebo')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world = os.path.join(gazebo_share, 'worlds', 'ocean_wamv_jazzy_waves.sdf')
    xacro_file = os.path.join(desc_share, 'urdf', 'wam_v_jazzy.urdf.xacro')
    bridge_cfg = os.path.join(gazebo_share, 'config', 'bridge_wamv_jazzy.yaml')

    # Gazebo resolves <uri>coast_waves</uri> via GZ_SIM_RESOURCE_PATH. The
    # vendored model lives in <ws>/src/usv_description/meshes, which is one
    # directory above the coast_waves folder. Append (don't overwrite) any
    # paths already provided by sourced VRX / gz.
    meshes_root = os.path.join(desc_share, 'meshes')
    gz_resource = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if gz_resource:
        gz_resource = meshes_root + os.pathsep + gz_resource
    else:
        gz_resource = meshes_root

    set_gz_resource = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH', value=gz_resource
    )

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + world}.items(),
    )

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

    # Pass the URDF as a string so spawn never reads a polluted /robot_description.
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
        set_gz_resource,
        gazebo,
        robot_state_pub,
        joint_state_pub,
        spawn,
        bridge,
        thrust_controller,
    ])
