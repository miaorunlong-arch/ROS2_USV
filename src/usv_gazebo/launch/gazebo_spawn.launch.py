"""Start Gazebo (Classic) with the ocean world and spawn the USV.

Usage:
  ros2 launch usv_gazebo gazebo_spawn.launch.py

Useful arguments:
  x:=0.0 y:=0.0 z:=0.28    initial spawn pose (thrusters touch the water,
                           hull bottom stays above it so thrusters carry the load)
  world:=/path/to/world     override the world file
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

    default_world = os.path.join(gazebo_share, 'worlds', 'ocean.world')
    xacro_file = os.path.join(desc_share, 'urdf', 'usv.urdf.xacro')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str
    )

    # hector GPS 插件从源码编译，未进 apt 源，需把它的 lib 目录加入插件搜索路径。
    # 若尚未编译该包，这里优雅跳过（Gazebo 仍能启动，只是 GPS 插件加载失败）。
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
        'z', default_value='0.28',
        description='Initial Z position; 0.28 puts thruster bottoms at water level.')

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

    # ---- joint state publisher ----
    # 云台(revolute)与推进器(continuous)是非固定关节，其 TF 需要 /joint_states。
    # Gazebo 的差速插件不发布完整关节状态，这里补一个零位发布器让 RViz 能显示完整模型。
    # 注意：仅用于 TF/可视化，不影响导航（导航只用 fixed 的 base_link/laser_link）。
    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # ---- spawn entity ----
    # 用带重试的节点代替一次性 spawn_entity.py：Gazebo world 未加载完时
    # 原版会调用失败并直接退出（表现为重启后偶发看不到模型）。新节点会
    # 等待服务和 robot_description、重试直到实体确认出现，且重复调用幂等。
    spawn_usv = Node(
        package='usv_gazebo',
        executable='spawn_usv_retry.py',
        name='spawn_usv',
        parameters=[{
            'entity_name': 'usv',
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'z': LaunchConfiguration('z'),
            'timeout': 90.0,
        }],
        output='screen',
    )

    # ---- kinematic driver ----
    # 用运动学模型代替不可靠的差速物理：/cmd_vel -> 位姿 -> set_model_state + /odom。
    # 模型在 URDF 中设为 static，由本节点完全接管位姿；EKF 订阅 /odom 无需改动。
    kinematic_driver = Node(
        package='usv_gazebo',
        executable='usv_kinematic_driver.py',
        name='usv_kinematic_driver',
        parameters=[{
            'model_name': 'usv',
            'initial_z': 0.28,
            'publish_rate': 50.0,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'use_sim_time': True,
        }],
        output='screen',
    )

    launch_actions = [
        arg_world, arg_x, arg_y, arg_z,
    ]
    if gz_plugin_path is not None:
        launch_actions.append(gz_plugin_path)
    launch_actions += [
        gazebo,
        robot_state_pub,
        joint_state_pub,
        spawn_usv,
        kinematic_driver,
    ]
    return LaunchDescription(launch_actions)
