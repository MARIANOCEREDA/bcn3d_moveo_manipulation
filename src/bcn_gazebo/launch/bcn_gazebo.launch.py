"""Spawns the BCN3D Moveo on a table in a Gazebo Sim world.

ros2 launch bcn_gazebo bcn_gazebo.launch.py [world:=<path to .sdf>] [rviz:=false]
"""
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('bcn_gazebo')
    description_share = FindPackageShare('bcn_description')
    ros_gz_sim_share = FindPackageShare('ros_gz_sim')

    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=PathJoinSubstitution([pkg_share, 'world', 'table.sdf']),
        description='Gazebo Sim world (.sdf) to load',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Start RViz alongside Gazebo',
    )

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg_share, 'urdf', 'bcn_gz_sim.urdf.xacro'])]),
        value_type=str,
    )
    bridge_config = PathJoinSubstitution([pkg_share, 'config', 'gz_ros_bridge.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'bcn_gazebo.rviz'])

    gz_resource_path_env = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        PathJoinSubstitution([description_share, '..']),
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([ros_gz_sim_share, 'launch', 'gz_sim.launch.py'])),
        launch_arguments={
            'gz_args': [world, ' -r'],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'bcn3d_moveo'],
    )

    gz_ros_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )

    pointcloud_frame_relay_node = Node(
        package='bcn_gazebo',
        executable='pcl_frame_relay',
        output='screen',
        parameters=[{'frame_id': 'camera_left_camera_frame', 'use_sim_time': True}],
        remappings=[('points_in', '/camera/points_raw'), ('points_out', '/camera/points')],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    ld = LaunchDescription()

    ld.add_action(world_arg)
    ld.add_action(rviz_arg)

    ld.add_action(gz_resource_path_env)
    ld.add_action(gazebo_launch)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(spawn_robot_node)
    ld.add_action(gz_ros_bridge_node)
    ld.add_action(pointcloud_frame_relay_node)
    ld.add_action(rviz_node)

    return ld
