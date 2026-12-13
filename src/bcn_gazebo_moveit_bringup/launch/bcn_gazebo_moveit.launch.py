"""Bring up the BCN3D Moveo in Gazebo Sim and plan/execute on it with MoveIt.

ros2 launch bcn_gazebo_moveit_bringup bcn_gazebo_moveit.launch.py [world:=<path to .sdf>] [rviz:=true] [x:=-0.3] [y:=0.0] [z:=0.75]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg_share = FindPackageShare('bcn_gazebo_moveit_bringup')
    gazebo_share = FindPackageShare('bcn_gazebo')
    description_share = FindPackageShare('bcn_description')
    moveit_config_share = FindPackageShare('bcn_moveit_config')
    behavior_share = FindPackageShare('bcn_behavior')
    ros_gz_sim_share = FindPackageShare('ros_gz_sim')

    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=PathJoinSubstitution([gazebo_share, 'world', 'table.sdf']),
        description='Gazebo Sim world (.sdf) to load',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Start RViz with the MoveIt MotionPlanning panel',
    )
    x_arg = DeclareLaunchArgument('x', default_value='-0.3', description='Robot base x position in the Gazebo world [m]')
    y_arg = DeclareLaunchArgument('y', default_value='0.0', description='Robot base y position in the Gazebo world [m]')
    z_arg = DeclareLaunchArgument('z', default_value='0.75', description='Robot base z position in the Gazebo world [m] (table top)')

    moveit_config = (
        MoveItConfigsBuilder('bcn3d_moveo', package_name='bcn_moveit_config')
        .robot_description(
            file_path=os.path.join(
                get_package_share_directory('bcn_gazebo_moveit_bringup'), 'urdf', 'bcn_gz_moveit.urdf.xacro'
            )
        )
        .to_moveit_configs()
    )
    controllers_config = PathJoinSubstitution([moveit_config_share, 'config', 'ros2_controllers.yaml'])
    bridge_config = PathJoinSubstitution([pkg_share, 'config', 'gz_ros_bridge.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'config', 'bcn_gazebo_moveit.rviz'])
    workspace_detector_config = PathJoinSubstitution([pkg_share, 'config', 'workspace_detector.yaml'])
    object_detector_config = PathJoinSubstitution([pkg_share, 'config', 'object_detector.yaml'])
    compute_grasp_poses_config = PathJoinSubstitution([pkg_share, 'config', 'compute_grasp_poses.yaml'])
    tree_executor_config = PathJoinSubstitution([behavior_share, 'config', 'tree_executor.yaml'])

    gz_resource_path_env = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        PathJoinSubstitution([description_share, '..']),
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([ros_gz_sim_share, 'launch', 'gz_sim.launch.py'])),
        launch_arguments={
            'gz_args': [world, ' -r --physics-engine gz-physics-bullet-featherstone-plugin'],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[moveit_config.robot_description, {'use_sim_time': True}],
    )

    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'bcn3d_moveo', '-x', x, '-y', y, '-z', z],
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

    workspace_detector_component = ComposableNode(
        package='bcn_perception',
        plugin='bcn_perception::WorkspaceDetectorNode',
        name='workspace_detector',
        namespace='',
        parameters=[workspace_detector_config, {'use_sim_time': True}],
        extra_arguments=[{'use_intra_process_comms': True}],
    )
    object_detector_component = ComposableNode(
        package='bcn_perception',
        plugin='bcn_perception::ObjectDetectorNode',
        name='object_detector',
        namespace='',
        parameters=[object_detector_config, {'use_sim_time': True}],
        extra_arguments=[{'use_intra_process_comms': True}],
    )
    object_detector_action_server_component = ComposableNode(
        package='bcn_perception',
        plugin='bcn_perception::DetectObjectActionServer',
        name='detect_object_action_server',
        namespace='',
        parameters=[object_detector_config, {'use_sim_time': True}],
        extra_arguments=[{'use_intra_process_comms': True}],
    )
    perception_container = ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container_mt',
        name='perception_container',
        namespace='',
        output='screen',
        parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[workspace_detector_component, object_detector_component, object_detector_action_server_component],
    )
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_perception',
        output='screen',
        parameters=[
            {
                'node_names': ['workspace_detector', 'object_detector'],
                'autostart': True,
                'bond_timeout': 0.0,
                'use_sim_time': True,
            }
        ],
    )

    controller_spawner_node = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            'arm_controller',
            'gripper_controller',
            '--controller-manager',
            '/controller_manager',
            '--param-file',
            controllers_config,
        ],
    )
    spawn_controllers_after_robot_handler = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot_node, on_exit=[controller_spawner_node]),
    )

    static_virtual_joint_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='log',
        arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': True}],
    )

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {'use_sim_time': True, 'publish_robot_description_semantic': True},
        ],
    )

    manipulation_parameters = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        {'use_sim_time': True},
    ]
    move_to_named_state_component = ComposableNode(
        package='bcn_manipulation',
        plugin='bcn_manipulation::MoveToNamedState',
        name='move_to_named_state',
        namespace='',
        parameters=manipulation_parameters,
    )
    move_to_pose_component = ComposableNode(
        package='bcn_manipulation',
        plugin='bcn_manipulation::MoveToPose',
        name='move_to_pose',
        namespace='',
        parameters=manipulation_parameters,
    )
    compute_grasp_poses_component = ComposableNode(
        package='bcn_manipulation',
        plugin='bcn_manipulation::ComputeGraspPoses',
        name='compute_grasp_poses',
        namespace='',
        parameters=[compute_grasp_poses_config, {'use_sim_time': True}],
    )
    manipulation_container = ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container_mt',
        name='manipulation_container',
        namespace='',
        output='screen',
        parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[move_to_named_state_component, move_to_pose_component, compute_grasp_poses_component],
    )

    tree_executor_node = Node(
        package='bcn_behavior',
        executable='tree_executor_node',
        name='tree_executor',
        output='screen',
        parameters=[tree_executor_config, {'use_sim_time': True}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
        condition=IfCondition(rviz),
    )

    ld = LaunchDescription()

    ld.add_action(world_arg)
    ld.add_action(rviz_arg)
    ld.add_action(x_arg)
    ld.add_action(y_arg)
    ld.add_action(z_arg)

    ld.add_action(gz_resource_path_env)
    ld.add_action(gazebo_launch)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(spawn_robot_node)
    ld.add_action(gz_ros_bridge_node)
    ld.add_action(pointcloud_frame_relay_node)
    ld.add_action(perception_container)
    ld.add_action(lifecycle_manager_node)
    ld.add_action(spawn_controllers_after_robot_handler)
    ld.add_action(static_virtual_joint_tf_node)
    ld.add_action(move_group_node)
    ld.add_action(manipulation_container)
    ld.add_action(tree_executor_node)
    ld.add_action(rviz_node)

    return ld
