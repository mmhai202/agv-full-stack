"""Launch the end-to-end AGV simulation, SLAM, planning, and control stack."""

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch.events import matches_action
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    agv_description_share = get_package_share_directory('agv_description')
    agv_slam_share = get_package_share_directory('agv_slam')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_world_path = os.path.join(agv_slam_share, 'worlds', 'slam_world.world')
    default_model_path = os.path.join(agv_description_share, 'urdf', 'robot.urdf.xacro')
    default_rviz_config_path = os.path.join(agv_slam_share, 'rviz', 'slam.rviz')
    default_mapping_params_path = os.path.join(
        agv_slam_share,
        'config',
        'slam_toolbox_mapping.yaml',
    )
    default_localization_params_path = os.path.join(
        agv_slam_share,
        'config',
        'slam_toolbox_localization.yaml',
    )
    default_serialized_map_path = os.path.join(
        agv_slam_share,
        'maps',
        'slam_posegraph',
    )
    default_saved_map_yaml_path = os.path.join(
        agv_slam_share,
        'maps',
        'slam_map.yaml',
    )
    gazebo_launch_path = os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')

    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='mapping',
        description='SLAM mode: mapping or localization.',
    )
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world_path,
        description='Absolute path to the Gazebo world file.',
    )
    model_arg = DeclareLaunchArgument(
        'model',
        default_value=default_model_path,
        description='Absolute path to the AGV Xacro file.',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz configured for mapping output.',
    )
    use_mpc_arg = DeclareLaunchArgument(
        'use_mpc',
        default_value='true',
        description='Run the MPC path follower on /local_path.',
    )
    use_planning_arg = DeclareLaunchArgument(
        'use_planning',
        default_value='true',
        description='Run the A* planner and publish /planned_path.',
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config_path,
        description='Absolute path to the RViz config file.',
    )
    mapping_params_arg = DeclareLaunchArgument(
        'mapping_params_file',
        default_value=default_mapping_params_path,
        description='Parameter file for slam_toolbox mapping mode.',
    )
    localization_params_arg = DeclareLaunchArgument(
        'localization_params_file',
        default_value=default_localization_params_path,
        description='Parameter file for slam_toolbox localization mode.',
    )
    serialized_map_arg = DeclareLaunchArgument(
        'serialized_map_path',
        default_value=default_serialized_map_path,
        description='Serialized pose-graph path used by localization mode.',
    )
    saved_map_yaml_arg = DeclareLaunchArgument(
        'saved_map_yaml',
        default_value=default_saved_map_yaml_path,
        description='Occupancy map YAML shown in RViz during localization mode.',
    )
    x_pose_arg = DeclareLaunchArgument(
        'x_pose',
        default_value='4.0',
        description='Initial robot x position in Gazebo world frame.',
    )
    y_pose_arg = DeclareLaunchArgument(
        'y_pose',
        default_value='4.0',
        description='Initial robot y position in Gazebo world frame.',
    )
    yaw_arg = DeclareLaunchArgument(
        'yaw',
        default_value='0.0',
        description='Initial robot yaw in Gazebo world frame.',
    )

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name='xacro'),
                ' ',
                LaunchConfiguration('model'),
                ' ',
                'use_gazebo:=true',
            ]
        ),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch_path),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'use_sim_time': True, 'robot_description': robot_description},
        ],
        output='screen',
    )

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity',
            'agv_bot',
            '-topic',
            'robot_description',
            '-x',
            LaunchConfiguration('x_pose'),
            '-y',
            LaunchConfiguration('y_pose'),
            '-Y',
            LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    # Global planning consumes the saved static map in localization mode and the
    # live SLAM map in mapping mode.
    planning_map_topic = PythonExpression(
        [
            "'/saved_map' if '",
            LaunchConfiguration('mode'),
            "' == 'localization' else '/map'",
        ]
    )

    mpc_path_follower_node = Node(
        package='agv_control',
        executable='mpc_path_follower',
        name='mpc_path_follower',
        parameters=[
            {
                'use_sim_time': True,
                'path_topic': '/local_path',
                'cmd_vel_topic': '/cmd_vel',
                'odom_topic': '/odom',
                'predicted_path_topic': '/mpc_predicted_path',
                'robot_frame': 'base_footprint',
                'control_rate': 20.0,
                'horizon_steps': 10,
                'horizon_dt': 0.1,
                'reference_speed': 1.0,
                'path_sampling_resolution': 0.08,
                'max_linear_speed': 1.0,
                'minimum_reference_speed': 0.08,
            }
        ],
        condition=IfCondition(LaunchConfiguration('use_mpc')),
        output='screen',
    )

    local_path_planner_node = Node(
        package='agv_planning',
        executable='local_path_planner',
        name='local_path_planner',
        parameters=[
            {
                'use_sim_time': True,
                'global_path_topic': '/planned_path',
                'local_path_topic': '/local_path',
                'local_replan_topic': '/local_replan_path',
                'map_topic': planning_map_topic,
                'scan_topic': '/scan',
                'robot_frame': 'base_footprint',
                'planning_rate': 12.0,
                'path_sampling_resolution': 0.08,
                'occupied_threshold': 65,
                'allow_unknown': False,
                'robot_radius': 0.30,
                'safety_margin': 0.05,
                'dynamic_obstacle_inflation': 0.35,
                'dynamic_obstacle_range': 4.0,
                'blocking_lookahead_distance': 2.50,
                'blocking_sample_step': 0.10,
                'local_submap_margin': 1.00,
                'rejoin_search_distance': 4.00,
                'rejoin_min_offset': 0.70,
                'rejoin_step': 0.20,
                'rejoin_clearance_distance': 0.40,
                'active_plan_refresh_distance': 0.60,
                'clear_start_radius': 0.20,
                'block_confirm_frames': 2,
                'clear_confirm_frames': 2,
                'active_replan_block_confirm_frames': 2,
            }
        ],
        condition=IfCondition(LaunchConfiguration('use_planning')),
        output='screen',
    )

    astar_planner_node = Node(
        package='agv_planning',
        executable='astar_planner',
        name='astar_planner',
        parameters=[
            {
                'use_sim_time': True,
                'map_topic': planning_map_topic,
                'goal_topic': '/goal_pose',
                'path_topic': '/planned_path',
                'robot_frame': 'base_footprint',
                'robot_radius': 0.30,
                'safety_margin': 0.05,
            }
        ],
        condition=IfCondition(LaunchConfiguration('use_planning')),
        output='screen',
    )

    slam_toolbox_mapping_node = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            LaunchConfiguration('mapping_params_file'),
            {'use_sim_time': True},
        ],
        condition=LaunchConfigurationEquals('mode', 'mapping'),
        output='screen',
    )

    slam_toolbox_localization_node = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            LaunchConfiguration('localization_params_file'),
            {
                'use_sim_time': True,
                'map_file_name': LaunchConfiguration('serialized_map_path'),
                'map_start_pose': ParameterValue(
                    [
                        '[', LaunchConfiguration('x_pose'), ', ',
                        LaunchConfiguration('y_pose'), ', ', LaunchConfiguration('yaw'), ']',
                    ],
                    value_type=List[float],
                ),
            },
        ],
        condition=LaunchConfigurationEquals('mode', 'localization'),
        output='screen',
    )

    saved_map_server_node = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='saved_map_server',
        namespace='',
        parameters=[
            {
                'use_sim_time': True,
                'yaml_filename': LaunchConfiguration('saved_map_yaml'),
                'frame_id': 'map',
            }
        ],
        remappings=[('/map', '/saved_map')],
        condition=LaunchConfigurationEquals('mode', 'localization'),
        output='screen',
    )

    # Activate the saved-map server automatically so RViz and the planners can
    # consume the localization map without any manual lifecycle commands.
    configure_saved_map_server = RegisterEventHandler(
        OnProcessStart(
            target_action=saved_map_server_node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(saved_map_server_node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    )
                )
            ],
        ),
        condition=LaunchConfigurationEquals('mode', 'localization'),
    )

    activate_saved_map_server = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=saved_map_server_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(saved_map_server_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        ),
        condition=LaunchConfigurationEquals('mode', 'localization'),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        output='screen',
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo GUI.'),
            world_arg,
            model_arg,
            mode_arg,
            use_rviz_arg,
            use_mpc_arg,
            use_planning_arg,
            rviz_config_arg,
            mapping_params_arg,
            localization_params_arg,
            serialized_map_arg,
            saved_map_yaml_arg,
            x_pose_arg,
            y_pose_arg,
            yaw_arg,
            gazebo,
            robot_state_publisher_node,
            spawn_entity_node,
            mpc_path_follower_node,
            astar_planner_node,
            local_path_planner_node,
            slam_toolbox_mapping_node,
            slam_toolbox_localization_node,
            saved_map_server_node,
            configure_saved_map_server,
            activate_saved_map_server,
            rviz_node,
        ]
    )
