#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()


    # launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_frame = LaunchConfiguration('map_frame')
    robot_base_frame = LaunchConfiguration('robot_base_frame')
    local_costmap_topic = LaunchConfiguration('local_costmap_topic')
    path_obstacle_threshold = LaunchConfiguration('path_obstacle_threshold')
    path_check_horizon = LaunchConfiguration('path_check_horizon')
    path_check_use_memory = LaunchConfiguration('path_check_use_memory')
    local_plan_frequency = LaunchConfiguration('local_plan_frequency')
    goal_tolerance = LaunchConfiguration('goal_tolerance')
    goal_yaw_tolerance = LaunchConfiguration('goal_yaw_tolerance')
    replan_cooldown = LaunchConfiguration('replan_cooldown')
    use_head_camera = LaunchConfiguration('use_head_camera')
    head_lookahead_distance = LaunchConfiguration('head_lookahead_distance')
    head_pan_ref_frame = LaunchConfiguration('head_pan_ref_frame')
    head_trajectory_duration_sec = LaunchConfiguration('head_trajectory_duration_sec')
    local_plan_topic = LaunchConfiguration('local_plan_topic')
    goal_reached_topic = LaunchConfiguration('goal_reached_topic')
    augmented_costmap_topic = LaunchConfiguration('augmented_costmap_topic')
    obstacle_decay_rate = LaunchConfiguration('obstacle_decay_rate')
    decay_frequency = LaunchConfiguration('decay_frequency')


    # launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock',
    )
    declare_map_frame = DeclareLaunchArgument(
        'map_frame',
        default_value='map',
        description='Fixed frame for TF lookup (robot pose)',
    )
    declare_robot_base_frame = DeclareLaunchArgument(
        'robot_base_frame',
        default_value='base_footprint',
        description='Robot base frame for TF lookup (map -> robot_base_frame)',
    )
    declare_local_costmap_topic = DeclareLaunchArgument(
        'local_costmap_topic',
        default_value='/local_costmap',
        description='Local costmap topic used for local A* planning',
    )
    declare_path_obstacle_threshold = DeclareLaunchArgument(
        'path_obstacle_threshold',
        default_value='75',
        description='Costmap cost >= this value is stamped into obstacle memory (0-100)',
    )
    declare_path_check_horizon = DeclareLaunchArgument(
        'path_check_horizon',
        default_value='1.5',
        description='Distance ahead on the global path to check for obstacles [m]',
    )
    declare_path_check_use_memory = DeclareLaunchArgument(
        'path_check_use_memory',
        default_value='true',
        description='true=obstacle memory grid, false=raw local costmap for path blocking check',
    )
    declare_local_plan_frequency = DeclareLaunchArgument(
        'local_plan_frequency',
        default_value='5.0',
        description='Frequency of local A* replanning [Hz]',
    )
    declare_goal_tolerance = DeclareLaunchArgument(
        'goal_tolerance',
        default_value='0.15',
        description='Distance to final goal at which navigation is considered complete [m]',
    )
    declare_goal_yaw_tolerance = DeclareLaunchArgument(
        'goal_yaw_tolerance',
        default_value='0.05',
        description='Yaw error threshold at which goal orientation is considered reached [rad]',
    )
    declare_replan_cooldown = DeclareLaunchArgument(
        'replan_cooldown',
        default_value='2.0',
        description='Minimum time between consecutive global replan requests [s]',
    )
    declare_use_head_camera = DeclareLaunchArgument(
        'use_head_camera',
        default_value='true',
        description='Tilt the head camera with the head servo during navigation',
    )
    declare_head_lookahead_distance = DeclareLaunchArgument(
        'head_lookahead_distance',
        default_value='0.8',
        description='Lookahead distance from robot along path for head camera pan tracking [m]',
    )
    declare_head_pan_ref_frame = DeclareLaunchArgument(
        'head_pan_ref_frame',
        default_value='head_servo_link',
        description='Reference TF frame for head camera pan calculation',
    )
    declare_head_trajectory_duration_sec = DeclareLaunchArgument(
        'head_trajectory_duration_sec',
        default_value='0.05',
        description='Duration for published joint trajectory points [s]',
    )
    declare_local_plan_topic = DeclareLaunchArgument(
        'local_plan_topic',
        default_value='/local_plan',
        description='20 Hz DWA local simulated trajectory topic',
    )
    declare_goal_reached_topic = DeclareLaunchArgument(
        'goal_reached_topic',
        default_value='/local_planner_goal_reached',
        description='Topic notifying goal reached from local planner',
    )
    declare_augmented_costmap_topic = DeclareLaunchArgument(
        'augmented_costmap_topic',
        default_value='/augmented_local_costmap',
        description='Topic to publish the memory-augmented costmap for the global planner',
    )
    declare_obstacle_decay_rate = DeclareLaunchArgument(
        'obstacle_decay_rate',
        default_value='5',
        description='Amount subtracted from memory grid cells per decay tick (0-100)',
    )
    declare_decay_frequency = DeclareLaunchArgument(
        'decay_frequency',
        default_value='2.0',
        description='Frequency of memory decay and augmented costmap publish [Hz]',
    )
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_map_frame)
    ld.add_action(declare_robot_base_frame)
    ld.add_action(declare_local_costmap_topic)
    ld.add_action(declare_path_obstacle_threshold)
    ld.add_action(declare_path_check_horizon)
    ld.add_action(declare_path_check_use_memory)
    ld.add_action(declare_local_plan_frequency)
    ld.add_action(declare_goal_tolerance)
    ld.add_action(declare_goal_yaw_tolerance)
    ld.add_action(declare_replan_cooldown)
    ld.add_action(declare_use_head_camera)
    ld.add_action(declare_head_lookahead_distance)
    ld.add_action(declare_head_pan_ref_frame)
    ld.add_action(declare_head_trajectory_duration_sec)
    ld.add_action(declare_local_plan_topic)
    ld.add_action(declare_goal_reached_topic)
    ld.add_action(declare_augmented_costmap_topic)
    ld.add_action(declare_obstacle_decay_rate)
    ld.add_action(declare_decay_frequency)


    # nodes
    navigation_manager = Node(
        package='erasers_g1_machida_navigation',
        executable='navigation_manager',
        name='navigation_manager',
        emulate_tty=True,
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'map_frame': map_frame,
            'robot_base_frame': robot_base_frame,
            'local_costmap_topic': local_costmap_topic,
            'path_obstacle_threshold': path_obstacle_threshold,
            'path_check_horizon': path_check_horizon,
            'path_check_use_memory': path_check_use_memory,
            'local_plan_frequency': local_plan_frequency,
            'goal_tolerance': goal_tolerance,
            'goal_yaw_tolerance': goal_yaw_tolerance,
            'replan_cooldown': replan_cooldown,
            'use_head_camera': use_head_camera,
            'head_lookahead_distance': head_lookahead_distance,
            'head_pan_ref_frame': head_pan_ref_frame,
            'head_trajectory_duration_sec': head_trajectory_duration_sec,
            'local_plan_topic': local_plan_topic,
            'goal_reached_topic': goal_reached_topic,
            'augmented_costmap_topic': augmented_costmap_topic,
            'obstacle_decay_rate': obstacle_decay_rate,
            'decay_frequency': decay_frequency,
        }],
    )
    ld.add_action(navigation_manager)


    return ld
