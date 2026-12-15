#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()


    # launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    obstacle_threshold = LaunchConfiguration('obstacle_threshold')
    footprint = LaunchConfiguration('footprint')
    global_clearance = LaunchConfiguration('global_clearance')
    local_clearance = LaunchConfiguration('local_clearance')
    free_space_weight = LaunchConfiguration('free_space_weight')
    unknown_cost = LaunchConfiguration('unknown_cost')
    lidar_topic = LaunchConfiguration('lidar_topic')
    local_costmap_frame = LaunchConfiguration('local_costmap_frame')
    local_robot_base_frame = LaunchConfiguration('local_robot_base_frame')
    local_resolution = LaunchConfiguration('local_resolution')
    local_width = LaunchConfiguration('local_width')
    local_height = LaunchConfiguration('local_height')
    min_obstacle_height = LaunchConfiguration('min_obstacle_height')
    max_obstacle_height = LaunchConfiguration('max_obstacle_height')
    min_sensor_range = LaunchConfiguration('min_sensor_range')
    realsense_topic = LaunchConfiguration('realsense_topic')
    realsense_min_obstacle_height = LaunchConfiguration('realsense_min_obstacle_height')
    realsense_max_obstacle_height = LaunchConfiguration('realsense_max_obstacle_height')
    realsense_min_sensor_range = LaunchConfiguration('realsense_min_sensor_range')


    # launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock',
    )
    declare_obstacle_threshold = DeclareLaunchArgument(
        'obstacle_threshold',
        default_value='50',
        description='Occupancy value >= this is treated as obstacle',
    )
    declare_footprint = DeclareLaunchArgument(
        'footprint',
        default_value="'0.3'",
        description='Robot footprint: radius [m], rectangle length,width [m], or vertices [x1,y1,...]',
    )
    declare_global_clearance = DeclareLaunchArgument(
        'global_clearance',
        default_value='0.3',
        description='Extra clearance beyond robot body for global costmap [m]',
    )
    declare_local_clearance = DeclareLaunchArgument(
        'local_clearance',
        default_value='0.3',
        description='Extra clearance beyond robot body for local costmap [m]',
    )
    declare_free_space_weight = DeclareLaunchArgument(
        'free_space_weight',
        default_value='0.0',
        description='Weight for free-cell cost (k/d). 0 disables. Larger values prefer paths away from obstacles.',
    )
    declare_unknown_cost = DeclareLaunchArgument(
        'unknown_cost',
        default_value='0',
        description='Cost assigned to unknown cells (-1 in OccupancyGrid). 0=free, 1-98=traversable with penalty, 99+=impassable.',
    )
    declare_lidar_topic = DeclareLaunchArgument(
        'lidar_topic',
        default_value='/utlidar/cloud_livox_mid360',
        description='3D LiDAR PointCloud2 topic',
    )
    declare_local_costmap_frame = DeclareLaunchArgument(
        'local_costmap_frame',
        default_value='odom',
        description='Fixed frame for the local costmap (rolling window)',
    )
    declare_local_robot_base_frame = DeclareLaunchArgument(
        'local_robot_base_frame',
        default_value='base_footprint',
        description='Robot base frame for local costmap TF lookup',
    )
    declare_local_resolution = DeclareLaunchArgument(
        'local_resolution',
        default_value='0.05',
        description='Local costmap grid resolution [m/cell]',
    )
    declare_local_width = DeclareLaunchArgument(
        'local_width',
        default_value='4.0',
        description='Local costmap width centred on robot [m]',
    )
    declare_local_height = DeclareLaunchArgument(
        'local_height',
        default_value='4.0',
        description='Local costmap height centred on robot [m]',
    )
    declare_min_obstacle_height = DeclareLaunchArgument(
        'min_obstacle_height',
        default_value='0.1',
        description='Min point height above robot base treated as obstacle [m]',
    )
    declare_max_obstacle_height = DeclareLaunchArgument(
        'max_obstacle_height',
        default_value='2.0',
        description='Max point height above robot base treated as obstacle [m]',
    )
    declare_min_sensor_range = DeclareLaunchArgument(
        'min_sensor_range',
        default_value='0.5',
        description='Min distance from sensor origin to accept a point [m] (LiDAR dead zone)',
    )
    declare_realsense_topic = DeclareLaunchArgument(
        'realsense_topic',
        default_value='/head_camera/d455/depth/color/points',
        description='RealSense PointCloud2 topic. Empty string disables RealSense input.',
    )
    declare_realsense_min_obstacle_height = DeclareLaunchArgument(
        'realsense_min_obstacle_height',
        default_value='0.15',
        description='Min point height above robot base for RealSense [m]',
    )
    declare_realsense_max_obstacle_height = DeclareLaunchArgument(
        'realsense_max_obstacle_height',
        default_value='1.0',
        description='Max point height above robot base for RealSense [m]',
    )
    declare_realsense_min_sensor_range = DeclareLaunchArgument(
        'realsense_min_sensor_range',
        default_value='0.2',
        description='Min distance from RealSense sensor origin to accept a point [m]',
    )
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_obstacle_threshold)
    ld.add_action(declare_footprint)
    ld.add_action(declare_global_clearance)
    ld.add_action(declare_local_clearance)
    ld.add_action(declare_free_space_weight)
    ld.add_action(declare_unknown_cost)
    ld.add_action(declare_lidar_topic)
    ld.add_action(declare_local_costmap_frame)
    ld.add_action(declare_local_robot_base_frame)
    ld.add_action(declare_local_resolution)
    ld.add_action(declare_local_width)
    ld.add_action(declare_local_height)
    ld.add_action(declare_min_obstacle_height)
    ld.add_action(declare_max_obstacle_height)
    ld.add_action(declare_min_sensor_range)
    ld.add_action(declare_realsense_topic)
    ld.add_action(declare_realsense_min_obstacle_height)
    ld.add_action(declare_realsense_max_obstacle_height)
    ld.add_action(declare_realsense_min_sensor_range)


    # nodes
    costmap_node = Node(
        package='erasers_g1_machida_navigation',
        executable='costmap_node',
        name='costmap_node',
        emulate_tty=True,
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'obstacle_threshold': obstacle_threshold,
            'footprint': footprint,
            'clearance': global_clearance,
            'free_space_weight': free_space_weight,
            'unknown_cost': unknown_cost,
        }],
    )
    local_costmap_node = Node(
        package='erasers_g1_machida_navigation',
        executable='local_costmap_node',
        name='local_costmap_node',
        emulate_tty=True,
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'lidar_topic': lidar_topic,
            'local_costmap_frame': local_costmap_frame,
            'robot_base_frame': local_robot_base_frame,
            'resolution': local_resolution,
            'local_width': local_width,
            'local_height': local_height,
            'min_obstacle_height': min_obstacle_height,
            'max_obstacle_height': max_obstacle_height,
            'min_sensor_range': min_sensor_range,
            'footprint': footprint,
            'clearance': local_clearance,
            'free_space_weight': free_space_weight,
            'unknown_cost': unknown_cost,
            'obstacle_threshold': obstacle_threshold,
            'realsense_topic': realsense_topic,
            'realsense_min_obstacle_height': realsense_min_obstacle_height,
            'realsense_max_obstacle_height': realsense_max_obstacle_height,
            'realsense_min_sensor_range': realsense_min_sensor_range,
        }],
    )
    ld.add_action(costmap_node)
    ld.add_action(local_costmap_node)


    return ld
