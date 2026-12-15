#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from ament_index_python.packages import get_package_share_directory
import os
from pathlib import Path
import tempfile
import yaml


def _as_optional_bool(value: str):
    normalized = value.strip().lower()
    if not normalized:
        return None
    if normalized in ("1", "true", "yes", "on"):
        return True
    if normalized in ("0", "false", "no", "off"):
        return False
    raise RuntimeError(f"Invalid boolean launch argument value: {value}")


def _as_optional_float(value: str):
    normalized = value.strip()
    if not normalized:
        return None
    return float(normalized)


def _rewrite_localization_params(
    localization_param_file: str,
    pcd_map_path: str,
    set_initial_pose,
    initial_pose_values: dict,
    enable_timer_publishing,
    pose_publish_frequency,
):
    should_rewrite = (
        bool(pcd_map_path)
        or set_initial_pose is not None
        or enable_timer_publishing is not None
        or pose_publish_frequency is not None
    )
    if not should_rewrite:
        return localization_param_file

    with Path(localization_param_file).open("r", encoding="utf-8") as stream:
        params = yaml.safe_load(stream)

    ros_params = params["/**"]["ros__parameters"]
    if pcd_map_path:
        ros_params["map_path"] = pcd_map_path
    if set_initial_pose is not None:
        ros_params["set_initial_pose"] = bool(set_initial_pose)
        if set_initial_pose:
            ros_params.update(initial_pose_values)
    if enable_timer_publishing is not None:
        ros_params["enable_timer_publishing"] = bool(enable_timer_publishing)
    if pose_publish_frequency is not None:
        ros_params["pose_publish_frequency"] = float(pose_publish_frequency)

    fd, rewritten_path = tempfile.mkstemp(
        prefix="machida_lidar_localization_", suffix=".yaml"
    )
    os.close(fd)
    with Path(rewritten_path).open("w", encoding="utf-8") as stream:
        yaml.safe_dump(params, stream, sort_keys=False)
    return rewritten_path


def _start_lidar_localization(context, *args, **kwargs):
    global_frame_id = LaunchConfiguration("map_frame").perform(context)
    odom_frame_id = LaunchConfiguration("odom_frame").perform(context)
    base_frame_id = LaunchConfiguration("localization_base_frame").perform(context)
    odom_topic = LaunchConfiguration("odom_topic").perform(context)

    initial_pose_values = {
        "initial_pose_x": float(LaunchConfiguration("initial_pose_x").perform(context)),
        "initial_pose_y": float(LaunchConfiguration("initial_pose_y").perform(context)),
        "initial_pose_z": float(LaunchConfiguration("initial_pose_z").perform(context)),
        "initial_pose_qx": float(
            LaunchConfiguration("initial_pose_qx").perform(context)
        ),
        "initial_pose_qy": float(
            LaunchConfiguration("initial_pose_qy").perform(context)
        ),
        "initial_pose_qz": float(
            LaunchConfiguration("initial_pose_qz").perform(context)
        ),
        "initial_pose_qw": float(
            LaunchConfiguration("initial_pose_qw").perform(context)
        ),
    }

    if _as_optional_bool(
        LaunchConfiguration("use_odom_localization_demo").perform(context)
    ):
        return [
            LogInfo(
                msg=(
                    "Using odom localization demo backend with "
                    f"{global_frame_id}->{odom_frame_id} and {odom_topic}"
                )
            ),
            Node(
                package="lidar_localization_ros2",
                executable="publish_pose_from_odom.py",
                name="pose_from_odom_publisher",
                emulate_tty=True,
                output="screen",
                parameters=[
                    {
                        "odom_topic": odom_topic,
                        "pose_topic": "/localization/pose_with_covariance",
                        "global_frame_id": global_frame_id,
                        "odom_frame_id": odom_frame_id,
                        "base_frame_id": base_frame_id,
                        **initial_pose_values,
                    }
                ],
            ),
        ]

    package_share = get_package_share_directory("lidar_localization_ros2")
    localization_launch = os.path.join(
        package_share,
        "launch",
        "nav2_lidar_localization.launch.py",
    )

    localization_param_dir = LaunchConfiguration("localization_param_dir").perform(
        context
    )
    pcd_map_path = LaunchConfiguration("pcd_map_path").perform(context).strip()
    set_initial_pose = _as_optional_bool(
        LaunchConfiguration("set_initial_pose").perform(context)
    )
    enable_timer_publishing = _as_optional_bool(
        LaunchConfiguration("localizer_enable_timer_publishing").perform(context)
    )
    pose_publish_frequency = _as_optional_float(
        LaunchConfiguration("localizer_pose_publish_frequency").perform(context)
    )

    effective_localization_params = _rewrite_localization_params(
        localization_param_file=localization_param_dir,
        pcd_map_path=pcd_map_path,
        set_initial_pose=set_initial_pose,
        initial_pose_values=initial_pose_values,
        enable_timer_publishing=enable_timer_publishing,
        pose_publish_frequency=pose_publish_frequency,
    )

    actions = []
    if pcd_map_path:
        actions.append(LogInfo(msg=f"Using pointcloud map override: {pcd_map_path}"))
    if set_initial_pose is True:
        actions.append(
            LogInfo(
                msg=(
                    "Using initial pose override: "
                    f"({initial_pose_values['initial_pose_x']}, "
                    f"{initial_pose_values['initial_pose_y']}, "
                    f"{initial_pose_values['initial_pose_z']})"
                )
            )
        )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch),
            launch_arguments={
                "localization_param_dir": effective_localization_params,
                "use_sim_time": LaunchConfiguration("use_sim_time").perform(context),
                "enable_map_odom_tf": LaunchConfiguration(
                    "localizer_enable_map_odom_tf"
                ).perform(context),
                "global_frame_id": global_frame_id,
                "odom_frame_id": odom_frame_id,
                "base_frame_id": base_frame_id,
                "cloud_topic": LaunchConfiguration("cloud_topic").perform(context),
                "twist_topic": LaunchConfiguration("twist_topic").perform(context),
                "imu_topic": LaunchConfiguration("imu_topic").perform(context),
                "publish_lidar_tf": LaunchConfiguration("publish_lidar_tf").perform(
                    context
                ),
                "lidar_frame_id": LaunchConfiguration("lidar_frame_id").perform(
                    context
                ),
                "lidar_tf_x": LaunchConfiguration("lidar_tf_x").perform(context),
                "lidar_tf_y": LaunchConfiguration("lidar_tf_y").perform(context),
                "lidar_tf_z": LaunchConfiguration("lidar_tf_z").perform(context),
                "lidar_tf_roll": LaunchConfiguration("lidar_tf_roll").perform(context),
                "lidar_tf_pitch": LaunchConfiguration("lidar_tf_pitch").perform(
                    context
                ),
                "lidar_tf_yaw": LaunchConfiguration("lidar_tf_yaw").perform(context),
                "publish_imu_tf": LaunchConfiguration("publish_imu_tf").perform(
                    context
                ),
                "imu_frame_id": LaunchConfiguration("imu_frame_id").perform(context),
                "imu_tf_x": LaunchConfiguration("imu_tf_x").perform(context),
                "imu_tf_y": LaunchConfiguration("imu_tf_y").perform(context),
                "imu_tf_z": LaunchConfiguration("imu_tf_z").perform(context),
                "imu_tf_roll": LaunchConfiguration("imu_tf_roll").perform(context),
                "imu_tf_pitch": LaunchConfiguration("imu_tf_pitch").perform(context),
                "imu_tf_yaw": LaunchConfiguration("imu_tf_yaw").perform(context),
            }.items(),
        )
    )
    return actions


def _start_map_server(context, *args, **kwargs):
    launch_map_server = _as_optional_bool(
        LaunchConfiguration("launch_map_server").perform(context)
    )

    if not launch_map_server:
        return [
            LogInfo(
                msg="launch_map_server is false. Skipping map_server and its lifecycle manager."
            )
        ]

    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    map_dir = LaunchConfiguration("map_dir").perform(context)
    map_name = LaunchConfiguration("map_name").perform(context)
    map_yaml_file = os.path.join(map_dir, f"{map_name}.yaml")

    nodes = []

    # map_server ノードの追加
    nodes.append(
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            emulate_tty=True,
            output="screen",
            parameters=[
                {
                    "yaml_filename": map_yaml_file,
                    "use_sim_time": use_sim_time,
                }
            ],
            remappings=[
                ("/map", "/map2d"),
            ],
        )
    )

    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_machida_map",
            emulate_tty=True,
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "node_names": ["map_server"],
                }
            ],
        )
    )

    return nodes


def generate_launch_description():
    ld = LaunchDescription()


    # default variables
    erasers_g1_navigation_pkg_share_dir = get_package_share_directory(
        "erasers_g1_navigation"
    )
    default_home_dir = os.environ.get("HOME", "/home/roboworks")
    default_map_dir = os.path.join(default_home_dir, "colcon_ws", "map")
    default_map_name = "map"
    default_localization_param_dir = os.path.join(
        erasers_g1_navigation_pkg_share_dir,
        "params",
        "nav2_ndt_g1.yaml",
    )


    # launch configurations
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    launch_map_server = LaunchConfiguration("launch_map_server")
    launch_localization = LaunchConfiguration("launch_localization")
    map_dir = LaunchConfiguration("map_dir")
    map_name = LaunchConfiguration("map_name")
    localization_param_dir = LaunchConfiguration("localization_param_dir")
    pcd_map_path = LaunchConfiguration("pcd_map_path")
    cloud_topic = LaunchConfiguration("cloud_topic")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    twist_topic = LaunchConfiguration("twist_topic")
    odom_topic = LaunchConfiguration("odom_topic")
    map_frame = LaunchConfiguration("map_frame")
    odom_frame = LaunchConfiguration("odom_frame")
    localization_base_frame = LaunchConfiguration("localization_base_frame")
    robot_base_frame = LaunchConfiguration("robot_base_frame")
    lidar_frame_id = LaunchConfiguration("lidar_frame_id")
    imu_frame_id = LaunchConfiguration("imu_frame_id")
    publish_lidar_tf = LaunchConfiguration("publish_lidar_tf")
    lidar_tf_x = LaunchConfiguration("lidar_tf_x")
    lidar_tf_y = LaunchConfiguration("lidar_tf_y")
    lidar_tf_z = LaunchConfiguration("lidar_tf_z")
    lidar_tf_roll = LaunchConfiguration("lidar_tf_roll")
    lidar_tf_pitch = LaunchConfiguration("lidar_tf_pitch")
    lidar_tf_yaw = LaunchConfiguration("lidar_tf_yaw")
    publish_imu_tf = LaunchConfiguration("publish_imu_tf")
    imu_tf_x = LaunchConfiguration("imu_tf_x")
    imu_tf_y = LaunchConfiguration("imu_tf_y")
    imu_tf_z = LaunchConfiguration("imu_tf_z")
    imu_tf_roll = LaunchConfiguration("imu_tf_roll")
    imu_tf_pitch = LaunchConfiguration("imu_tf_pitch")
    imu_tf_yaw = LaunchConfiguration("imu_tf_yaw")
    set_initial_pose = LaunchConfiguration("set_initial_pose")
    initial_pose_x = LaunchConfiguration("initial_pose_x")
    initial_pose_y = LaunchConfiguration("initial_pose_y")
    initial_pose_z = LaunchConfiguration("initial_pose_z")
    initial_pose_qx = LaunchConfiguration("initial_pose_qx")
    initial_pose_qy = LaunchConfiguration("initial_pose_qy")
    initial_pose_qz = LaunchConfiguration("initial_pose_qz")
    initial_pose_qw = LaunchConfiguration("initial_pose_qw")
    use_odom_localization_demo = LaunchConfiguration("use_odom_localization_demo")
    enable_reinitialization_supervisor = LaunchConfiguration(
        "enable_reinitialization_supervisor"
    )
    reinitialization_supervisor_use_latest_pose = LaunchConfiguration(
        "reinitialization_supervisor_use_latest_pose"
    )
    reinitialization_supervisor_publish_count = LaunchConfiguration(
        "reinitialization_supervisor_publish_count"
    )
    reinitialization_supervisor_publish_interval_sec = LaunchConfiguration(
        "reinitialization_supervisor_publish_interval_sec"
    )
    reinitialization_supervisor_cooldown_sec = LaunchConfiguration(
        "reinitialization_supervisor_cooldown_sec"
    )
    localizer_enable_map_odom_tf = LaunchConfiguration("localizer_enable_map_odom_tf")
    localizer_enable_timer_publishing = LaunchConfiguration(
        "localizer_enable_timer_publishing"
    )
    localizer_pose_publish_frequency = LaunchConfiguration(
        "localizer_pose_publish_frequency"
    )
    publish_localizer_pose_odom = LaunchConfiguration("publish_localizer_pose_odom")
    publish_identity_odom = LaunchConfiguration("publish_identity_odom")
    identity_odom_rate_hz = LaunchConfiguration("identity_odom_rate_hz")
    publish_twist_odom = LaunchConfiguration("publish_twist_odom")
    twist_odom_max_dt_sec = LaunchConfiguration("twist_odom_max_dt_sec")
    publish_cmd_vel_odom = LaunchConfiguration("publish_cmd_vel_odom")
    cmd_vel_odom_rate_hz = LaunchConfiguration("cmd_vel_odom_rate_hz")
    obstacle_threshold = LaunchConfiguration("obstacle_threshold")
    footprint = LaunchConfiguration("footprint")
    global_clearance = LaunchConfiguration("global_clearance")
    local_clearance = LaunchConfiguration("local_clearance")
    free_space_weight = LaunchConfiguration("free_space_weight")
    unknown_cost = LaunchConfiguration("unknown_cost")
    local_costmap_frame = LaunchConfiguration("local_costmap_frame")
    local_resolution = LaunchConfiguration("local_resolution")
    local_width = LaunchConfiguration("local_width")
    local_height = LaunchConfiguration("local_height")
    min_obstacle_height = LaunchConfiguration("min_obstacle_height")
    max_obstacle_height = LaunchConfiguration("max_obstacle_height")
    min_sensor_range = LaunchConfiguration("min_sensor_range")
    realsense_topic = LaunchConfiguration("realsense_topic")
    realsense_min_obstacle_height = LaunchConfiguration("realsense_min_obstacle_height")
    realsense_max_obstacle_height = LaunchConfiguration("realsense_max_obstacle_height")
    realsense_min_sensor_range = LaunchConfiguration("realsense_min_sensor_range")
    use_smoothing = LaunchConfiguration("use_smoothing")
    obstacle_cost_weight = LaunchConfiguration("obstacle_cost_weight")
    planner_obstacle_threshold = LaunchConfiguration("planner_obstacle_threshold")
    goal_snap_to_free = LaunchConfiguration("goal_snap_to_free")
    goal_snap_max_dist = LaunchConfiguration("goal_snap_max_dist")
    path_obstacle_threshold = LaunchConfiguration("path_obstacle_threshold")
    path_check_horizon = LaunchConfiguration("path_check_horizon")
    path_check_use_memory = LaunchConfiguration("path_check_use_memory")
    path_check_skip_radius = LaunchConfiguration("path_check_skip_radius")
    local_plan_frequency = LaunchConfiguration("local_plan_frequency")
    goal_tolerance = LaunchConfiguration("goal_tolerance")
    goal_yaw_tolerance = LaunchConfiguration("goal_yaw_tolerance")
    replan_cooldown = LaunchConfiguration("replan_cooldown")
    use_head_camera = LaunchConfiguration("use_head_camera")
    head_lookahead_distance = LaunchConfiguration("head_lookahead_distance")
    head_pan_ref_frame = LaunchConfiguration("head_pan_ref_frame")
    head_trajectory_duration_sec = LaunchConfiguration("head_trajectory_duration_sec")
    local_plan_topic = LaunchConfiguration("local_plan_topic")
    goal_reached_topic = LaunchConfiguration("goal_reached_topic")
    augmented_costmap_topic = LaunchConfiguration("augmented_costmap_topic")
    obstacle_decay_rate = LaunchConfiguration("obstacle_decay_rate")
    decay_frequency = LaunchConfiguration("decay_frequency")
    path_topic = LaunchConfiguration("path_topic")
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    execute_topic = LaunchConfiguration("execute_topic")
    lookahead_distance = LaunchConfiguration("lookahead_distance")
    linear_velocity = LaunchConfiguration("linear_velocity")
    max_angular_velocity = LaunchConfiguration("max_angular_velocity")
    min_angular_velocity = LaunchConfiguration("min_angular_velocity")
    max_path_deviation = LaunchConfiguration("max_path_deviation")
    slowdown_distance = LaunchConfiguration("slowdown_distance")
    min_linear_velocity = LaunchConfiguration("min_linear_velocity")
    max_linear_velocity = LaunchConfiguration("max_linear_velocity")
    control_frequency = LaunchConfiguration("control_frequency")
    holonomic = LaunchConfiguration("holonomic")
    max_linear_acceleration = LaunchConfiguration("max_linear_acceleration")
    max_angular_acceleration = LaunchConfiguration("max_angular_acceleration")
    sim_time = LaunchConfiguration("sim_time")
    sim_granularity = LaunchConfiguration("sim_granularity")
    vx_samples = LaunchConfiguration("vx_samples")
    vy_samples = LaunchConfiguration("vy_samples")
    vth_samples = LaunchConfiguration("vth_samples")
    heading_bias = LaunchConfiguration("heading_bias")
    path_bias = LaunchConfiguration("path_bias")
    speed_bias = LaunchConfiguration("speed_bias")

    default_pcd_map_path = [map_dir, "/", map_name, ".pcd"]


    # launch arguments
    declare_use_sim_time = DeclareLaunchArgument("use_sim_time", default_value="false")
    declare_autostart = DeclareLaunchArgument("autostart", default_value="true")
    declare_launch_map_server = DeclareLaunchArgument(
        "launch_map_server",
        default_value="true",
        description="Start nav2_map_server and publish its map as /map2d.",
    )
    declare_launch_localization = DeclareLaunchArgument(
        "launch_localization",
        default_value="true",
        description="Start lidar_localization_ros2 for map->odom localization.",
    )
    declare_map_dir = DeclareLaunchArgument(
        "map_dir",
        default_value=default_map_dir,
        description="Directory containing the map yaml and pcd files.",
    )
    declare_map_name = DeclareLaunchArgument(
        "map_name",
        default_value=default_map_name,
        description="Map file stem without extension. Uses <map_dir>/<map_name>.yaml and .pcd.",
    )
    declare_localization_param_dir = DeclareLaunchArgument(
        "localization_param_dir",
        default_value=default_localization_param_dir,
        description="Parameter file for lidar_localization_ros2.",
    )
    declare_pcd_map_path = DeclareLaunchArgument(
        "pcd_map_path",
        default_value=default_pcd_map_path,
        description="PointCloud map for lidar_localization_ros2.",
    )
    declare_cloud_topic = DeclareLaunchArgument(
        "cloud_topic",
        default_value="/utlidar/cloud_livox_mid360",
        description="Input PointCloud2 topic for lidar localization.",
    )
    declare_pointcloud_topic = DeclareLaunchArgument(
        "pointcloud_topic",
        default_value="/utlidar/cloud_livox_mid360",
        description="Input PointCloud2 topic for the local costmap.",
    )
    declare_imu_topic = DeclareLaunchArgument(
        "imu_topic",
        default_value="/utlidar/imu_livox_mid360",
        description="Input IMU topic for lidar localization.",
    )
    declare_twist_topic = DeclareLaunchArgument(
        "twist_topic",
        default_value="/twist",
        description="Input twist topic for lidar localization prediction.",
    )
    declare_odom_topic = DeclareLaunchArgument(
        "odom_topic",
        default_value="/odom",
        description="Odometry topic used by localization helper nodes.",
    )
    declare_map_frame = DeclareLaunchArgument("map_frame", default_value="map")
    declare_odom_frame = DeclareLaunchArgument("odom_frame", default_value="odom")
    declare_localization_base_frame = DeclareLaunchArgument(
        "localization_base_frame",
        default_value="base_link",
        description="Base frame used by lidar_localization_ros2.",
    )
    declare_robot_base_frame = DeclareLaunchArgument(
        "robot_base_frame",
        default_value="base_footprint",
        description="Planar robot frame used by erasers_g1_machida_navigation.",
    )
    declare_lidar_frame_id = DeclareLaunchArgument(
        "lidar_frame_id", default_value="livox_frame"
    )
    declare_imu_frame_id = DeclareLaunchArgument(
        "imu_frame_id", default_value="livox_frame"
    )
    declare_publish_lidar_tf = DeclareLaunchArgument(
        "publish_lidar_tf", default_value="false"
    )
    declare_lidar_tf_x = DeclareLaunchArgument("lidar_tf_x", default_value="0.0")
    declare_lidar_tf_y = DeclareLaunchArgument("lidar_tf_y", default_value="0.0")
    declare_lidar_tf_z = DeclareLaunchArgument("lidar_tf_z", default_value="0.0")
    declare_lidar_tf_roll = DeclareLaunchArgument("lidar_tf_roll", default_value="0.0")
    declare_lidar_tf_pitch = DeclareLaunchArgument(
        "lidar_tf_pitch", default_value="0.0"
    )
    declare_lidar_tf_yaw = DeclareLaunchArgument("lidar_tf_yaw", default_value="0.0")
    declare_publish_imu_tf = DeclareLaunchArgument(
        "publish_imu_tf", default_value="false"
    )
    declare_imu_tf_x = DeclareLaunchArgument("imu_tf_x", default_value="0.0")
    declare_imu_tf_y = DeclareLaunchArgument("imu_tf_y", default_value="0.0")
    declare_imu_tf_z = DeclareLaunchArgument("imu_tf_z", default_value="0.0")
    declare_imu_tf_roll = DeclareLaunchArgument("imu_tf_roll", default_value="0.0")
    declare_imu_tf_pitch = DeclareLaunchArgument("imu_tf_pitch", default_value="0.0")
    declare_imu_tf_yaw = DeclareLaunchArgument("imu_tf_yaw", default_value="0.0")
    declare_set_initial_pose = DeclareLaunchArgument(
        "set_initial_pose", default_value="true"
    )
    declare_initial_pose_x = DeclareLaunchArgument(
        "initial_pose_x", default_value="0.0"
    )
    declare_initial_pose_y = DeclareLaunchArgument(
        "initial_pose_y", default_value="0.0"
    )
    declare_initial_pose_z = DeclareLaunchArgument(
        "initial_pose_z", default_value="0.0"
    )
    declare_initial_pose_qx = DeclareLaunchArgument(
        "initial_pose_qx", default_value="0.0"
    )
    declare_initial_pose_qy = DeclareLaunchArgument(
        "initial_pose_qy", default_value="0.0"
    )
    declare_initial_pose_qz = DeclareLaunchArgument(
        "initial_pose_qz", default_value="0.0"
    )
    declare_initial_pose_qw = DeclareLaunchArgument(
        "initial_pose_qw", default_value="1.0"
    )
    declare_use_odom_localization_demo = DeclareLaunchArgument(
        "use_odom_localization_demo", default_value="false"
    )
    declare_enable_reinitialization_supervisor = DeclareLaunchArgument(
        "enable_reinitialization_supervisor", default_value="true"
    )
    declare_reinitialization_supervisor_use_latest_pose = DeclareLaunchArgument(
        "reinitialization_supervisor_use_latest_pose", default_value="false"
    )
    declare_reinitialization_supervisor_publish_count = DeclareLaunchArgument(
        "reinitialization_supervisor_publish_count", default_value="1"
    )
    declare_reinitialization_supervisor_publish_interval_sec = DeclareLaunchArgument(
        "reinitialization_supervisor_publish_interval_sec",
        default_value="0.2",
    )
    declare_reinitialization_supervisor_cooldown_sec = DeclareLaunchArgument(
        "reinitialization_supervisor_cooldown_sec",
        default_value="15.0",
    )
    declare_localizer_enable_map_odom_tf = DeclareLaunchArgument(
        "localizer_enable_map_odom_tf", default_value="true"
    )
    declare_localizer_enable_timer_publishing = DeclareLaunchArgument(
        "localizer_enable_timer_publishing", default_value="true"
    )
    declare_localizer_pose_publish_frequency = DeclareLaunchArgument(
        "localizer_pose_publish_frequency", default_value="10.0"
    )
    declare_publish_localizer_pose_odom = DeclareLaunchArgument(
        "publish_localizer_pose_odom", default_value="false"
    )
    declare_publish_identity_odom = DeclareLaunchArgument(
        "publish_identity_odom",
        default_value="false",
        description="Publish replay-safe odom->base TF when rosbag TF is missing or stale.",
    )
    declare_identity_odom_rate_hz = DeclareLaunchArgument(
        "identity_odom_rate_hz",
        default_value="100.0",
        description="Publish rate for replay-safe identity odom TF.",
    )
    declare_publish_twist_odom = DeclareLaunchArgument(
        "publish_twist_odom", default_value="false"
    )
    declare_twist_odom_max_dt_sec = DeclareLaunchArgument(
        "twist_odom_max_dt_sec", default_value="0.5"
    )
    declare_publish_cmd_vel_odom = DeclareLaunchArgument(
        "publish_cmd_vel_odom", default_value="false"
    )
    declare_cmd_vel_odom_rate_hz = DeclareLaunchArgument(
        "cmd_vel_odom_rate_hz", default_value="20.0"
    )
    declare_obstacle_threshold = DeclareLaunchArgument(
        "obstacle_threshold", default_value="50"
    )
    declare_footprint = DeclareLaunchArgument(
        "footprint",
        default_value="'0.1'",
        description="Robot footprint: radius, length,width, or x1,y1,... vertices.",
    )
    declare_global_clearance = DeclareLaunchArgument(
        "global_clearance", default_value="0.1"
    )
    declare_local_clearance = DeclareLaunchArgument(
        "local_clearance", default_value="0.30"
    )
    declare_free_space_weight = DeclareLaunchArgument(
        "free_space_weight",
        default_value="150.0",
        description="Weight for free-cell cost (k/d). 0 disables. Larger values prefer paths away from obstacles.",
    )
    declare_unknown_cost = DeclareLaunchArgument(
        "unknown_cost",
        default_value="0",
        description="Cost assigned to unknown cells (-1 in OccupancyGrid). 0=free, 1-98=traversable with penalty, 99+=impassable.",
    )
    declare_local_costmap_frame = DeclareLaunchArgument(
        "local_costmap_frame", default_value="odom"
    )
    declare_local_resolution = DeclareLaunchArgument(
        "local_resolution", default_value="0.05"
    )
    declare_local_width = DeclareLaunchArgument("local_width", default_value="4.0")
    declare_local_height = DeclareLaunchArgument("local_height", default_value="4.0")
    declare_min_obstacle_height = DeclareLaunchArgument(
        "min_obstacle_height", default_value="0.1"
    )
    declare_max_obstacle_height = DeclareLaunchArgument(
        "max_obstacle_height", default_value="2.0"
    )
    declare_min_sensor_range = DeclareLaunchArgument(
        "min_sensor_range", default_value="0.5"
    )
    declare_realsense_topic = DeclareLaunchArgument(
        "realsense_topic",
        default_value="/head_camera/d455/depth/color/points",
        description="RealSense PointCloud2 topic for local costmap. Empty to disable.",
    )
    declare_realsense_min_obstacle_height = DeclareLaunchArgument(
        "realsense_min_obstacle_height", default_value="0.15"
    )
    declare_realsense_max_obstacle_height = DeclareLaunchArgument(
        "realsense_max_obstacle_height", default_value="2.0"
    )
    declare_realsense_min_sensor_range = DeclareLaunchArgument(
        "realsense_min_sensor_range", default_value="0.5"
    )
    declare_use_smoothing = DeclareLaunchArgument("use_smoothing", default_value="true")
    declare_obstacle_cost_weight = DeclareLaunchArgument(
        "obstacle_cost_weight", default_value="5.0"
    )
    declare_planner_obstacle_threshold = DeclareLaunchArgument(
        "planner_obstacle_threshold", default_value="99"
    )
    declare_goal_snap_to_free = DeclareLaunchArgument(
        "goal_snap_to_free",
        default_value="true",
        description="Snap goal to nearest free cell when goal is inside an obstacle",
    )
    declare_goal_snap_max_dist = DeclareLaunchArgument(
        "goal_snap_max_dist",
        default_value="1.8",
        description="Max search radius for goal snapping [m]",
    )
    declare_path_obstacle_threshold = DeclareLaunchArgument(
        "path_obstacle_threshold", default_value="75"
    )
    declare_path_check_horizon = DeclareLaunchArgument(
        "path_check_horizon", default_value="0.3"
    )
    declare_path_check_use_memory = DeclareLaunchArgument(
        "path_check_use_memory", default_value="true"
    )
    declare_path_check_skip_radius = DeclareLaunchArgument(
        "path_check_skip_radius",
        default_value="0.27",
        description="Skip path points within this distance of robot in path blocked check [m]. 0 disables.",
    )
    declare_local_plan_frequency = DeclareLaunchArgument(
        "local_plan_frequency", default_value="5.0"
    )
    declare_goal_tolerance = DeclareLaunchArgument(
        "goal_tolerance", default_value="0.15"
    )
    declare_goal_yaw_tolerance = DeclareLaunchArgument(
        "goal_yaw_tolerance", default_value="0.05"
    )
    declare_replan_cooldown = DeclareLaunchArgument(
        "replan_cooldown", default_value="10.0"
    )
    declare_use_head_camera = DeclareLaunchArgument(
        "use_head_camera",
        default_value="true",
        description="Tilt the head camera with the head servo during navigation.",
    )
    declare_head_lookahead_distance = DeclareLaunchArgument(
        "head_lookahead_distance",
        default_value="0.8",
        description="Lookahead distance from robot along path for head camera pan tracking [m].",
    )
    declare_head_pan_ref_frame = DeclareLaunchArgument(
        "head_pan_ref_frame",
        default_value="head_servo_link",
        description="Reference TF frame for head camera pan calculation.",
    )
    declare_head_trajectory_duration_sec = DeclareLaunchArgument(
        "head_trajectory_duration_sec",
        default_value="0.05",
        description="Duration for published joint trajectory points [s].",
    )
    declare_local_plan_topic = DeclareLaunchArgument(
        "local_plan_topic", default_value="/local_plan"
    )
    declare_goal_reached_topic = DeclareLaunchArgument(
        "goal_reached_topic", default_value="/local_planner_goal_reached"
    )
    declare_augmented_costmap_topic = DeclareLaunchArgument(
        "augmented_costmap_topic", default_value="/augmented_local_costmap"
    )
    declare_obstacle_decay_rate = DeclareLaunchArgument(
        "obstacle_decay_rate", default_value="5"
    )
    declare_decay_frequency = DeclareLaunchArgument(
        "decay_frequency", default_value="2.0"
    )
    declare_path_topic = DeclareLaunchArgument(
        "path_topic", default_value="/execute_path_plan"
    )
    declare_cmd_vel_topic = DeclareLaunchArgument(
        "cmd_vel_topic", default_value="/cmd_vel"
    )
    declare_execute_topic = DeclareLaunchArgument(
        "execute_topic", default_value="/execute_local_planner"
    )
    declare_lookahead_distance = DeclareLaunchArgument(
        "lookahead_distance", default_value="1.0"
    )
    declare_linear_velocity = DeclareLaunchArgument(
        "linear_velocity", default_value="0.4"
    )
    declare_max_angular_velocity = DeclareLaunchArgument(
        "max_angular_velocity", default_value="1.0"
    )
    declare_min_angular_velocity = DeclareLaunchArgument(
        "min_angular_velocity", default_value="0.3"
    )
    declare_max_path_deviation = DeclareLaunchArgument(
        "max_path_deviation", default_value="2.0"
    )
    declare_slowdown_distance = DeclareLaunchArgument(
        "slowdown_distance", default_value="0.6"
    )
    declare_min_linear_velocity = DeclareLaunchArgument(
        "min_linear_velocity", default_value="0.21"
    )
    declare_max_linear_velocity = DeclareLaunchArgument(
        "max_linear_velocity", default_value="1.0"
    )
    declare_control_frequency = DeclareLaunchArgument(
        "control_frequency", default_value="20.0"
    )
    declare_holonomic = DeclareLaunchArgument("holonomic", default_value="true")
    declare_max_linear_acceleration = DeclareLaunchArgument(
        "max_linear_acceleration", default_value="0.5"
    )
    declare_max_angular_acceleration = DeclareLaunchArgument(
        "max_angular_acceleration", default_value="2.0"
    )
    declare_sim_time = DeclareLaunchArgument("sim_time", default_value="1.5")
    declare_sim_granularity = DeclareLaunchArgument(
        "sim_granularity", default_value="0.05"
    )
    declare_vx_samples = DeclareLaunchArgument("vx_samples", default_value="10")
    declare_vy_samples = DeclareLaunchArgument("vy_samples", default_value="5")
    declare_vth_samples = DeclareLaunchArgument("vth_samples", default_value="20")
    declare_heading_bias = DeclareLaunchArgument("heading_bias", default_value="24.0")
    declare_path_bias = DeclareLaunchArgument("path_bias", default_value="32.0")
    declare_speed_bias = DeclareLaunchArgument("speed_bias", default_value="6.0")
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_autostart)
    ld.add_action(declare_launch_map_server)
    ld.add_action(declare_launch_localization)
    ld.add_action(declare_map_dir)
    ld.add_action(declare_map_name)
    ld.add_action(declare_localization_param_dir)
    ld.add_action(declare_pcd_map_path)
    ld.add_action(declare_cloud_topic)
    ld.add_action(declare_pointcloud_topic)
    ld.add_action(declare_imu_topic)
    ld.add_action(declare_twist_topic)
    ld.add_action(declare_odom_topic)
    ld.add_action(declare_map_frame)
    ld.add_action(declare_odom_frame)
    ld.add_action(declare_localization_base_frame)
    ld.add_action(declare_robot_base_frame)
    ld.add_action(declare_lidar_frame_id)
    ld.add_action(declare_imu_frame_id)
    ld.add_action(declare_publish_lidar_tf)
    ld.add_action(declare_lidar_tf_x)
    ld.add_action(declare_lidar_tf_y)
    ld.add_action(declare_lidar_tf_z)
    ld.add_action(declare_lidar_tf_roll)
    ld.add_action(declare_lidar_tf_pitch)
    ld.add_action(declare_lidar_tf_yaw)
    ld.add_action(declare_publish_imu_tf)
    ld.add_action(declare_imu_tf_x)
    ld.add_action(declare_imu_tf_y)
    ld.add_action(declare_imu_tf_z)
    ld.add_action(declare_imu_tf_roll)
    ld.add_action(declare_imu_tf_pitch)
    ld.add_action(declare_imu_tf_yaw)
    ld.add_action(declare_set_initial_pose)
    ld.add_action(declare_initial_pose_x)
    ld.add_action(declare_initial_pose_y)
    ld.add_action(declare_initial_pose_z)
    ld.add_action(declare_initial_pose_qx)
    ld.add_action(declare_initial_pose_qy)
    ld.add_action(declare_initial_pose_qz)
    ld.add_action(declare_initial_pose_qw)
    ld.add_action(declare_use_odom_localization_demo)
    ld.add_action(declare_enable_reinitialization_supervisor)
    ld.add_action(declare_reinitialization_supervisor_use_latest_pose)
    ld.add_action(declare_reinitialization_supervisor_publish_count)
    ld.add_action(declare_reinitialization_supervisor_publish_interval_sec)
    ld.add_action(declare_reinitialization_supervisor_cooldown_sec)
    ld.add_action(declare_localizer_enable_map_odom_tf)
    ld.add_action(declare_localizer_enable_timer_publishing)
    ld.add_action(declare_localizer_pose_publish_frequency)
    ld.add_action(declare_publish_localizer_pose_odom)
    ld.add_action(declare_publish_identity_odom)
    ld.add_action(declare_identity_odom_rate_hz)
    ld.add_action(declare_publish_twist_odom)
    ld.add_action(declare_twist_odom_max_dt_sec)
    ld.add_action(declare_publish_cmd_vel_odom)
    ld.add_action(declare_cmd_vel_odom_rate_hz)
    ld.add_action(declare_obstacle_threshold)
    ld.add_action(declare_footprint)
    ld.add_action(declare_global_clearance)
    ld.add_action(declare_local_clearance)
    ld.add_action(declare_free_space_weight)
    ld.add_action(declare_unknown_cost)
    ld.add_action(declare_local_costmap_frame)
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
    ld.add_action(declare_use_smoothing)
    ld.add_action(declare_obstacle_cost_weight)
    ld.add_action(declare_planner_obstacle_threshold)
    ld.add_action(declare_goal_snap_to_free)
    ld.add_action(declare_goal_snap_max_dist)
    ld.add_action(declare_path_obstacle_threshold)
    ld.add_action(declare_path_check_horizon)
    ld.add_action(declare_path_check_use_memory)
    ld.add_action(declare_path_check_skip_radius)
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
    ld.add_action(declare_path_topic)
    ld.add_action(declare_cmd_vel_topic)
    ld.add_action(declare_execute_topic)
    ld.add_action(declare_lookahead_distance)
    ld.add_action(declare_linear_velocity)
    ld.add_action(declare_max_angular_velocity)
    ld.add_action(declare_min_angular_velocity)
    ld.add_action(declare_max_path_deviation)
    ld.add_action(declare_slowdown_distance)
    ld.add_action(declare_min_linear_velocity)
    ld.add_action(declare_max_linear_velocity)
    ld.add_action(declare_control_frequency)
    ld.add_action(declare_holonomic)
    ld.add_action(declare_max_linear_acceleration)
    ld.add_action(declare_max_angular_acceleration)
    ld.add_action(declare_sim_time)
    ld.add_action(declare_sim_granularity)
    ld.add_action(declare_vx_samples)
    ld.add_action(declare_vy_samples)
    ld.add_action(declare_vth_samples)
    ld.add_action(declare_heading_bias)
    ld.add_action(declare_path_bias)
    ld.add_action(declare_speed_bias)


    # actions
    set_logging_buffered_stream = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )
    set_use_sim_time = SetParameter(name="use_sim_time", value=use_sim_time)
    localization = GroupAction(
        condition=IfCondition(launch_localization),
        actions=[
            Node(
                package="lidar_localization_ros2",
                executable="publish_odom_from_localization.py",
                name="odom_from_localization_publisher",
                emulate_tty=True,
                output="screen",
                condition=IfCondition(publish_localizer_pose_odom),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "pose_topic": "/localization/pose_with_covariance",
                        "odom_topic": odom_topic,
                        "odom_frame_id": odom_frame,
                        "base_frame_id": localization_base_frame,
                        "publish_tf": True,
                    }
                ],
            ),
            Node(
                package="lidar_localization_ros2",
                executable="publish_identity_odom.py",
                name="identity_odom_publisher",
                emulate_tty=True,
                output="screen",
                condition=IfCondition(publish_identity_odom),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "odom_topic": odom_topic,
                        "odom_frame_id": odom_frame,
                        "base_frame_id": localization_base_frame,
                        "rate_hz": identity_odom_rate_hz,
                        "publish_tf": True,
                    }
                ],
            ),
            Node(
                package="lidar_localization_ros2",
                executable="publish_odom_from_twist.py",
                name="twist_odom_publisher",
                emulate_tty=True,
                output="screen",
                condition=IfCondition(publish_twist_odom),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "twist_topic": twist_topic,
                        "odom_topic": odom_topic,
                        "odom_frame_id": odom_frame,
                        "base_frame_id": localization_base_frame,
                        "max_dt_sec": twist_odom_max_dt_sec,
                        "publish_tf": True,
                    }
                ],
            ),
            Node(
                package="lidar_localization_ros2",
                executable="publish_cmd_vel_odom.py",
                name="cmd_vel_odom_publisher",
                emulate_tty=True,
                output="screen",
                condition=IfCondition(publish_cmd_vel_odom),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "cmd_vel_topic": cmd_vel_topic,
                        "odom_topic": odom_topic,
                        "odom_frame_id": odom_frame,
                        "base_frame_id": localization_base_frame,
                        "rate_hz": cmd_vel_odom_rate_hz,
                        "publish_tf": True,
                    }
                ],
            ),
            Node(
                package="lidar_localization_ros2",
                executable="republish_initialpose_on_reinit.py",
                name="reinitialization_supervisor",
                emulate_tty=True,
                output="screen",
                condition=IfCondition(enable_reinitialization_supervisor),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "request_topic": "/reinitialization_requested",
                        "initialpose_topic": "/initialpose",
                        "pose_topic": "/localization/pose_with_covariance",
                        "global_frame_id": map_frame,
                        "use_latest_pose": reinitialization_supervisor_use_latest_pose,
                        "publish_count": reinitialization_supervisor_publish_count,
                        "publish_interval_sec": reinitialization_supervisor_publish_interval_sec,
                        "republish_cooldown_sec": reinitialization_supervisor_cooldown_sec,
                        "initial_pose_x": initial_pose_x,
                        "initial_pose_y": initial_pose_y,
                        "initial_pose_z": initial_pose_z,
                        "initial_pose_qx": initial_pose_qx,
                        "initial_pose_qy": initial_pose_qy,
                        "initial_pose_qz": initial_pose_qz,
                        "initial_pose_qw": initial_pose_qw,
                    }
                ],
            ),
            OpaqueFunction(function=_start_lidar_localization),
        ],
    )
    start_map_server_action = OpaqueFunction(function=_start_map_server)
    ld.add_action(set_logging_buffered_stream)
    ld.add_action(set_use_sim_time)
    ld.add_action(localization)
    ld.add_action(start_map_server_action)


    # nodes
    global_costmap = Node(
        package="erasers_g1_machida_navigation",
        executable="costmap_node",
        name="global_costmap_node",
        emulate_tty=True,
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "obstacle_threshold": obstacle_threshold,
                "footprint": footprint,
                "clearance": global_clearance,
                "free_space_weight": free_space_weight,
                "unknown_cost": unknown_cost,
            }
        ],
    )
    local_costmap = Node(
        package="erasers_g1_machida_navigation",
        executable="local_costmap_node",
        name="local_costmap_node",
        emulate_tty=True,
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "lidar_topic": pointcloud_topic,
                "local_costmap_frame": local_costmap_frame,
                "robot_base_frame": robot_base_frame,
                "resolution": local_resolution,
                "local_width": local_width,
                "local_height": local_height,
                "min_obstacle_height": min_obstacle_height,
                "max_obstacle_height": max_obstacle_height,
                "min_sensor_range": min_sensor_range,
                "footprint": footprint,
                "clearance": local_clearance,
                "free_space_weight": free_space_weight,
                "unknown_cost": unknown_cost,
                "obstacle_threshold": obstacle_threshold,
                "realsense_topic": realsense_topic,
                "realsense_min_obstacle_height": realsense_min_obstacle_height,
                "realsense_max_obstacle_height": realsense_max_obstacle_height,
                "realsense_min_sensor_range": realsense_min_sensor_range,
            }
        ],
    )
    global_planner = Node(
        package="erasers_g1_machida_navigation",
        executable="global_planner",
        name="global_planner",
        emulate_tty=True,
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "obstacle_threshold": obstacle_threshold,
                "use_smoothing": use_smoothing,
                "obstacle_cost_weight": obstacle_cost_weight,
                "planner_obstacle_threshold": planner_obstacle_threshold,
                "unknown_cost": unknown_cost,
                "robot_base_frame": robot_base_frame,
                "local_costmap_topic": augmented_costmap_topic,
                "goal_snap_to_free": goal_snap_to_free,
                "goal_snap_max_dist": goal_snap_max_dist,
            }
        ],
    )
    navigation_manager = Node(
        package="erasers_g1_machida_navigation",
        executable="navigation_manager",
        name="navigation_manager",
        emulate_tty=True,
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "map_frame": map_frame,
                "robot_base_frame": robot_base_frame,
                "local_costmap_topic": "/local_costmap",
                "path_obstacle_threshold": path_obstacle_threshold,
                "path_check_horizon": path_check_horizon,
                "path_check_use_memory": path_check_use_memory,
                "path_check_skip_radius": path_check_skip_radius,
                "local_plan_frequency": local_plan_frequency,
                "goal_tolerance": goal_tolerance,
                "goal_yaw_tolerance": goal_yaw_tolerance,
                "replan_cooldown": replan_cooldown,
                "use_head_camera": use_head_camera,
                "head_lookahead_distance": head_lookahead_distance,
                "head_pan_ref_frame": head_pan_ref_frame,
                "head_trajectory_duration_sec": head_trajectory_duration_sec,
                "local_plan_topic": local_plan_topic,
                "goal_reached_topic": goal_reached_topic,
                "augmented_costmap_topic": augmented_costmap_topic,
                "obstacle_decay_rate": obstacle_decay_rate,
                "decay_frequency": decay_frequency,
            }
        ],
    )
    local_planner = Node(
        package="erasers_g1_machida_navigation",
        executable="dwa_local_planner",
        name="dwa_local_planner",
        emulate_tty=True,
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "path_topic": path_topic,
                "cmd_vel_topic": cmd_vel_topic,
                "execute_topic": execute_topic,
                "map_frame": map_frame,
                "robot_base_frame": robot_base_frame,
                "lookahead_distance": lookahead_distance,
                "max_angular_velocity": max_angular_velocity,
                "min_angular_velocity": min_angular_velocity,
                "goal_tolerance": goal_tolerance,
                "goal_yaw_tolerance": goal_yaw_tolerance,
                "max_path_deviation": max_path_deviation,
                "slowdown_distance": slowdown_distance,
                "min_linear_velocity": min_linear_velocity,
                "max_linear_velocity": max_linear_velocity,
                "control_frequency": control_frequency,
                "holonomic": holonomic,
                "max_linear_acceleration": max_linear_acceleration,
                "max_angular_acceleration": max_angular_acceleration,
                "sim_time": sim_time,
                "sim_granularity": sim_granularity,
                "vx_samples": vx_samples,
                "vy_samples": vy_samples,
                "vth_samples": vth_samples,
                "heading_bias": heading_bias,
                "path_bias": path_bias,
                "speed_bias": speed_bias,
                "local_plan_topic": local_plan_topic,
                "goal_reached_topic": goal_reached_topic,
            }
        ],
    )
    ld.add_action(global_costmap)
    ld.add_action(local_costmap)
    ld.add_action(global_planner)
    ld.add_action(navigation_manager)
    ld.add_action(local_planner)


    return ld
