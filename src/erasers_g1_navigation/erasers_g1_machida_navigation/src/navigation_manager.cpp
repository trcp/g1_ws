#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "erasers_g1_interfaces/srv/move_servo.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/srv/get_plan.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace erasers_g1_machida_navigation
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

static double yaw_from_quat(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

static double distance(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

static double normalize_angle(double a)
{
  while (a >  M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

using MoveServo = erasers_g1_interfaces::srv::MoveServo;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using NavigateGoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;

enum class NavigationFinishReason
{
  Success,
  Fatal,
  Cancel
};

class NavigationManager : public rclcpp::Node
{
public:
  explicit NavigationManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("navigation_manager", options)
  {
    declare_parameter("map_frame",               std::string("map"));
    declare_parameter("robot_base_frame",        std::string("base_footprint"));
    declare_parameter("local_costmap_topic",     std::string("/local_costmap"));
    declare_parameter("augmented_costmap_topic", std::string("/augmented_local_costmap"));
    declare_parameter("path_obstacle_threshold", 75);
    declare_parameter("path_check_horizon",      1.5);   // how far ahead to check for obstacles [m]
    declare_parameter("path_check_use_memory",   true);  // true=memory grid, false=raw local costmap
    declare_parameter("path_check_skip_radius",  0.0);   // skip path points within this distance of robot [m]
    declare_parameter("local_plan_frequency",    5.0);
    declare_parameter("goal_tolerance",          0.15);
    declare_parameter("replan_cooldown",         2.0);
    declare_parameter("obstacle_decay_rate",     5);
    declare_parameter("decay_frequency",         2.0);
    declare_parameter("goal_yaw_tolerance",      0.05);
    declare_parameter("move_servo_service",      std::string("/move_servo"));
    declare_parameter("move_servo_timeout_sec",  2.0);
    declare_parameter("navigation_start_tilt",   0.7);
    declare_parameter("navigation_finish_pan",   0.0);
    declare_parameter("navigation_finish_tilt",  0.0);
    declare_parameter("use_head_camera",         true);
    declare_parameter("local_plan_topic",        std::string("/local_plan"));
    declare_parameter("goal_reached_topic",      std::string("/local_planner_goal_reached"));
    declare_parameter("cmd_vel_topic",           std::string("/cmd_vel"));
    declare_parameter("head_trajectory_topic",   std::string("/head_controller/joint_trajectory"));
    declare_parameter("head_pan_joint_name",     std::string("xl330_joint"));
    declare_parameter("head_tilt_joint_name",    std::string("d455_joint"));
    declare_parameter("head_pan_ref_frame",      std::string("head_servo_link"));
    declare_parameter("head_lookahead_distance", 0.8);
    declare_parameter("head_max_pan",            0.7);
    declare_parameter("head_pan_kp",             3.5);
    declare_parameter("head_max_pan_vel",        2.0);
    declare_parameter("head_pan_deadband",       0.03);
    declare_parameter("head_trajectory_duration_sec", 0.08);
    declare_parameter("head_angular_lead_sec",   0.6);
    declare_parameter("head_goal_align_return_rad", 0.20);
    declare_parameter("recalibrate_pan_on_finish",    true);
    declare_parameter("calibrate_pan_service",        std::string("/calibrate_head_pan"));
    declare_parameter("calibrate_pan_timeout_sec",    10.0);

    map_frame_        = get_parameter("map_frame").as_string();
    robot_base_frame_ = get_parameter("robot_base_frame").as_string();

    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10,
      std::bind(&NavigationManager::goal_callback, this, std::placeholders::_1));

    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      get_parameter("local_costmap_topic").as_string(), 1,
      std::bind(&NavigationManager::costmap_callback, this, std::placeholders::_1));

    local_plan_sub_ = create_subscription<nav_msgs::msg::Path>(
      get_parameter("local_plan_topic").as_string(), 10,
      std::bind(&NavigationManager::dwa_local_plan_callback, this, std::placeholders::_1));

    goal_reached_sub_ = create_subscription<std_msgs::msg::Bool>(
      get_parameter("goal_reached_topic").as_string(), 10,
      std::bind(&NavigationManager::goal_reached_callback, this, std::placeholders::_1));

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      get_parameter("cmd_vel_topic").as_string(), 10,
      std::bind(&NavigationManager::cmd_vel_callback, this, std::placeholders::_1));

    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      std::bind(&NavigationManager::joint_state_callback, this, std::placeholders::_1));

    auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map2d", latched_qos,
      std::bind(&NavigationManager::map_callback, this, std::placeholders::_1));

    current_plan_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/execute_path_plan", latched_qos);
    execute_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/execute_local_planner", rclcpp::QoS(1).reliable());
    augmented_costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      get_parameter("augmented_costmap_topic").as_string(), latched_qos);
    blocked_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      "/path_blocked_marker", rclcpp::QoS(1).reliable());
    head_trajectory_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      get_parameter("head_trajectory_topic").as_string(), rclcpp::QoS(10).reliable());

    plan_client_ = create_client<nav_msgs::srv::GetPlan>("/compute_global_plan");
    move_servo_client_ = create_client<MoveServo>(
      get_parameter("move_servo_service").as_string());
    calib_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    calibrate_pan_client_ = create_client<std_srvs::srv::Trigger>(
      get_parameter("calibrate_pan_service").as_string(),
      rmw_qos_profile_services_default,
      calib_cb_group_);

    const double local_freq = std::max(0.1, get_parameter("local_plan_frequency").as_double());
    local_plan_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / local_freq),
      std::bind(&NavigationManager::local_plan_callback, this));

    const double decay_freq = std::max(0.1, get_parameter("decay_frequency").as_double());
    decay_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / decay_freq),
      std::bind(&NavigationManager::decay_timer_callback, this));

    action_server_ = rclcpp_action::create_server<nav2_msgs::action::NavigateToPose>(
      this, "navigate_to_pose",
      std::bind(&NavigationManager::handle_goal,     this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&NavigationManager::handle_cancel,   this, std::placeholders::_1),
      std::bind(&NavigationManager::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "NavigationManager ready: monitor=%.1f Hz check_horizon=%.2f m decay=%.1f Hz cooldown=%.2f s",
      local_freq,
      get_parameter("path_check_horizon").as_double(),
      decay_freq,
      get_parameter("replan_cooldown").as_double());
    RCLCPP_INFO(get_logger(), "Action server 'navigate_to_pose' ready");
  }

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const NavigateToPose::Goal> goal)
  {
    RCLCPP_INFO(get_logger(), "Action goal received: (%.3f, %.3f)",
      goal->pose.pose.position.x, goal->pose.pose.position.y);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<NavigateGoalHandle> /*goal_handle*/)
  {
    RCLCPP_INFO(get_logger(), "Navigation cancel requested via action");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(
    const std::shared_ptr<NavigateGoalHandle> goal_handle)
  {
    begin_navigation(goal_handle->get_goal()->pose, goal_handle);
  }

  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(memory_mutex_);
    if (memory_initialized_) return;

    memory_info_ = msg->info;
    memory_grid_.assign(
      static_cast<size_t>(msg->info.width) * msg->info.height, 0);
    memory_initialized_ = true;

    RCLCPP_INFO(get_logger(),
      "Obstacle memory grid initialized: %dx%d res=%.3f m/cell",
      msg->info.width, msg->info.height, msg->info.resolution);
  }

  void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    RCLCPP_INFO(get_logger(), "Goal received: (%.3f, %.3f)",
      msg->pose.position.x, msg->pose.position.y);
    begin_navigation(*msg, nullptr);
  }

  void costmap_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      local_costmap_ = msg;
    }
    {
      std::lock_guard<std::mutex> lock(memory_mutex_);
      if (memory_initialized_) {
        stamp_to_memory_locked(*msg);
      }
    }
  }

  void stamp_to_memory_locked(const nav_msgs::msg::OccupancyGrid & costmap)
  {
    const auto & linfo = costmap.info;
    const std::string & local_frame = costmap.header.frame_id;
    const int lw = static_cast<int>(linfo.width);
    const int lh = static_cast<int>(linfo.height);
    const int obstacle_thr = get_parameter("path_obstacle_threshold").as_int();

    double tx = 0.0, ty = 0.0;
    double cos_r = 1.0, sin_r = 0.0;
    const bool same_frame = (local_frame == map_frame_ || local_frame.empty());
    if (!same_frame) {
      try {
        const auto tf = tf_buffer_->lookupTransform(
          map_frame_, local_frame, tf2::TimePointZero);
        tx = tf.transform.translation.x;
        ty = tf.transform.translation.y;
        const double yaw = yaw_from_quat(tf.transform.rotation);
        cos_r = std::cos(yaw);
        sin_r = std::sin(yaw);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "stamp_to_memory: TF %s -> %s failed: %s",
          local_frame.c_str(), map_frame_.c_str(), ex.what());
        return;
      }
    }

    const double lox  = linfo.origin.position.x;
    const double loy  = linfo.origin.position.y;
    const double lres = linfo.resolution;
    const double gox  = memory_info_.origin.position.x;
    const double goy  = memory_info_.origin.position.y;
    const double gres = memory_info_.resolution;
    const int gw = static_cast<int>(memory_info_.width);
    const int gh = static_cast<int>(memory_info_.height);

    for (int ly = 0; ly < lh; ++ly) {
      for (int lx = 0; lx < lw; ++lx) {
        const int8_t val = costmap.data[static_cast<size_t>(ly * lw + lx)];
        if (val <= 0) continue;

        const double lcx = lox + (lx + 0.5) * lres;
        const double lcy = loy + (ly + 0.5) * lres;

        double gcx, gcy;
        if (same_frame) {
          gcx = lcx;
          gcy = lcy;
        } else {
          gcx = cos_r * lcx - sin_r * lcy + tx;
          gcy = sin_r * lcx + cos_r * lcy + ty;
        }

        const int gx = static_cast<int>((gcx - gox) / gres);
        const int gy = static_cast<int>((gcy - goy) / gres);
        if (gx < 0 || gx >= gw || gy < 0 || gy >= gh) continue;

        auto & cell = memory_grid_[static_cast<size_t>(gy * gw + gx)];
        const int8_t stamp_val = (static_cast<int>(val) >= obstacle_thr) ?
          static_cast<int8_t>(100) : val;
        if (stamp_val > cell) cell = stamp_val;
      }
    }
  }

  void decay_timer_callback()
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr current_costmap;
    {
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      current_costmap = local_costmap_;
    }

    std::lock_guard<std::mutex> lock(memory_mutex_);
    if (!memory_initialized_) return;

    const int decay = get_parameter("obstacle_decay_rate").as_int();
    for (auto & cell : memory_grid_) {
      if (cell > 0) {
        const int next = static_cast<int>(cell) - decay;
        cell = static_cast<int8_t>(next > 0 ? next : 0);
      }
    }

    if (current_costmap && !current_costmap->data.empty()) {
      stamp_to_memory_locked(*current_costmap);
    }

    publish_augmented_costmap_locked();
  }

  void publish_augmented_costmap_locked()
  {
    nav_msgs::msg::OccupancyGrid out;
    out.header.stamp    = now();
    out.header.frame_id = map_frame_;
    out.info            = memory_info_;
    out.data            = memory_grid_;
    augmented_costmap_pub_->publish(out);
  }

  void publish_augmented_costmap_now()
  {
    std::lock_guard<std::mutex> lock(memory_mutex_);
    if (!memory_initialized_) return;
    publish_augmented_costmap_locked();
  }

  void begin_navigation(
    const geometry_msgs::msg::PoseStamped & goal,
    const std::shared_ptr<NavigateGoalHandle> goal_handle)
  {
    const uint64_t nav_id = next_navigation_id_.fetch_add(1) + 1;
    const uint64_t previous_nav_id = active_navigation_id_.exchange(nav_id);

    cancel_pending_start_servo(previous_nav_id);
    mark_planning_complete(previous_nav_id);
    cancel_plan_retry();

    std::shared_ptr<NavigateGoalHandle> goal_to_abort;
    {
      std::lock_guard<std::mutex> lock(action_mutex_);
      if (active_goal_handle_ && active_goal_handle_->is_active()) {
        goal_to_abort = active_goal_handle_;
      }
      active_goal_handle_ = goal_handle;
      if (active_goal_handle_) {
        action_start_time_ = now();
      }
    }

    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      path_.clear();
      path_frame_id_.clear();
      stored_goal_      = goal;
      goal_yaw_         = yaw_from_quat(goal.pose.orientation);
      has_path_         = false;
      position_reached_ = false;
      has_dwa_plan_     = false;
    }

    replan_initialized_ = false;
    publish_execute(false);

    if (goal_to_abort) {
      goal_to_abort->abort(std::make_shared<NavigateToPose::Result>());
      RCLCPP_INFO(get_logger(), "Previous navigation action aborted by a new goal");
    }

    (void)previous_nav_id;
    request_start_servo_then_plan(nav_id, goal);
  }

  bool is_active_navigation(uint64_t nav_id) const
  {
    return nav_id != 0 && active_navigation_id_.load() == nav_id;
  }

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (!msg) return;
    const std::string pan_joint = get_parameter("head_pan_joint_name").as_string();
    const std::string tilt_joint = get_parameter("head_tilt_joint_name").as_string();
    const size_t count = std::min(msg->name.size(), msg->position.size());
    std::lock_guard<std::mutex> lock(servo_mutex_);
    for (size_t i = 0; i < count; ++i) {
      if (!std::isfinite(msg->position[i])) continue;
      if (msg->name[i] == pan_joint) {
        current_head_pan_ = msg->position[i];
        has_head_joint_state_ = true;
      } else if (msg->name[i] == tilt_joint) {
        current_head_tilt_ = msg->position[i];
      }
    }
  }

  void publish_head_trajectory(
    double pan,
    double tilt,
    double duration_sec,
    bool force = false,
    double pan_vel = 0.0,
    double tilt_vel = 0.0)
  {
    if (!get_parameter("use_head_camera").as_bool()) return;

    {
      std::lock_guard<std::mutex> lock(servo_mutex_);
      if (!force && has_last_head_cmd_ &&
          std::abs(pan - last_cmd_pan_) < 0.005 &&
          std::abs(tilt - last_cmd_tilt_) < 0.005 &&
          std::abs(pan_vel - last_cmd_pan_vel_) < 0.01 &&
          std::abs(pan_vel) < 1e-3)
      {
        return;
      }
      last_cmd_pan_ = pan;
      last_cmd_tilt_ = tilt;
      last_cmd_pan_vel_ = pan_vel;
      has_last_head_cmd_ = true;
    }

    trajectory_msgs::msg::JointTrajectory traj;
    traj.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    traj.joint_names = {
      get_parameter("head_pan_joint_name").as_string(),
      get_parameter("head_tilt_joint_name").as_string()
    };

    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = {pan, tilt};
    pt.velocities = {pan_vel, tilt_vel};
    pt.time_from_start = rclcpp::Duration::from_seconds(std::max(0.02, duration_sec));
    traj.points.push_back(pt);

    head_trajectory_pub_->publish(traj);
  }

  void publish_head_pan_velocity_step(double target_pan)
  {
    if (!get_parameter("use_head_camera").as_bool()) return;

    const double max_pan = std::max(0.0, get_parameter("head_max_pan").as_double());
    const double kp = std::max(0.1, get_parameter("head_pan_kp").as_double());
    const double max_vel = std::max(0.05, get_parameter("head_max_pan_vel").as_double());
    const double deadband = std::max(0.0, get_parameter("head_pan_deadband").as_double());
    const double dt = std::max(0.05, get_parameter("head_trajectory_duration_sec").as_double());
    const double tilt = get_parameter("navigation_start_tilt").as_double();

    const double clamped_target = std::clamp(target_pan, -max_pan, max_pan);

    double cur_pan = 0.0;
    {
      std::lock_guard<std::mutex> lock(servo_mutex_);
      cur_pan = has_head_joint_state_ ? current_head_pan_ : last_cmd_pan_;
    }

    const double err = clamped_target - cur_pan;
    double pan_vel = 0.0;
    if (std::abs(err) > deadband) {
      pan_vel = std::clamp(kp * err, -max_vel, max_vel);
    }

    // ソフトリミット境界での外向き速度クランプ
    if ((cur_pan >= max_pan && pan_vel > 0.0) || (cur_pan <= -max_pan && pan_vel < 0.0)) {
      pan_vel = 0.0;
    }

    double cmd_pan = std::clamp(cur_pan + pan_vel * dt, -max_pan, max_pan);
    if (pan_vel > 0.0) {
      cmd_pan = std::min(cmd_pan, clamped_target);
    } else if (pan_vel < 0.0) {
      cmd_pan = std::max(cmd_pan, clamped_target);
    } else {
      cmd_pan = clamped_target;
    }

    publish_head_trajectory(cmd_pan, tilt, dt, false, pan_vel, 0.0);
  }

  bool compute_path_lookahead_yaw(
    const std::vector<Point2D> & pts,
    const Point2D & robot,
    double ref_x,
    double ref_y,
    double ref_yaw,
    double lookahead_dist,
    double & rel_yaw_out) const
  {
    if (pts.empty()) return false;
    const size_t nearest_idx = find_nearest_index(pts, robot);
    Point2D lookahead_pt = pts[nearest_idx];
    double look_acc = distance(robot, pts[nearest_idx]);
    if (look_acc < lookahead_dist) {
      for (size_t i = nearest_idx + 1; i < pts.size(); ++i) {
        look_acc += distance(pts[i - 1], pts[i]);
        lookahead_pt = pts[i];
        if (look_acc >= lookahead_dist) {
          break;
        }
      }
    }
    if (std::hypot(lookahead_pt.x - ref_x, lookahead_pt.y - ref_y) <= 0.05) {
      return false;
    }
    const double path_yaw = std::atan2(
      lookahead_pt.y - ref_y, lookahead_pt.x - ref_x);
    rel_yaw_out = normalize_angle(path_yaw - ref_yaw);
    return true;
  }

  void update_head_pan_along_path(
    const std::vector<Point2D> & pts,
    const Point2D & robot,
    double robot_yaw)
  {
    if (!get_parameter("use_head_camera").as_bool()) return;

    double ref_x = robot.x;
    double ref_y = robot.y;
    double ref_yaw = robot_yaw;
    const std::string pan_ref_frame = get_parameter("head_pan_ref_frame").as_string();
    if (!pan_ref_frame.empty() && pan_ref_frame != robot_base_frame_) {
      try {
        const auto tf = tf_buffer_->lookupTransform(
          map_frame_, pan_ref_frame, tf2::TimePointZero);
        ref_x   = tf.transform.translation.x;
        ref_y   = tf.transform.translation.y;
        ref_yaw = yaw_from_quat(tf.transform.rotation);
      } catch (const tf2::TransformException &) {
        // Fallback to robot_base_frame pose
      }
    }

    std::vector<Point2D> global_path;
    bool position_reached = false;
    double goal_yaw = 0.0;
    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      global_path      = path_;
      position_reached = position_reached_;
      goal_yaw         = goal_yaw_;
    }

    double cmd_vx = 0.0, cmd_vy = 0.0, cmd_wz = 0.0;
    bool has_recent_cmd_vel = false;
    {
      std::lock_guard<std::mutex> lock(servo_mutex_);
      if (has_cmd_vel_) {
        has_recent_cmd_vel = (get_clock()->now() - last_cmd_vel_time_).seconds() < 0.30;
        cmd_vx = latest_cmd_vx_;
        cmd_vy = latest_cmd_vy_;
        cmd_wz = latest_cmd_wz_;
      }
    }

    const double max_pan = std::max(0.0, get_parameter("head_max_pan").as_double());
    const double lead_sec = std::max(0.0, get_parameter("head_angular_lead_sec").as_double());
    const double align_return_rad = std::max(
      0.05, get_parameter("head_goal_align_return_rad").as_double());
    const double head_lookahead = std::max(
      0.2, get_parameter("head_lookahead_distance").as_double());

    // 1. ゴール位置到達後のその場旋回 (Yaw Alignment) フェーズ:
    //    旋回方向の空間を先行確認し，目標角度に収束する直前で正面 (0.0) に戻す
    if (position_reached) {
      double yaw_err = normalize_angle(goal_yaw - ref_yaw);
      if (std::abs(yaw_err) <= align_return_rad) {
        publish_head_pan_velocity_step(0.0);
        return;
      }
      if (has_recent_cmd_vel && std::abs(cmd_wz) > 0.12 && std::abs(yaw_err) > 1.2) {
        yaw_err = (cmd_wz >= 0.0) ? std::abs(yaw_err) : -std::abs(yaw_err);
      }
      double lead_yaw = yaw_err;
      if (has_recent_cmd_vel && std::abs(cmd_wz) > 0.05) {
        const double rot_lead = cmd_wz * lead_sec;
        if (std::abs(rot_lead) > std::abs(lead_yaw)) {
          lead_yaw = rot_lead;
        }
      }
      publish_head_pan_velocity_step(std::clamp(lead_yaw, -max_pan, max_pan));
      return;
    }

    // 2. 経路追従・コーナー進入・その場旋回フェーズ:
    //    グローバル経路の先読み角 (0.8 m) と DWA ローカル軌道の先読み角の双方を評価
    double global_rel_yaw = 0.0;
    const bool has_global_yaw = compute_path_lookahead_yaw(
      global_path, robot, ref_x, ref_y, ref_yaw, head_lookahead, global_rel_yaw);

    double local_rel_yaw = 0.0;
    const bool has_local_yaw = (&pts != &global_path) && compute_path_lookahead_yaw(
      pts, robot, ref_x, ref_y, ref_yaw, head_lookahead, local_rel_yaw);

    double base_yaw = 0.0;
    if (has_global_yaw && has_local_yaw) {
      // コーナー進入時はグローバル経路の先読み角が大きくなり，
      // 障害物回避スワーブ時はローカル軌道の先読み角が大きくなるため，絶対値の大きい方を採用
      base_yaw = (std::abs(local_rel_yaw) > std::abs(global_rel_yaw)) ?
        local_rel_yaw : global_rel_yaw;
    } else if (has_global_yaw) {
      base_yaw = global_rel_yaw;
    } else if (has_local_yaw) {
      base_yaw = local_rel_yaw;
    } else {
      base_yaw = normalize_angle(goal_yaw - ref_yaw);
    }

    // 3. /cmd_vel に基づく旋回先行リード角およびホロノミック移動ベクトルの統合
    double target_yaw = base_yaw;
    if (has_recent_cmd_vel) {
      const double lin_spd = std::hypot(cmd_vx, cmd_vy);
      const double rot_lead = cmd_wz * lead_sec;

      // 後方・大角度への旋回中 (|base_yaw| > 1.2 rad かつ |cmd_wz| > 0.12 rad/s) は
      // 実際のスピン方向 (時計回り: 負, 反時計回り: 正) に符号を完全一致させる
      if (std::abs(cmd_wz) > 0.12 && std::abs(base_yaw) > 1.2) {
        target_yaw = (cmd_wz >= 0.0) ? std::abs(base_yaw) : -std::abs(base_yaw);
      }

      // 旋回中 (|cmd_wz| > 0.10 rad/s) は旋回方向へ先行リード角を加算
      if (std::abs(cmd_wz) > 0.10) {
        if ((cmd_wz > 0.0 && target_yaw >= -0.15) || (cmd_wz < 0.0 && target_yaw <= 0.15)) {
          target_yaw += rot_lead;
        } else if (lin_spd < 0.10) {
          // その場旋回時は必ず旋回方向へ先行させる
          target_yaw = rot_lead + 0.5 * target_yaw;
        }
      }

      // ホロノミック移動 (横移動・斜め移動) 時は機体の実移動ベクトル方向もカバー
      if (lin_spd > 0.08) {
        const double vel_dir_yaw = normalize_angle(std::atan2(cmd_vy, cmd_vx) + rot_lead);
        if (std::abs(vel_dir_yaw) > std::abs(target_yaw)) {
          target_yaw = vel_dir_yaw;
        }
      }
    }

    const double target_pan = std::clamp(target_yaw, -max_pan, max_pan);
    publish_head_pan_velocity_step(target_pan);
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!msg) return;
    {
      std::lock_guard<std::mutex> lock(servo_mutex_);
      latest_cmd_vx_     = msg->linear.x;
      latest_cmd_vy_     = msg->linear.y;
      latest_cmd_wz_     = msg->angular.z;
      last_cmd_vel_time_ = get_clock()->now();
      has_cmd_vel_       = true;
    }

    const uint64_t nav_id = active_navigation_id_.load();
    if (nav_id == 0 || is_current_navigation_planning(nav_id)) return;

    bool has_path = false;
    std::vector<Point2D> path;
    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      has_path = has_path_;
      path     = path_;
    }
    if (!has_path) return;

    Point2D robot;
    double robot_yaw = 0.0;
    if (get_robot_pose(robot, robot_yaw)) {
      update_head_pan_along_path(path, robot, robot_yaw);
    }
  }

  void dwa_local_plan_callback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    const uint64_t nav_id = active_navigation_id_.load();
    if (nav_id == 0) return;
    if (is_current_navigation_planning(nav_id)) return;

    bool has_path = false;
    std::vector<Point2D> global_path;
    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      has_path            = has_path_;
      global_path         = path_;
      last_dwa_plan_time_ = get_clock()->now();
      has_dwa_plan_       = true;
    }
    if (!has_path) return;

    Point2D robot;
    double robot_yaw = 0.0;
    if (!get_robot_pose(robot, robot_yaw)) return;

    if (!msg || msg->poses.empty()) {
      update_head_pan_along_path(global_path, robot, robot_yaw);
      return;
    }

    std::vector<Point2D> local_pts;
    local_pts.reserve(msg->poses.size());
    for (const auto & ps : msg->poses) {
      local_pts.push_back({ps.pose.position.x, ps.pose.position.y});
    }

    update_head_pan_along_path(local_pts, robot, robot_yaw);
  }

  void goal_reached_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (!msg || !msg->data) return;

    const uint64_t nav_id = active_navigation_id_.load();
    if (nav_id == 0) return;
    if (is_current_navigation_planning(nav_id)) return;

    bool has_path = false;
    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      has_path = has_path_;
    }
    if (!has_path) return;

    RCLCPP_INFO(get_logger(), "Global goal reached (notified by local planner)");
    finish_navigation(nav_id, NavigationFinishReason::Success);
  }

  void request_start_servo_then_plan(
    uint64_t nav_id,
    const geometry_msgs::msg::PoseStamped & goal)
  {
    if (!is_active_navigation(nav_id)) return;

    if (!get_parameter("use_head_camera").as_bool()) {
      RCLCPP_INFO(get_logger(),
        "Head camera is disabled; starting navigation without head tilt-up");
      request_plan(nav_id, goal);
      return;
    }

    const double tilt = get_parameter("navigation_start_tilt").as_double();
    publish_head_trajectory(0.0, tilt, 0.5, true);
    RCLCPP_INFO(get_logger(),
      "Published head trajectory (pan=0.000, tilt=%.3f) via %s; starting navigation",
      tilt, get_parameter("head_trajectory_topic").as_string().c_str());
    request_plan(nav_id, goal);
  }

  void handle_start_servo_response(
    uint64_t nav_id,
    const geometry_msgs::msg::PoseStamped & goal,
    double tilt,
    rclcpp::Client<MoveServo>::SharedFuture future)
  {
    if (!claim_pending_start_servo(nav_id)) return;

    bool success = false;
    try {
      const auto response = future.get();
      success = response && response->success;
    } catch (const std::exception & ex) {
      RCLCPP_WARN(get_logger(),
        "MoveServo tilt %.3f response failed: %s; continuing navigation",
        tilt, ex.what());
    }

    if (!success) {
      RCLCPP_WARN(get_logger(),
        "MoveServo tilt %.3f did not report success; continuing navigation",
        tilt);
    } else {
      RCLCPP_INFO(get_logger(), "MoveServo tilt %.3f succeeded; starting navigation", tilt);
    }

    if (!is_active_navigation(nav_id)) return;
    request_plan(nav_id, goal);
  }

  void handle_start_servo_timeout(
    uint64_t nav_id,
    const geometry_msgs::msg::PoseStamped & goal)
  {
    if (!claim_pending_start_servo(nav_id)) return;

    RCLCPP_WARN(get_logger(),
      "MoveServo tilt-up timed out after %.3f s; continuing navigation",
      std::max(0.1, get_parameter("move_servo_timeout_sec").as_double()));

    if (!is_active_navigation(nav_id)) return;
    request_plan(nav_id, goal);
  }

  bool claim_pending_start_servo(uint64_t nav_id)
  {
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!start_servo_pending_ || pending_start_servo_nav_id_ != nav_id) {
      return false;
    }

    start_servo_pending_ = false;
    pending_start_servo_nav_id_ = 0;
    if (start_servo_timeout_timer_) {
      start_servo_timeout_timer_->cancel();
    }
    return true;
  }

  void cancel_pending_start_servo(uint64_t nav_id)
  {
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (nav_id == 0 || pending_start_servo_nav_id_ != nav_id) {
      return;
    }

    start_servo_pending_ = false;
    pending_start_servo_nav_id_ = 0;
    if (start_servo_timeout_timer_) {
      start_servo_timeout_timer_->cancel();
    }
  }

  void schedule_plan_retry(uint64_t nav_id, const geometry_msgs::msg::PoseStamped & goal)
  {
    const double cooldown = std::max(0.5, get_parameter("replan_cooldown").as_double());
    std::lock_guard<std::mutex> lock(retry_mutex_);
    if (plan_retry_timer_) {
      plan_retry_timer_->cancel();
    }
    plan_retry_timer_ = create_wall_timer(
      std::chrono::duration<double>(cooldown),
      [this, nav_id, goal]() {
        {
          std::lock_guard<std::mutex> lk(retry_mutex_);
          if (plan_retry_timer_) {
            plan_retry_timer_->cancel();
            plan_retry_timer_.reset();
          }
        }
        if (!is_active_navigation(nav_id)) return;
        {
          std::lock_guard<std::mutex> alock(action_mutex_);
          if (active_goal_handle_ && active_goal_handle_->is_canceling()) {
            finish_navigation(nav_id, NavigationFinishReason::Cancel);
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Retrying global plan...");
        request_plan(nav_id, goal);
      });
  }

  void cancel_plan_retry()
  {
    std::lock_guard<std::mutex> lock(retry_mutex_);
    if (plan_retry_timer_) {
      plan_retry_timer_->cancel();
      plan_retry_timer_.reset();
    }
  }

  void send_finish_servo(const std::string & reason)
  {
    if (!get_parameter("use_head_camera").as_bool()) {
      RCLCPP_INFO(get_logger(),
        "Head camera is disabled; skipping head tilt restore after %s",
        reason.c_str());
      return;
    }

    const double pan  = get_parameter("navigation_finish_pan").as_double();
    const double tilt = get_parameter("navigation_finish_tilt").as_double();
    // まず JTC 側のコマンド目標値を初期位置 (0.0, 0.0) にリセットして速度を 0 に停止
    publish_head_trajectory(pan, tilt, 0.2, true, 0.0, 0.0);

    if (get_parameter("recalibrate_pan_on_finish").as_bool()) {
      if (calibrate_pan_client_ &&
          calibrate_pan_client_->wait_for_service(std::chrono::milliseconds(500)))
      {
        RCLCPP_INFO(get_logger(),
          "Requesting Pan-axis recalibration via %s after %s...",
          get_parameter("calibrate_pan_service").as_string().c_str(),
          reason.c_str());
        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        auto future = calibrate_pan_client_->async_send_request(req);
        const double timeout_sec = std::max(
          2.0, get_parameter("calibrate_pan_timeout_sec").as_double());
        const auto status = future.wait_for(std::chrono::duration<double>(timeout_sec));
        if (status == std::future_status::ready) {
          const auto res = future.get();
          if (res && res->success) {
            RCLCPP_INFO(get_logger(),
              "Pan-axis recalibration succeeded: %s", res->message.c_str());
          } else {
            RCLCPP_WARN(get_logger(),
              "Pan-axis recalibration reported failure: %s",
              res ? res->message.c_str() : "null response");
          }
        } else {
          RCLCPP_WARN(get_logger(),
            "Pan-axis recalibration timed out after %.1f s", timeout_sec);
        }
      } else {
        RCLCPP_WARN(get_logger(),
          "Service %s is not available; falling back to trajectory restore",
          get_parameter("calibrate_pan_service").as_string().c_str());
      }
    }

    publish_head_trajectory(pan, tilt, 0.3, true, 0.0, 0.0);
    RCLCPP_INFO(get_logger(),
      "Published restore head trajectory (pan=%.3f, tilt=%.3f) after %s",
      pan, tilt, reason.c_str());
  }

  void finish_navigation(uint64_t nav_id, NavigationFinishReason reason)
  {
    uint64_t expected = nav_id;
    if (!active_navigation_id_.compare_exchange_strong(expected, 0)) {
      return;
    }

    cancel_pending_start_servo(nav_id);
    mark_planning_complete(nav_id);
    cancel_plan_retry();

    {
      std::lock_guard<std::mutex> lock(servo_mutex_);
      has_last_head_cmd_ = false;
    }

    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      path_.clear();
      path_frame_id_.clear();
      has_path_ = false;
      position_reached_ = false;
      has_dwa_plan_ = false;
    }

    publish_execute(false);

    std::shared_ptr<NavigateGoalHandle> goal_handle;
    {
      std::lock_guard<std::mutex> lock(action_mutex_);
      goal_handle = active_goal_handle_;
      active_goal_handle_.reset();
    }

    switch (reason) {
      case NavigationFinishReason::Success:
        RCLCPP_INFO(get_logger(), "Navigation succeeded");
        send_finish_servo("navigation success");
        if (goal_handle && goal_handle->is_active()) {
          goal_handle->succeed(std::make_shared<NavigateToPose::Result>());
        }
        break;
      case NavigationFinishReason::Fatal:
        RCLCPP_FATAL(get_logger(), "Navigation finished with fatal failure");
        send_finish_servo("navigation fatal");
        if (goal_handle && goal_handle->is_active()) {
          goal_handle->abort(std::make_shared<NavigateToPose::Result>());
        }
        break;
      case NavigationFinishReason::Cancel:
        RCLCPP_INFO(get_logger(), "Navigation cancelled");
        send_finish_servo("navigation cancel");
        if (goal_handle && goal_handle->is_canceling()) {
          goal_handle->canceled(std::make_shared<NavigateToPose::Result>());
        }
        break;
    }
  }

  bool is_current_navigation_planning(uint64_t nav_id)
  {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    return planning_in_progress_ && planning_nav_id_ == nav_id;
  }

  bool mark_planning_started(uint64_t nav_id)
  {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    if (planning_in_progress_ && planning_nav_id_ == nav_id) {
      return false;
    }
    planning_in_progress_ = true;
    planning_nav_id_ = nav_id;
    return true;
  }

  void mark_planning_complete(uint64_t nav_id)
  {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    if (planning_in_progress_ && planning_nav_id_ == nav_id) {
      planning_in_progress_ = false;
      planning_nav_id_ = 0;
    }
  }

  void request_plan(uint64_t nav_id, const geometry_msgs::msg::PoseStamped & goal)
  {
    if (!is_active_navigation(nav_id)) return;

    if (!mark_planning_started(nav_id)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "Plan request ignored: previous planning still in progress");
      return;
    }

    if (!plan_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(),
        "Service /compute_global_plan not available yet");
      mark_planning_complete(nav_id);
      finish_navigation(nav_id, NavigationFinishReason::Fatal);
      return;
    }

    publish_augmented_costmap_now();

    auto req = std::make_shared<nav_msgs::srv::GetPlan::Request>();
    req->goal = goal;

    try {
      plan_client_->async_send_request(
        req,
        [this, nav_id, goal](rclcpp::Client<nav_msgs::srv::GetPlan>::SharedFuture future) {
          nav_msgs::srv::GetPlan::Response::SharedPtr response;
          try {
            response = future.get();
          } catch (const std::exception & ex) {
            mark_planning_complete(nav_id);
            RCLCPP_FATAL(get_logger(), "Global planner request failed: %s", ex.what());
            finish_navigation(nav_id, NavigationFinishReason::Fatal);
            return;
          }

          mark_planning_complete(nav_id);

          if (!is_active_navigation(nav_id)) return;

          if (!response || response->plan.poses.empty()) {
            RCLCPP_WARN(get_logger(),
              "Global planner returned empty path; retrying in %.1f s",
              get_parameter("replan_cooldown").as_double());
            if (is_active_navigation(nav_id)) {
              schedule_plan_retry(nav_id, goal);
            }
            return;
          }

          nav_msgs::msg::Path global_path;
          global_path.header.stamp    = now();
          global_path.header.frame_id = response->plan.header.frame_id;
          std::vector<Point2D> initial_path;

          {
            std::lock_guard<std::mutex> lock(path_mutex_);
            path_.clear();
            path_.reserve(response->plan.poses.size());
            for (const auto & pose : response->plan.poses) {
              path_.push_back({pose.pose.position.x, pose.pose.position.y});
              global_path.poses.push_back(pose);
              global_path.poses.back().header = global_path.header;
            }
            path_frame_id_ = response->plan.header.frame_id;
            has_path_      = true;
            has_dwa_plan_  = false;
            initial_path   = path_;

            if (!global_path.poses.empty()) {
              global_path.poses.back().pose.orientation = goal.pose.orientation;
            }
          }

          current_plan_pub_->publish(global_path);
          publish_execute_for_navigation(nav_id, true);

          Point2D robot;
          double robot_yaw = 0.0;
          if (get_robot_pose(robot, robot_yaw)) {
            update_head_pan_along_path(initial_path, robot, robot_yaw);
          }

          RCLCPP_INFO(get_logger(), "Global path published: %zu poses",
            global_path.poses.size());
        });
    } catch (const std::exception & ex) {
      mark_planning_complete(nav_id);
      RCLCPP_FATAL(get_logger(), "Failed to send global planner request: %s", ex.what());
      finish_navigation(nav_id, NavigationFinishReason::Fatal);
    }
  }

  // Monitor path ahead for obstacles and trigger global replan if blocked
  void local_plan_callback()
  {
    const uint64_t nav_id = active_navigation_id_.load();
    if (nav_id == 0) return;
    if (is_current_navigation_planning(nav_id)) return;

    bool canceling = false;
    {
      std::lock_guard<std::mutex> alock(action_mutex_);
      canceling = active_goal_handle_ && active_goal_handle_->is_canceling();
    }
    if (canceling) {
      finish_navigation(nav_id, NavigationFinishReason::Cancel);
      return;
    }

    std::vector<Point2D> path;
    geometry_msgs::msg::PoseStamped stored_goal;
    bool has_path;
    bool position_reached;
    double goal_yaw;
    bool has_recent_dwa_plan = false;
    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      path             = path_;
      stored_goal      = stored_goal_;
      has_path         = has_path_;
      position_reached = position_reached_;
      goal_yaw         = goal_yaw_;
      if (has_dwa_plan_) {
        has_recent_dwa_plan = (get_clock()->now() - last_dwa_plan_time_).seconds() < 0.25;
      }
    }

    if (!has_path || path.empty()) return;

    Point2D robot;
    double robot_yaw = 0.0;
    if (!get_robot_pose(robot, robot_yaw)) return;

    const double goal_tol     = get_parameter("goal_tolerance").as_double();
    const double goal_yaw_tol = get_parameter("goal_yaw_tolerance").as_double();
    const double dist_to_goal = distance(robot, path.back());

    // Goal reached: yaw alignment phase
    if (position_reached) {
      double yaw_err = goal_yaw - robot_yaw;
      while (yaw_err >  M_PI) yaw_err -= 2.0 * M_PI;
      while (yaw_err < -M_PI) yaw_err += 2.0 * M_PI;
      if (std::abs(yaw_err) <= goal_yaw_tol) {
        RCLCPP_INFO(get_logger(), "Global goal reached (yaw_err=%.3f rad)", yaw_err);
        finish_navigation(nav_id, NavigationFinishReason::Success);
        return;
      }
      update_head_pan_along_path(path, robot, robot_yaw);
      // Still rotating toward goal yaw — keep executing without replanning
      publish_execute_for_navigation(nav_id, true);
      return;
    }

    // Goal reached: position phase
    if (dist_to_goal <= goal_tol) {
      {
        std::lock_guard<std::mutex> lock(path_mutex_);
        position_reached_ = true;
      }
      update_head_pan_along_path(path, robot, robot_yaw);
      publish_execute_for_navigation(nav_id, true);
      return;
    }

    // Check path points ahead for obstacles
    const size_t nearest_idx   = find_nearest_index(path, robot);
    if (!has_recent_dwa_plan) {
      update_head_pan_along_path(path, robot, robot_yaw);
    }
    const double check_horizon = get_parameter("path_check_horizon").as_double();
    const int    obs_threshold = get_parameter("path_obstacle_threshold").as_int();
    const bool   use_memory    = get_parameter("path_check_use_memory").as_bool();
    const double skip_radius   = get_parameter("path_check_skip_radius").as_double();
    const double skip_radius_sq = skip_radius * skip_radius;

    bool path_blocked = false;
    if (use_memory) {
      std::lock_guard<std::mutex> lock(memory_mutex_);
      if (memory_initialized_) {
        const double mox  = memory_info_.origin.position.x;
        const double moy  = memory_info_.origin.position.y;
        const double mres = memory_info_.resolution;
        const int    mw   = static_cast<int>(memory_info_.width);
        const int    mh   = static_cast<int>(memory_info_.height);

        double acc = 0.0;
        for (size_t i = nearest_idx; i < path.size(); ++i) {
          if (i > nearest_idx) acc += distance(path[i - 1], path[i]);
          if (acc > check_horizon) break;

          if (skip_radius_sq > 0.0) {
            double dx = path[i].x - robot.x, dy = path[i].y - robot.y;
            if (dx*dx + dy*dy < skip_radius_sq) continue;
          }

          const int mx = static_cast<int>((path[i].x - mox) / mres);
          const int my = static_cast<int>((path[i].y - moy) / mres);
          if (mx < 0 || mx >= mw || my < 0 || my >= mh) continue;

          if (static_cast<int>(memory_grid_[static_cast<size_t>(my * mw + mx)]) >= obs_threshold) {
            path_blocked = true;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
              "Path blocked by obstacle at (%.2f, %.2f), dist from robot: %.2f m",
              path[i].x, path[i].y, distance(path[i], robot));
            publish_blocked_marker(path[i].x, path[i].y);
            break;
          }
        }
      }
    } else {
      nav_msgs::msg::OccupancyGrid::SharedPtr costmap;
      {
        std::lock_guard<std::mutex> lock(costmap_mutex_);
        costmap = local_costmap_;
      }
      if (costmap) {
        const auto & info      = costmap->info;
        const std::string & cm_frame = costmap->header.frame_id;
        const double ox  = info.origin.position.x;
        const double oy  = info.origin.position.y;
        const double res = info.resolution;
        const int    cw  = static_cast<int>(info.width);
        const int    ch  = static_cast<int>(info.height);

        double tx = 0.0, ty = 0.0, cos_r = 1.0, sin_r = 0.0;
        bool tf_ok = true;
        const bool same_frame = (cm_frame.empty() || cm_frame == map_frame_);
        if (!same_frame) {
          try {
            const auto tf = tf_buffer_->lookupTransform(cm_frame, map_frame_, tf2::TimePointZero);
            tx    = tf.transform.translation.x;
            ty    = tf.transform.translation.y;
            const double yaw = yaw_from_quat(tf.transform.rotation);
            cos_r = std::cos(yaw);
            sin_r = std::sin(yaw);
          } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
              "path_check TF %s->%s: %s", map_frame_.c_str(), cm_frame.c_str(), ex.what());
            tf_ok = false;
          }
        }

        if (tf_ok) {
          double acc = 0.0;
          for (size_t i = nearest_idx; i < path.size(); ++i) {
            if (i > nearest_idx) acc += distance(path[i - 1], path[i]);
            if (acc > check_horizon) break;

            if (skip_radius_sq > 0.0) {
              double dx = path[i].x - robot.x, dy = path[i].y - robot.y;
              if (dx*dx + dy*dy < skip_radius_sq) continue;
            }

            const double cx = same_frame ? path[i].x : cos_r * path[i].x - sin_r * path[i].y + tx;
            const double cy = same_frame ? path[i].y : sin_r * path[i].x + cos_r * path[i].y + ty;
            const int gx = static_cast<int>((cx - ox) / res);
            const int gy = static_cast<int>((cy - oy) / res);
            if (gx < 0 || gx >= cw || gy < 0 || gy >= ch) continue;

            if (static_cast<int>(costmap->data[static_cast<size_t>(gy * cw + gx)]) >= obs_threshold) {
              path_blocked = true;
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "Path blocked by obstacle at (%.2f, %.2f), dist from robot: %.2f m",
                path[i].x, path[i].y, distance(path[i], robot));
              publish_blocked_marker(path[i].x, path[i].y);
              break;
            }
          }
        }
      }
    }

    if (path_blocked) {
      publish_execute_for_navigation(nav_id, false);
      const rclcpp::Time now_t = get_clock()->now();
      const double cooldown = get_parameter("replan_cooldown").as_double();
      if (!replan_initialized_ ||
          (now_t - last_replan_time_).seconds() >= cooldown)
      {
        last_replan_time_   = now_t;
        replan_initialized_ = true;
        request_plan(nav_id, stored_goal);
      }
      return;
    }

    publish_execute_for_navigation(nav_id, true);

    {
      std::lock_guard<std::mutex> alock(action_mutex_);
      if (active_goal_handle_ && active_goal_handle_->is_active()) {
        auto fb = std::make_shared<nav2_msgs::action::NavigateToPose::Feedback>();
        fb->current_pose.header.stamp    = now();
        fb->current_pose.header.frame_id = map_frame_;
        fb->current_pose.pose.position.x = robot.x;
        fb->current_pose.pose.position.y = robot.y;
        fb->distance_remaining = static_cast<float>(distance(robot, path.back()));
        fb->navigation_time    = now() - action_start_time_;
        active_goal_handle_->publish_feedback(fb);
      }
    }
  }

  bool get_robot_pose(Point2D & pose_out, double & yaw_out) const
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        map_frame_, robot_base_frame_, tf2::TimePointZero);
      pose_out.x = tf.transform.translation.x;
      pose_out.y = tf.transform.translation.y;
      yaw_out    = yaw_from_quat(tf.transform.rotation);
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), const_cast<rclcpp::Clock&>(*get_clock()), 2000,
        "TF lookup %s -> %s failed: %s",
        map_frame_.c_str(), robot_base_frame_.c_str(), ex.what());
      return false;
    }
  }

  size_t find_nearest_index(
    const std::vector<Point2D> & path,
    const Point2D & pose) const
  {
    size_t best = 0;
    double best_dist = std::numeric_limits<double>::max();
    for (size_t i = 0; i < path.size(); ++i) {
      const double d = distance(pose, path[i]);
      if (d < best_dist) { best_dist = d; best = i; }
    }
    return best;
  }

  void publish_execute(bool value)
  {
    std_msgs::msg::Bool msg;
    msg.data = value;
    execute_pub_->publish(msg);
  }

  void publish_execute_for_navigation(uint64_t nav_id, bool value)
  {
    if (is_active_navigation(nav_id)) {
      publish_execute(value);
    }
  }

  void publish_blocked_marker(double x, double y)
  {
    visualization_msgs::msg::Marker m;
    m.header.stamp    = now();
    m.header.frame_id = map_frame_;
    m.ns              = "path_blocked";
    m.id              = 0;
    m.type            = visualization_msgs::msg::Marker::SPHERE;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = x;
    m.pose.position.y = y;
    m.pose.position.z = 0.2;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.3;
    m.color.r = 1.0f; m.color.g = 0.0f; m.color.b = 0.0f; m.color.a = 1.0f;
    m.lifetime = rclcpp::Duration::from_seconds(2.0);
    blocked_marker_pub_->publish(m);
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr    costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr    map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr             local_plan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr             goal_reached_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr       cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr    joint_state_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr                current_plan_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr                execute_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr       augmented_costmap_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr    blocked_marker_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr head_trajectory_pub_;
  rclcpp::Client<nav_msgs::srv::GetPlan>::SharedPtr                plan_client_;
  rclcpp::Client<MoveServo>::SharedPtr                             move_servo_client_;
  rclcpp::CallbackGroup::SharedPtr                                 calib_cb_group_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr                calibrate_pan_client_;
  rclcpp::TimerBase::SharedPtr                                     local_plan_timer_;
  rclcpp::TimerBase::SharedPtr                                     decay_timer_;
  rclcpp::TimerBase::SharedPtr                                     start_servo_timeout_timer_;
  std::unique_ptr<tf2_ros::Buffer>                                 tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener>                      tf_listener_;

  std::mutex path_mutex_;
  std::vector<Point2D>            path_;
  geometry_msgs::msg::PoseStamped stored_goal_;
  std::string                     path_frame_id_;
  bool                            has_path_{false};
  double                          goal_yaw_{0.0};
  bool                            position_reached_{false};
  bool                            has_dwa_plan_{false};
  rclcpp::Time                    last_dwa_plan_time_;

  std::mutex costmap_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr local_costmap_;

  std::mutex memory_mutex_;
  nav_msgs::msg::MapMetaData memory_info_;
  std::vector<int8_t>        memory_grid_;
  bool                       memory_initialized_{false};

  std::mutex planning_mutex_;
  bool       planning_in_progress_{false};
  uint64_t   planning_nav_id_{0};
  rclcpp::Time      last_replan_time_;
  bool              replan_initialized_{false};

  std::mutex servo_mutex_;
  bool       start_servo_pending_{false};
  uint64_t   pending_start_servo_nav_id_{0};
  bool       has_last_head_cmd_{false};
  double     last_cmd_pan_{0.0};
  double     last_cmd_tilt_{0.0};
  double     last_cmd_pan_vel_{0.0};
  bool       has_head_joint_state_{false};
  double     current_head_pan_{0.0};
  double     current_head_tilt_{0.0};
  bool       has_cmd_vel_{false};
  double     latest_cmd_vx_{0.0};
  double     latest_cmd_vy_{0.0};
  double     latest_cmd_wz_{0.0};
  rclcpp::Time last_cmd_vel_time_;

  std::mutex retry_mutex_;
  rclcpp::TimerBase::SharedPtr plan_retry_timer_;

  std::atomic<uint64_t> next_navigation_id_{0};
  std::atomic<uint64_t> active_navigation_id_{0};

  std::string map_frame_;
  std::string robot_base_frame_;

  rclcpp_action::Server<NavigateToPose>::SharedPtr  action_server_;
  std::shared_ptr<NavigateGoalHandle>               active_goal_handle_;
  std::mutex   action_mutex_;
  rclcpp::Time action_start_time_;
};

}  // namespace erasers_g1_machida_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<erasers_g1_machida_navigation::NavigationManager>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
