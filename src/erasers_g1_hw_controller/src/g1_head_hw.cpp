#include "erasers_g1_hw_controller/g1_head_hw.hpp"

#include <cmath>
#include <limits>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace erasers_g1_hw_controller
{

hardware_interface::CallbackReturn G1HeadHW::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  hw_states_.assign(info_.joints.size(), 0.0);
  hw_vel_states_.assign(info_.joints.size(), 0.0);
  hw_commands_.assign(info_.joints.size(), 0.0);
  hw_vel_commands_.assign(info_.joints.size(), 0.0);
  last_sent_commands_.assign(info_.joints.size(), 0.0);
  last_sent_vel_commands_.assign(info_.joints.size(), 0.0);

  for (const auto & joint : info_.joints) {
    feedback_map_[joint.name] = 0.0;
    feedback_vel_map_[joint.name] = 0.0;
  }

  node_ = std::make_shared<rclcpp::Node>("g1_head_hw_node");
  joint_command_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
    "/head_joints_control", rclcpp::QoS(10).reliable());
  joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    std::bind(&G1HeadHW::jointStateCallback, this, std::placeholders::_1));

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> G1HeadHW::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> result;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    result.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_[i]);
    result.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_vel_states_[i]);
  }
  return result;
}

std::vector<hardware_interface::CommandInterface> G1HeadHW::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> result;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    result.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]);
    result.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_vel_commands_[i]);
  }
  return result;
}

hardware_interface::CallbackReturn G1HeadHW::on_activate(
  const rclcpp_lifecycle::State &)
{
  rclcpp::spin_some(node_);
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const auto it = feedback_map_.find(info_.joints[i].name);
    if (it != feedback_map_.end() && std::isfinite(it->second)) {
      hw_states_[i] = it->second;
    }
    const auto vit = feedback_vel_map_.find(info_.joints[i].name);
    if (vit != feedback_vel_map_.end() && std::isfinite(vit->second)) {
      hw_vel_states_[i] = vit->second;
    }
    hw_commands_[i] = hw_states_[i];
    hw_vel_commands_[i] = 0.0;
    last_sent_commands_[i] = hw_states_[i];
    last_sent_vel_commands_[i] = 0.0;
  }
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn G1HeadHW::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type G1HeadHW::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  rclcpp::spin_some(node_);
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const auto it = feedback_map_.find(info_.joints[i].name);
    if (it != feedback_map_.end() && std::isfinite(it->second)) {
      hw_states_[i] = it->second;
    }
    const auto vit = feedback_vel_map_.find(info_.joints[i].name);
    if (vit != feedback_vel_map_.end() && std::isfinite(vit->second)) {
      hw_vel_states_[i] = vit->second;
    }
    if (!active_) {
      hw_commands_[i] = hw_states_[i];
      hw_vel_commands_[i] = 0.0;
      last_sent_commands_[i] = hw_states_[i];
      last_sent_vel_commands_[i] = 0.0;
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type G1HeadHW::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) {
    return hardware_interface::return_type::OK;
  }

  bool changed = false;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    if (!std::isfinite(hw_commands_[i]) || !std::isfinite(hw_vel_commands_[i])) {
      return hardware_interface::return_type::OK;
    }
    if (!std::isfinite(last_sent_commands_[i]) ||
      std::abs(hw_commands_[i] - last_sent_commands_[i]) > 1e-3 ||
      !std::isfinite(last_sent_vel_commands_[i]) ||
      std::abs(hw_vel_commands_[i] - last_sent_vel_commands_[i]) > 1e-3 ||
      std::abs(hw_vel_commands_[i]) > 1e-3)
    {
      changed = true;
    }
    if (feedback_received_ && std::abs(hw_commands_[i] - hw_states_[i]) > 0.02)
    {
      changed = true;
    }
  }

  if (!changed) {
    return hardware_interface::return_type::OK;
  }

  const auto now = Clock::now();
  if (last_send_time_ != Clock::time_point{} &&
    now - last_send_time_ < std::chrono::milliseconds(50))
  {
    return hardware_interface::return_type::OK;
  }

  sensor_msgs::msg::JointState message;
  message.header.stamp = node_->now();
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    message.name.push_back(info_.joints[i].name);
    message.position.push_back(hw_commands_[i]);
    message.velocity.push_back(hw_vel_commands_[i]);
    last_sent_commands_[i] = hw_commands_[i];
    last_sent_vel_commands_[i] = hw_vel_commands_[i];
  }
  joint_command_pub_->publish(message);
  last_send_time_ = now;
  return hardware_interface::return_type::OK;
}

void G1HeadHW::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr message)
{
  const std::size_t count = std::min(message->name.size(), message->position.size());
  bool updated = false;
  for (std::size_t i = 0; i < count; ++i) {
    const auto it = feedback_map_.find(message->name[i]);
    if (it != feedback_map_.end() && std::isfinite(message->position[i])) {
      it->second = message->position[i];
      if (i < message->velocity.size() && std::isfinite(message->velocity[i])) {
        feedback_vel_map_[message->name[i]] = message->velocity[i];
      }
      updated = true;
    }
  }
  if (updated && !feedback_received_) {
    feedback_received_ = true;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
      hw_states_[i] = feedback_map_[info_.joints[i].name];
      hw_vel_states_[i] = feedback_vel_map_[info_.joints[i].name];
      hw_commands_[i] = hw_states_[i];
      hw_vel_commands_[i] = 0.0;
      last_sent_commands_[i] = hw_states_[i];
      last_sent_vel_commands_[i] = 0.0;
    }
  }
}

}  // namespace erasers_g1_hw_controller

PLUGINLIB_EXPORT_CLASS(
  erasers_g1_hw_controller::G1HeadHW, hardware_interface::SystemInterface)
