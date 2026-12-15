#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace erasers_g1_hw_controller
{

class G1HeadHW : public hardware_interface::SystemInterface
{
public:
  RCLCPP_UNIQUE_PTR_DEFINITIONS(G1HeadHW)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Clock = std::chrono::steady_clock;

  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr message);

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

  bool active_{false};
  bool feedback_received_{false};
  Clock::time_point last_send_time_{};
  std::vector<double> hw_commands_;
  std::vector<double> hw_vel_commands_;
  std::vector<double> hw_states_;
  std::vector<double> hw_vel_states_;
  std::vector<double> last_sent_commands_;
  std::vector<double> last_sent_vel_commands_;
  std::map<std::string, double> feedback_map_;
  std::map<std::string, double> feedback_vel_map_;
};

}  // namespace erasers_g1_hw_controller
