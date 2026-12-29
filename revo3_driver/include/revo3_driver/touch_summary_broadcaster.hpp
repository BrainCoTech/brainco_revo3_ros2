// Copyright (c) 2026 BrainCo
// SPDX-License-Identifier: Apache-2.0
#ifndef REVO3_DRIVER__TOUCH_SUMMARY_BROADCASTER_HPP_
#define REVO3_DRIVER__TOUCH_SUMMARY_BROADCASTER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace revo3_driver
{
// Read-only touch summary. Unlike JointStateBroadcaster, this plugin never
// creates a sensor_msgs/JointState publisher for non-joint sensor resources.
class TouchSummaryBroadcaster : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  using Message = control_msgs::msg::DynamicJointState;
  std::vector<std::string> resources_;
  std::vector<std::string> interfaces_;
  std::vector<std::string> state_names_;
  std::vector<std::size_t> state_indices_;
  std::shared_ptr<rclcpp::Publisher<Message>> publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Message>> realtime_publisher_;
};
}  // namespace revo3_driver
#endif
