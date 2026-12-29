// Copyright (c) 2026 BrainCo
// SPDX-License-Identifier: Apache-2.0
#include "revo3_driver/touch_summary_broadcaster.hpp"

#include <algorithm>
#include <limits>
#include <set>
#include <stdexcept>

#include "pluginlib/class_list_macros.hpp"

namespace revo3_driver
{
using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;

CallbackReturn TouchSummaryBroadcaster::on_init()
{
  auto_declare<std::vector<std::string>>("joints", {});
  auto_declare<std::vector<std::string>>(
    "interfaces", {"sample_state", "force_z", "sensor_fault_code", "frame_sequence"});
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
TouchSummaryBroadcaster::command_interface_configuration() const
{
  return {interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration
TouchSummaryBroadcaster::state_interface_configuration() const
{
  return {interface_configuration_type::INDIVIDUAL, state_names_};
}

CallbackReturn TouchSummaryBroadcaster::on_configure(const rclcpp_lifecycle::State &)
{
  try
  {
    resources_ = get_node()->get_parameter("joints").as_string_array();
    interfaces_ = get_node()->get_parameter("interfaces").as_string_array();
    const auto valid = [](const auto & names) {
        return !names.empty() &&
               std::none_of(names.begin(), names.end(), [](const auto & s) {return s.empty();}) &&
               std::set<std::string>(names.begin(), names.end()).size() == names.size();
      };
    if (!valid(resources_) || !valid(interfaces_))
    {
      throw std::invalid_argument("joints and interfaces must contain unique, nonempty names");
    }
    state_names_.clear();
    state_indices_.clear();
    for (const auto & resource : resources_)
    {
      for (const auto & interface : interfaces_)
      {
        state_names_.push_back(resource + "/" + interface);
      }
    }

    // The private topic preserves /<hand>/revo3_touch_summary/dynamic_joint_states.
    // All message storage is allocated here, outside the controller update loop.
    publisher_ = get_node()->create_publisher<Message>(
      "~/dynamic_joint_states", rclcpp::SystemDefaultsQoS());
    realtime_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<Message>>(publisher_);
    auto & msg = realtime_publisher_->msg_;
    msg.joint_names = resources_;
    msg.interface_values.resize(resources_.size());
    for (auto & values : msg.interface_values)
    {
      values.interface_names = interfaces_;
      values.values.assign(interfaces_.size(), std::numeric_limits<double>::quiet_NaN());
    }
  }
  catch (const std::exception & error)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Touch summary configuration failed: %s", error.what());
    realtime_publisher_.reset();
    publisher_.reset();
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn TouchSummaryBroadcaster::on_activate(const rclcpp_lifecycle::State &)
{
  state_indices_.clear();
  // ResourceManager may loan interfaces in a different order. Bind by full name,
  // never by slot position, so module IDs and values cannot become misaligned.
  for (const auto & name : state_names_)
  {
    const auto found = std::find_if(
      state_interfaces_.begin(), state_interfaces_.end(),
      [&name](const auto & state) {return state.get_name() == name;});
    if (found == state_interfaces_.end())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Missing touch state interface: %s", name.c_str());
      state_indices_.clear();
      return CallbackReturn::ERROR;
    }
    state_indices_.push_back(static_cast<std::size_t>(found - state_interfaces_.begin()));
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type TouchSummaryBroadcaster::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!realtime_publisher_ || state_indices_.size() != state_names_.size())
  {
    return controller_interface::return_type::ERROR;
  }
  if (realtime_publisher_->trylock())
  {
    auto & msg = realtime_publisher_->msg_;
    msg.header.stamp = time;
    std::size_t index = 0;
    for (auto & resource : msg.interface_values)
    {
      for (double & value : resource.values)
      {
        // Preserve NaN for absent/invalid touch modules; no invented zero values.
        value = state_interfaces_[state_indices_[index++]].get_value();
      }
    }
    // DDS publication happens on the realtime publisher's own thread.
    realtime_publisher_->unlockAndPublish();
  }
  return controller_interface::return_type::OK;
}

CallbackReturn TouchSummaryBroadcaster::on_cleanup(const rclcpp_lifecycle::State &)
{
  realtime_publisher_.reset();
  publisher_.reset();
  state_indices_.clear();
  state_names_.clear();
  return CallbackReturn::SUCCESS;
}
}  // namespace revo3_driver

PLUGINLIB_EXPORT_CLASS(
  revo3_driver::TouchSummaryBroadcaster, controller_interface::ControllerInterface)
