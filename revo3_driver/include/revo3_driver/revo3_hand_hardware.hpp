// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "revo3_driver/msg/hand_vision_state.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "revo3_driver/revo3_hand_api.hpp"
#include "revo3_driver/logger_macros.hpp"
#include "revo3_driver/revo3_touch_pipeline.hpp"

namespace revo3_driver
{

/// ROS2 ros2_control SystemInterface for the Revo3 21-DoF dexterous hand.
///
/// The hardware class owns the SDK connection and a single active-state I/O
/// worker. Touch layout discovery, scalar projection, frame handoff, and ROS
/// publication are delegated to Revo3TouchPipeline.
class Revo3HandHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Revo3HandHardware)

  ~Revo3HandHardware() override;

  auto on_init(const hardware_interface::HardwareInfo & info)
    -> hardware_interface::CallbackReturn override;
  auto on_configure(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_cleanup(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_activate(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_deactivate(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_shutdown(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;
  auto on_error(const rclcpp_lifecycle::State & previous_state)
    -> hardware_interface::CallbackReturn override;

  auto export_state_interfaces()
    -> std::vector<hardware_interface::StateInterface> override;
  auto export_command_interfaces()
    -> std::vector<hardware_interface::CommandInterface> override;

  auto prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces)
    -> hardware_interface::return_type override;
  auto perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces)
    -> hardware_interface::return_type override;

  auto read(const rclcpp::Time & time, const rclcpp::Duration & period)
    -> hardware_interface::return_type override;
  auto write(const rclcpp::Time & time, const rclcpp::Duration & period)
    -> hardware_interface::return_type override;

private:
  logging::RepeatedErrorLog cycle_errors_;
  enum class MotorCommandMode : std::uint8_t
  {
    kNone,
    kPosition,
    kMit,
  };

  class IoRuntime;

  auto parse_driver_config(const hardware_interface::HardwareInfo & info)
    -> hardware_interface::CallbackReturn;
  auto check_health_state(const char * context) -> bool;
  auto clamp_position_command(std::size_t index, double position_deg) -> double;
  auto start_io_worker() -> bool;
  auto stop_io_worker() -> void;

  std::unique_ptr<Revo3Api> api_;
  // Lifecycle-only notification consumed by the shared left/right vision node.
  revo3_driver::msg::HandVisionState vision_state_{};
  rclcpp::Node::SharedPtr vision_state_node_;
  rclcpp::Publisher<revo3_driver::msg::HandVisionState>::SharedPtr vision_active_publisher_;
  Revo3Api::DriverConfig driver_config_;

  HandSide expected_hand_side_{HandSide::kUnknown};
  // One ROS-to-SDK direction for the four non-thumb MPR joints on this hand.
  double mpr_joint_sign_{-1.0};
  bool require_command_limits_{true};
  std::optional<Revo3Api::CommandLimitsData> command_limits_;
  double max_command_velocity_rpm_{0.0};
  bool clamp_velocity_commands_{false};
  bool fail_on_runtime_health_fault_{true};
  double motor_io_rate_hz_{200.0};
  // Warn once when state acquisition exceeds this many expected periods. The
  // interval is diagnostic only; SDK errors and health decide lifecycle failure.
  std::uint64_t motor_state_timeout_ns_{100000000ULL};
  bool motor_state_stale_reported_{false};
  std::atomic<MotorCommandMode> prepared_command_mode_{MotorCommandMode::kNone};
  std::atomic<bool> command_mode_switch_prepared_{false};

  std::vector<std::string> joint_names_;  // SDK order, size == kJointCount

  std::array<double, kJointCount> hw_cmd_positions_{};   // rad
  std::array<double, kJointCount> hw_cmd_velocities_{};  // rad/s
  // ROS interface name is "effort"; the SDK value is feed-forward current in mA.
  std::array<double, kJointCount> hw_cmd_feedforward_currents_ma_{};
  std::array<double, kJointCount> hw_cmd_kp_{};
  std::array<double, kJointCount> hw_cmd_kd_{};
  // Warn once per excursion beyond the command limit tolerance. These flags
  // do not change the device command limits.
  std::array<bool, kJointCount> position_limit_warning_active_{};
  std::array<bool, kJointCount> velocity_limit_warning_active_{};

  std::array<double, kJointCount> hw_state_positions_{};     // rad
  std::array<double, kJointCount> hw_state_velocities_{};    // rad/s
  std::array<double, kJointCount> hw_state_currents_{};      // A
  std::array<double, kJointCount> hw_state_motor_states_{};  // raw SDK state

  // Destruction order is IoRuntime, touch pipeline, then API. The active I/O
  // worker therefore releases its borrowed objects before either owner dies.
  bool log_io_stats_{false};
  Revo3TouchPipeline::Config touch_config_{};
  Revo3TouchPipeline touch_pipeline_;
  std::unique_ptr<IoRuntime> io_runtime_;
};

}  // namespace revo3_driver
