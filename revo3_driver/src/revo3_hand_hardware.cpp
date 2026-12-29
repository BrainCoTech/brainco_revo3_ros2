// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0

#include "revo3_driver/revo3_hand_hardware.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "revo3_driver/latest_value_buffer.hpp"
#include "io_schedule.hpp"
#include "touch_acquisition.hpp"
#include "revo3_driver/logger_macros.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

// Unit conversion constants
namespace
{
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kRpmToRadS = 2.0 * M_PI / 60.0;
constexpr double kRadSToRpm = 60.0 / (2.0 * M_PI);
constexpr double kMilliampToAmp = 1.0 / 1000.0;
// SDK order: little/ring/middle/index MPR are motor indices 0/4/8/12.
constexpr bool is_mpr_index(std::size_t index)
{
  return index < 16 && index % 4 == 0;
}
constexpr double joint_sign(std::size_t index, double mpr_joint_sign)
{
  return is_mpr_index(index) ? mpr_joint_sign : 1.0;
}
static_assert(joint_sign(0, -1.0) == -1.0 && joint_sign(4, -1.0) == -1.0 &&
  joint_sign(8, -1.0) == -1.0 && joint_sign(12, -1.0) == -1.0 &&
  joint_sign(16, -1.0) == 1.0, "Only non-thumb MPR joints use mpr_joint_sign");
// Position commands are saturated to device limits in write(); invalid non-position
// MIT channels remain hard failures with their own unit-specific tolerances.
// Diagnostic tolerance only: never expands the device position command range.
constexpr double kPositionLimitToleranceDeg = 0.2;
constexpr double kSpeedLimitToleranceRpm = 1.0e-3;
constexpr double kCurrentLimitToleranceMa = 1.0e-3;
constexpr std::uint64_t kMotorStateWarningCycles{20};
// Firmware motor status is a bit field. Bits 0-5 are electrical/thermal/
// calibration faults. Bit 8 (stall) is a non-blocking status.
// Calibration-active (bit 9), running (bit 11), and reserved bits are not faults.
constexpr std::uint16_t kMotorFaultMask{0x003FU};
constexpr std::uint16_t kMotorStallBit{0x0100U};
constexpr std::uint16_t kMotorRunningBit{0x0800U};
constexpr double kHealthSampleRateHz{1.0};
// The compiled ROS joint ordering supports this SDK layout, independent of touch options.
constexpr const char * kSupportedJointLayoutId = "Revo3Ultra21";
}  // namespace

namespace revo3_driver
{

// ── Helpers ──────────────────────────────────────────────────────────────────

namespace
{
/// Parse a string parameter from HardwareInfo, returning default_val if absent.
std::string get_param(
  const hardware_interface::HardwareInfo & info,
  const std::string & key,
  const std::string & default_val = "")
{
  auto it = info.hardware_parameters.find(key);
  return (it != info.hardware_parameters.end()) ? it->second : default_val;
}

std::string to_lower(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char character) {return static_cast<char>(std::tolower(character));});
  return value;
}

Revo3LogLevel parse_log_level(const std::string & s)
{
  const auto sl = to_lower(s);
  if (sl == "trace")  return Revo3LogLevel::kTrace;
  if (sl == "debug")  return Revo3LogLevel::kDebug;
  if (sl == "warn")   return Revo3LogLevel::kWarn;
  if (sl == "error")  return Revo3LogLevel::kError;
  return Revo3LogLevel::kInfo;
}

Revo3Protocol parse_protocol(const std::string & s)
{
  const auto value = to_lower(s);
  if (value == "auto") return Revo3Protocol::kAuto;
  if (value == "modbus" || value == "rs485") return Revo3Protocol::kModbus;
  if (value == "canfd" || value == "can_fd") return Revo3Protocol::kCanFd;
  throw std::invalid_argument("protocol must be auto, modbus, or canfd");
}

const char * protocol_to_string(Revo3Protocol protocol)
{
  switch (protocol)
  {
    case Revo3Protocol::kAuto: return "auto";
    case Revo3Protocol::kModbus: return "modbus";
    case Revo3Protocol::kCanFd: return "canfd";
  }
  return "unknown";
}

bool parse_bool(const std::string & value, const std::string & key)
{
  const auto normalized = to_lower(value);
  if (normalized == "true" || normalized == "1" || normalized == "yes") return true;
  if (normalized == "false" || normalized == "0" || normalized == "no") return false;
  throw std::invalid_argument(key + " must be true or false");
}

std::string trim(std::string value)
{
  const auto not_space = [](unsigned char character) {return !std::isspace(character);};
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
  value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());
  return value;
}


HandSide parse_hand_side(const std::string & value)
{
  const auto normalized = to_lower(trim(value));
  if (normalized == "left") return HandSide::kLeft;
  if (normalized == "right") return HandSide::kRight;
  throw std::invalid_argument("expected_hand_side must be left or right");
}

const char * hand_side_to_string(HandSide side)
{
  switch (side)
  {
    case HandSide::kLeft: return "left";
    case HandSide::kRight: return "right";
    case HandSide::kUnknown: return "unknown";
  }
  return "unknown";
}

const char * safety_state_to_string(SafetyState state)
{
  switch (state)
  {
    case SafetyState::kOperational: return "operational";
    case SafetyState::kRecoveryRequired: return "recovery_required";
    case SafetyState::kFaulted: return "faulted";
    case SafetyState::kUnknown: return "unknown";
  }
  return "invalid";
}

double effective_current_limit(
  const Revo3Api::CommandLimitsData & limits, std::size_t index)
{
  double result = std::numeric_limits<double>::infinity();
  const auto include_positive = [&result](float value)
    {
      if (std::isfinite(value) && value > 0.0F)
      {
        result = std::min(result, static_cast<double>(value));
      }
    };
  include_positive(limits.joint_protect_current_ma[index]);
  return result;
}

constexpr std::uint16_t motor_fault_bits(std::uint16_t motor_status)
{
  return static_cast<std::uint16_t>(motor_status & kMotorFaultMask);
}
static_assert(motor_fault_bits(0x0800U) == 0U, "Running is not a motor fault");
static_assert(motor_fault_bits(0x0100U) == 0U, "Stall alone is not a blocking fault");
static_assert(motor_fault_bits(0x0900U) == 0U, "Running with stall is not a blocking fault");
static_assert(motor_fault_bits(0x093FU) == 0x003FU, "Stall must not mask other faults");

std::string motor_fault_flags(std::uint16_t status)
{
  const auto faults = motor_fault_bits(status);
  std::string result;
  for (unsigned bit = 0; bit < 16; ++bit)
  {
    if ((faults & (1U << bit)) == 0U) {continue;}
    if (!result.empty()) {result += '|';}
    // Individual names for bits 0-5 are not defined in the repository.
    result += "bit" + std::to_string(bit);
  }
  return result.empty() ? "none" : result;
}

std::size_t count_motor_faults(const Revo3Api::HealthData & health)
{
  return static_cast<std::size_t>(std::count_if(
      health.motor_fault_codes.begin(), health.motor_fault_codes.end(),
      [](std::uint16_t status) {return motor_fault_bits(status) != 0U;}));
}

bool has_running_only_motor_status(const Revo3Api::HealthData & health)
{
  return std::any_of(
    health.motor_fault_codes.begin(), health.motor_fault_codes.end(),
    [](std::uint16_t status) {return status == kMotorRunningBit;}) &&
    std::all_of(
    health.motor_fault_codes.begin(), health.motor_fault_codes.end(),
    [](std::uint16_t status) {return status == 0U || status == kMotorRunningBit;});
}


bool valid_device_limits(const Revo3Api::CommandLimitsData & limits)
{
  for (std::size_t index = 0; index < kJointCount; ++index)
  {
    if (!std::isfinite(limits.min_position_deg[index]) ||
      !std::isfinite(limits.max_position_deg[index]) ||
      limits.min_position_deg[index] > limits.max_position_deg[index] ||
      !std::isfinite(effective_current_limit(limits, index)))
    {
      return false;
    }
  }
  return true;
}


}  // namespace

// ── Active-state SDK owner ───────────────────────────────────────────────────

/// Owns every SDK transport call while the hardware is active. ros2_control's
/// read/write callbacks exchange fixed-size snapshots with this worker and never
/// wait for a motor or touch transaction.
class Revo3HandHardware::IoRuntime
{
public:
  struct MotorCommand
  {
    Revo3Api::MitCommand values{};
  };

  struct MotorSample
  {
    std::array<float, kJointCount> positions{};
    std::array<float, kJointCount> velocities{};
    std::array<float, kJointCount> currents{};
    std::array<std::uint16_t, kJointCount> operating_states{};
    std::uint64_t received_at_ns{0};
  };

  ~IoRuntime()
  {
    stop();
  }

  auto configure(
    Revo3Api & api, Revo3TouchPipeline & touch_pipeline, std::uint8_t slave_id,
    double motor_rate_hz, const Revo3TouchPipeline::Config & touch_config, bool log_io_stats,
    const std::string & hand_side, bool fail_on_runtime_health_fault) -> void
  {
    stop();
    api_ = &api;
    touch_pipeline_ = &touch_pipeline;
    slave_id_ = slave_id;
    motor_rate_hz_ = motor_rate_hz;
    touch_available_ = touch_pipeline.available();
    service_namespace_ = "/revo3_" + hand_side;
    touch_rate_hz_ = touch_config.publish_rate_hz;
    log_io_stats_ = log_io_stats;
    fail_on_runtime_health_fault_ = fail_on_runtime_health_fault;
    command_buffer_.reset(MotorCommand{});
    motor_buffer_.reset(MotorSample{});
    command_mode_.store(MotorCommandMode::kNone, std::memory_order_relaxed);
    command_path_healthy_.store(true, std::memory_order_relaxed);
  }

  auto reset() -> void
  {
    stop();
    command_buffer_.reset(MotorCommand{});
    motor_buffer_.reset(MotorSample{});
    api_ = nullptr;
    touch_pipeline_ = nullptr;
    slave_id_ = 0;
    command_mode_.store(MotorCommandMode::kNone, std::memory_order_relaxed);
    command_path_healthy_.store(true, std::memory_order_relaxed);
  }

  auto seed_motor_state(const Revo3Api::MotorStatus & status) -> void
  {
    motor_buffer_.publish(make_motor_sample(status));
  }

  auto clear_command() -> void
  {
    command_buffer_.reset(MotorCommand{});
    command_path_healthy_.store(true, std::memory_order_release);
  }

  auto submit_command(MotorCommand command) -> void
  {
    command_buffer_.publish(std::move(command));
  }

  auto set_command_mode(MotorCommandMode mode) -> void
  {
    command_mode_.store(mode, std::memory_order_release);
  }

  [[nodiscard]] auto read_motor_state(MotorSample & sample) -> bool
  {
    (void)motor_buffer_.read_latest(sample);
    return sample.received_at_ns != 0;
  }

  [[nodiscard]] auto command_path_healthy() const -> bool
  {
    return command_path_healthy_.load(std::memory_order_acquire);
  }

  auto record_sdk_failure(const char * operation) -> void
  {
    const auto error = api_->last_sdk_error();
    if (!error)
    {
      return;
    }
    const bool requires_lifecycle_recovery =
      error->recovery_requirement == RecoveryRequirement::kReconnect ||
      error->recovery_requirement == RecoveryRequirement::kOperatorAction ||
      error->code == SdkErrorCode::kDeviceFault;
    if (requires_lifecycle_recovery &&
      command_path_healthy_.exchange(false, std::memory_order_acq_rel))
    {
      REVO3_LOG_ERROR(
        "I/O worker %s requires lifecycle recovery: SDK code=%u recovery=%u message=%s",
        operation, static_cast<unsigned>(error->code),
        static_cast<unsigned>(error->recovery_requirement), error->message.c_str());
    }
  }

  [[nodiscard]] auto is_running() const -> bool
  {
    return running_.load(std::memory_order_acquire);
  }

  [[nodiscard]] auto start() -> bool
  {
    if (worker_.joinable())
    {
      if (is_running())
      {
        return true;
      }
      worker_.join();
    }
    if (!api_ || !touch_pipeline_ || !api_->is_open())
    {
      return false;
    }

    stop_requested_.store(false, std::memory_order_relaxed);
    running_.store(true, std::memory_order_release);
    try
    {
      if (touch_available_)
      {
        tare_node_ = std::make_shared<rclcpp::Node>(
          "touch_control", service_namespace_, rclcpp::NodeOptions().use_global_arguments(false));
        tare_service_ = tare_node_->create_service<std_srvs::srv::Trigger>(
          "touch/tare",
          [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response)
          {
            // This callback runs exclusively in the SDK I/O worker.
            if (stop_requested_.load(std::memory_order_acquire) || !command_path_healthy())
            {
              response->success = false;
              response->message = "Hardware stopping or requires lifecycle recovery";
              return;
            }
            response->success = api_->tare_touch(slave_id_);
            response->message = response->success ?
              "SDK tare call succeeded; completion is not verified" :
              "SDK tare call failed";
            if (!response->success) record_sdk_failure("touch tare");
          });
        tare_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        tare_executor_->add_node(tare_node_);
      }
      worker_ = std::thread(
        [this]()
        {
          try
          {
            run();
          }
          catch (const std::exception & error)
          {
            REVO3_LOG_ERROR("Revo3 I/O worker stopped by exception: %s", error.what());
            command_path_healthy_.store(false, std::memory_order_release);
            running_.store(false, std::memory_order_release);
          }
          catch (...)
          {
            REVO3_LOG_ERROR("Revo3 I/O worker stopped by an unknown exception");
            command_path_healthy_.store(false, std::memory_order_release);
            running_.store(false, std::memory_order_release);
          }
        });
    }
    catch (...)
    {
      stop_requested_.store(true, std::memory_order_release);
      running_.store(false, std::memory_order_release);
      tare_executor_.reset();
      tare_service_.reset();
      tare_node_.reset();
      throw;
    }
    return true;
  }

  auto stop() -> void
  {
    stop_requested_.store(true, std::memory_order_release);
    wakeup_.notify_all();
    if (worker_.joinable())
    {
      worker_.join();
    }
    running_.store(false, std::memory_order_release);
    tare_executor_.reset();
    tare_service_.reset();
    tare_node_.reset();
  }

  [[nodiscard]] static auto steady_now_ns() -> std::uint64_t
  {
    return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
  }

private:
  [[nodiscard]] static auto make_motor_sample(const Revo3Api::MotorStatus & status)
    -> MotorSample
  {
    MotorSample sample{};
    sample.positions = status.positions;
    sample.velocities = status.velocities;
    sample.currents = status.currents;
    sample.operating_states = status.operating_states;
    sample.received_at_ns = steady_now_ns();
    return sample;
  }

  auto run() -> void
  {
    const auto motor_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / motor_rate_hz_));
    const auto touch_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / touch_rate_hz_));
    const auto health_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / kHealthSampleRateHz));
    auto window_start = IoSchedule::Clock::now();
    IoSchedule schedule(window_start, motor_period, touch_period, health_period, touch_available_);
    auto last_motor = window_start;
    using Milliseconds = std::chrono::duration<double, std::milli>;
    double max_motor_gap_ms = 0.0;
    double touch_ms = 0.0, read_ms = 0.0, write_ms = 0.0;
    std::size_t read_attempts = 0, write_attempts = 0, write_ok = 0;
    std::size_t motor_ok = 0, touch_ok = 0, touch_attempts = 0;
    logging::RepeatedErrorLog io_errors;
    std::size_t consecutive_device_faults = 0;
    std::size_t consecutive_unknown_health_states = 0;

    while (!stop_requested_.load(std::memory_order_acquire))
    {
      const auto deadline = schedule.wake_at();
      if (deadline > IoSchedule::Clock::now())
      {
        std::unique_lock<std::mutex> lock(wakeup_mutex_);
        wakeup_.wait_until(
          lock, deadline,
          [this]() {return stop_requested_.load(std::memory_order_acquire);});
      }
      if (stop_requested_.load(std::memory_order_acquire))
      {
        break;
      }

      // One pass per due task, in priority order. A touch-only wakeup
      // must never trigger a motor command or a motor status request.
      auto now = IoSchedule::Clock::now();
      if (now >= schedule.motor.due)
      {
        MotorCommand command{};
        (void)command_buffer_.read_latest(command);
        const auto command_mode = command_mode_.load(std::memory_order_acquire);
        bool command_attempted = false;
        bool sent = true;
        if (command_mode == MotorCommandMode::kPosition)
        {
          command_attempted = true;
          sent = api_->send_position_command(slave_id_, command.values.positions);
        }
        else if (command_mode == MotorCommandMode::kMit)
        {
          command_attempted = true;
          sent = api_->send_mit_command(slave_id_, command.values);
        }

        if (command_attempted)
        {
          if (log_io_stats_)
          {
            ++write_attempts;
            if (sent) ++write_ok;
            write_ms += Milliseconds(IoSchedule::Clock::now() - now).count();
          }
          if (sent)
          {
            io_errors.recovered(service_namespace_ + " motor command");
          }
          else
          {
            record_sdk_failure("motor command");
            io_errors.failure(service_namespace_ + " motor command", "unavailable",
              "SDK operation failed; see SDK details when available", true);
          }
        }

        if (stop_requested_.load(std::memory_order_acquire))
        {
          break;
        }

        // Handle at most one external request per motor cycle, without another
        // thread entering the SDK. The synchronous SDK call can delay this cycle.
        if (tare_executor_) tare_executor_->spin_once(std::chrono::nanoseconds{0});

        const auto read_start = log_io_stats_ ? IoSchedule::Clock::now() : now;
        const auto status = api_->get_motor_status(slave_id_);
        now = IoSchedule::Clock::now();
        if (log_io_stats_)
        {
          ++read_attempts;
          read_ms += Milliseconds(now - read_start).count();
        }
        if (status)
        {
          if (log_io_stats_)
          {
            const auto received = now;
            max_motor_gap_ms = std::max(max_motor_gap_ms, Milliseconds(received - last_motor).count());
            last_motor = received;
            ++motor_ok;
          }
          motor_buffer_.publish(make_motor_sample(*status));
          io_errors.recovered(service_namespace_ + " motor snapshot");
        }
        else
        {
          record_sdk_failure("motor snapshot");
          io_errors.failure(service_namespace_ + " motor snapshot", "unavailable",
            "SDK operation failed; see SDK details when available", true);
        }
        now = IoSchedule::Clock::now();
        schedule.motor.complete(now, status.has_value() && sent);
      }

      if (now >= schedule.health.due && !stop_requested_.load(std::memory_order_acquire))
      {
        const auto health = api_->get_health(slave_id_);
        if (health)
        {
          io_errors.recovered(service_namespace_ + " health snapshot");
          const auto decoded_faulted_motors = count_motor_faults(*health);
          const bool safety_reports_fault =
            health->safety_state == SafetyState::kRecoveryRequired ||
            health->safety_state == SafetyState::kFaulted;
          const bool safety_unknown =
            health->safety_state != SafetyState::kOperational && !safety_reports_fault;
          const bool device_fault =
            safety_reports_fault ||
            health->system_state != 0U || health->system_error_code != 0U ||
            health->faulted_motor_count != 0U || decoded_faulted_motors != 0U;
          if (device_fault)
          {
            ++consecutive_device_faults;
            consecutive_unknown_health_states = 0;
            // In monitor-only mode, report the fault periodically without
            // flooding the log at the 1 Hz health sample rate.
            if (fail_on_runtime_health_fault_ || consecutive_device_faults == 1 ||
              consecutive_device_faults % 10 == 0)
            {
              if (fail_on_runtime_health_fault_)
              {
                REVO3_LOG_ERROR(
                  "I/O worker detected device fault: safety=%u system_state=%u "
                  "error=%u faulted_motors=%u decoded_faulted_motors=%zu",
                  static_cast<unsigned>(health->safety_state),
                  static_cast<unsigned>(health->system_state),
                  static_cast<unsigned>(health->system_error_code),
                  health->faulted_motor_count, decoded_faulted_motors);
              }
              else
              {
                REVO3_LOG_WARN(
                  "I/O worker detected device fault (monitor only): safety=%u "
                  "system_state=%u error=%u faulted_motors=%u decoded_faulted_motors=%zu",
                  static_cast<unsigned>(health->safety_state),
                  static_cast<unsigned>(health->system_state),
                  static_cast<unsigned>(health->system_error_code),
                  health->faulted_motor_count, decoded_faulted_motors);
              }
              for (std::size_t index = 0; index < health->motor_fault_codes.size(); ++index)
              {
                const auto motor_status = health->motor_fault_codes[index];
                const auto fault_bits = motor_fault_bits(motor_status);
                if (fault_bits != 0U)
                {
                  if (fail_on_runtime_health_fault_)
                  {
                    REVO3_LOG_ERROR(
                      "I/O worker motor[%zu] status=0x%04X fault_bits=0x%04X", index,
                      static_cast<unsigned>(motor_status), static_cast<unsigned>(fault_bits));
                  }
                  else
                  {
                    REVO3_LOG_WARN(
                      "I/O worker motor[%zu] status=0x%04X fault_bits=0x%04X (monitor only)",
                      index, static_cast<unsigned>(motor_status),
                      static_cast<unsigned>(fault_bits));
                  }
                }
              }
            }
            if (fail_on_runtime_health_fault_)
            {
              command_path_healthy_.store(false, std::memory_order_release);
            }
          }
          else
          {
            consecutive_device_faults = 0;
            if (safety_unknown)
            {
              ++consecutive_unknown_health_states;
              if (consecutive_unknown_health_states == 1 ||
                consecutive_unknown_health_states % 10 == 0)
              {
                REVO3_LOG_WARN(
                  "I/O worker health safety state unknown (%u), but no confirmed "
                  "system or motor fault; continuing diagnostics",
                  static_cast<unsigned>(health->safety_state));
              }
            }
            else
            {
              consecutive_unknown_health_states = 0;
            }
          }
        }
        else
        {
          record_sdk_failure("health snapshot");
          io_errors.failure(service_namespace_ + " health snapshot", "unavailable",
            "SDK operation failed; see SDK details when available", true);
        }
        now = std::chrono::steady_clock::now();
        schedule.health.complete(now, health.has_value());
      }

      if (now >= schedule.touch.due &&
        !stop_requested_.load(std::memory_order_acquire))
      {
        // Touch is deliberately last. The SDK transaction is non-preemptible, so
        // a slow frame can delay the following transport cycle, but never blocks
        // ros2_control read/write or races another SDK call.
        auto frame = api_->get_touch_frame(slave_id_, touch_pipeline_->module_ids());
        if (log_io_stats_)
        {
          ++touch_attempts;
          if (frame) ++touch_ok;
          touch_ms += Milliseconds(std::chrono::steady_clock::now() - now).count();
        }
        if (frame)
        {
          touch_pipeline_->accept_frame(std::move(*frame));
          io_errors.recovered(service_namespace_ + " touch snapshot");
        }
        else
        {
          record_sdk_failure("touch snapshot");
          io_errors.failure(service_namespace_ + " touch snapshot", "unavailable",
            "SDK operation failed; see SDK details when available", true);
        }
        now = std::chrono::steady_clock::now();
        schedule.touch.complete(now, frame.has_value());
      }

      now = std::chrono::steady_clock::now();
      if (log_io_stats_ && now - window_start >= std::chrono::seconds(5))
      {
        const double seconds = std::chrono::duration<double>(now - window_start).count();
        REVO3_LOG_INFO(
          "%s SDK motor=%.1f Hz max_feedback_gap=%.2f ms touch=%.1f Hz "
          "mean_touch_call=%.2f ms touch_failures=%zu write=%.1f Hz "
          "mean_motor_read=%.2f ms mean_motor_write=%.2f ms read_failures=%zu write_failures=%zu",
          service_namespace_.c_str(), motor_ok / seconds, max_motor_gap_ms, touch_ok / seconds,
          touch_attempts ? touch_ms / touch_attempts : 0.0, touch_attempts - touch_ok,
          write_ok / seconds, read_attempts ? read_ms / read_attempts : 0.0,
          write_attempts ? write_ms / write_attempts : 0.0,
          read_attempts - motor_ok, write_attempts - write_ok);
        window_start = now;
        motor_ok = touch_ok = touch_attempts = 0;
        read_attempts = write_attempts = write_ok = 0;
        max_motor_gap_ms = touch_ms = read_ms = write_ms = 0.0;
      }
    }
  }

  std::string service_namespace_;
  rclcpp::Node::SharedPtr tare_node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_service_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> tare_executor_;
  Revo3Api * api_{nullptr};
  Revo3TouchPipeline * touch_pipeline_{nullptr};
  std::uint8_t slave_id_{0};
  double motor_rate_hz_{200.0};
  bool touch_available_{false};
  bool log_io_stats_{false};
  bool fail_on_runtime_health_fault_{true};
  double touch_rate_hz_{20.0};
  LatestValueBuffer<MotorCommand> command_buffer_;
  LatestValueBuffer<MotorSample> motor_buffer_;
  std::atomic<bool> command_path_healthy_{true};
  std::atomic<MotorCommandMode> command_mode_{MotorCommandMode::kNone};
  std::atomic<bool> stop_requested_{true};
  std::atomic<bool> running_{false};
  std::condition_variable wakeup_;
  std::mutex wakeup_mutex_;
  std::thread worker_;
};

Revo3HandHardware::~Revo3HandHardware()
{
  stop_io_worker();
  io_runtime_.reset();
  touch_pipeline_.reset();
  if (api_)
  {
    api_->close();
  }
}

// ── on_init ──────────────────────────────────────────────────────────────────

auto Revo3HandHardware::on_init(const hardware_interface::HardwareInfo & info)
  -> hardware_interface::CallbackReturn
{
  REVO3_LOG_INFO("on_init invoked");

  auto base = hardware_interface::SystemInterface::on_init(info);
  if (base != hardware_interface::CallbackReturn::SUCCESS)
  {
    REVO3_LOG_ERROR("SystemInterface::on_init failed");
    return base;
  }

  if (parse_driver_config(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Validate joint count
  if (info_.joints.size() != kJointCount)
  {
    REVO3_LOG_ERROR(
      "Expected %zu joints but URDF defines %zu",
      kJointCount, info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  joint_names_.resize(kJointCount);
  const std::string mpr_suffix = "_MPR_joint";
  for (std::size_t i = 0; i < kJointCount; ++i)
  {
    joint_names_[i] = info_.joints[i].name;
    const bool named_mpr = joint_names_[i].size() >= mpr_suffix.size() &&
      joint_names_[i].compare(
        joint_names_[i].size() - mpr_suffix.size(), mpr_suffix.size(), mpr_suffix) == 0;
    if (named_mpr != is_mpr_index(i))
    {
      REVO3_LOG_ERROR(
        "Joint[%zu]=%s does not match the SDK MPR motor index mapping",
        i, joint_names_[i].c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    REVO3_LOG_INFO("  Joint[%zu] = %s", i, joint_names_[i].c_str());
  }

  if (!touch_pipeline_.initialize(info_, touch_config_))
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  io_runtime_ = std::make_unique<IoRuntime>();

  // Default command buffers to zero / neutral
  hw_cmd_positions_.fill(0.0);
  hw_cmd_velocities_.fill(0.0);
  hw_cmd_feedforward_currents_ma_.fill(0.0);
  hw_cmd_kp_.fill(0.0);
  hw_cmd_kd_.fill(0.0);

  hw_state_positions_.fill(0.0);
  hw_state_velocities_.fill(0.0);
  hw_state_currents_.fill(0.0);
  hw_state_motor_states_.fill(0.0);

  REVO3_LOG_INFO(
    "Revo3HandHardware initialised (protocol=%s, slave_id=%u, port=%s, "
    "nominal_baudrate=%u, data_baudrate=%u, auto_detect=%s, "
    "motor_io_rate=%.1f Hz, motor_state_warning_age=%.1f ms, "
    "touch_raw_topics=%s, touch_rate=%.1f Hz)",
    protocol_to_string(driver_config_.transport.protocol),
    driver_config_.slave_id,
    driver_config_.transport.port.c_str(),
    driver_config_.transport.nominal_baudrate,
    driver_config_.transport.data_baudrate,
    driver_config_.transport.auto_detect ? "true" : "false",
    motor_io_rate_hz_, static_cast<double>(motor_state_timeout_ns_) / 1.0e6,
    touch_config_.publish_raw_topics ? "enabled" : "disabled",
    touch_config_.publish_rate_hz);
  REVO3_LOG_INFO(
    "MIT velocity YAML limit=%.3f rpm, overspeed policy=%s",
    max_command_velocity_rpm_, clamp_velocity_commands_ ? "clamp" : "reject");
  REVO3_LOG_INFO("%s MPR joint sign=%.0f", hand_side_to_string(expected_hand_side_),
    mpr_joint_sign_);
  REVO3_LOG_INFO(
    "Runtime health fault policy=%s",
    fail_on_runtime_health_fault_ ? "lifecycle error" : "monitor only");

  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── parse_driver_config ───────────────────────────────────────────────────────

auto Revo3HandHardware::parse_driver_config(const hardware_interface::HardwareInfo & info)
  -> hardware_interface::CallbackReturn
{
  const auto protocol_str = get_param(info, "protocol", "auto");
  const auto slave_id_str = get_param(info, "slave_id", "1");
  const auto port_str = get_param(info, "port", "/dev/ttyUSB0");
  const auto baudrate_str = get_param(info, "baudrate", "5000000");
  const auto data_baudrate_str = get_param(info, "data_baudrate", "0");
  const auto log_level_str = get_param(info, "log_level", "info");
  const auto auto_detect_str = get_param(info, "auto_detect", "false");
  const auto auto_detect_quick_str = get_param(info, "auto_detect_quick", "true");
  const auto auto_detect_port_str = get_param(info, "auto_detect_port", "");
  const auto expected_hand_side_str = get_param(info, "expected_hand_side", "");
  const auto mpr_joint_sign_str = get_param(info, "mpr_joint_sign", "-1");
  const auto require_limits_str = get_param(info, "require_command_limits", "true");
  const auto max_command_velocity_str = get_param(info, "max_command_velocity_rpm", "");
  const auto clamp_velocity_str = get_param(info, "clamp_velocity_commands", "false");
  const auto fail_on_runtime_health_fault_str =
    get_param(info, "fail_on_runtime_health_fault", "true");
  const auto motor_io_rate_str = get_param(info, "motor_io_rate_hz", "200.0");
  const auto touch_mode = get_param(info, "touch_mode", "summary");
  const auto touch_required_str = get_param(info, "touch_required", "false");
  const auto touch_rate_str = get_param(info, "touch_publish_rate_hz", "20.0");

  std::string touch_topic_prefix = "/" + info.name;
  const auto strip_topic_suffix = [&touch_topic_prefix](const std::string & suffix)
    {
      if (touch_topic_prefix.size() >= suffix.size() &&
        touch_topic_prefix.compare(
          touch_topic_prefix.size() - suffix.size(), suffix.size(), suffix) == 0)
      {
        touch_topic_prefix.erase(touch_topic_prefix.size() - suffix.size());
      }
    };
  strip_topic_suffix("_hardware_interface");
  strip_topic_suffix("_system");
  const auto touch_frame_topic = get_param(
    info, "touch_frame_topic", touch_topic_prefix + "/touch/frame");

  try
  {
    driver_config_.transport.protocol = parse_protocol(protocol_str);
    const auto slave_id = std::stoul(slave_id_str);
    if (slave_id > 255)
    {
      throw std::invalid_argument("slave_id must be in [0, 255]");
    }
    driver_config_.slave_id = static_cast<uint8_t>(slave_id);
    expected_hand_side_ = parse_hand_side(expected_hand_side_str);
    std::size_t mpr_sign_chars = 0;
    mpr_joint_sign_ = std::stod(mpr_joint_sign_str, &mpr_sign_chars);
    if (mpr_sign_chars != mpr_joint_sign_str.size() ||
      (mpr_joint_sign_ != -1.0 && mpr_joint_sign_ != 1.0))
    {
      throw std::invalid_argument("mpr_joint_sign must be +1 or -1");
    }
    require_command_limits_ =
      parse_bool(require_limits_str, "require_command_limits");
    clamp_velocity_commands_ =
      parse_bool(clamp_velocity_str, "clamp_velocity_commands");
    fail_on_runtime_health_fault_ =
      parse_bool(fail_on_runtime_health_fault_str, "fail_on_runtime_health_fault");
    if (max_command_velocity_str.empty())
    {
      throw std::invalid_argument("max_command_velocity_rpm is required");
    }
    std::size_t parsed_chars = 0;
    max_command_velocity_rpm_ = std::stod(max_command_velocity_str, &parsed_chars);
    if (parsed_chars != max_command_velocity_str.size() ||
      !std::isfinite(max_command_velocity_rpm_) || max_command_velocity_rpm_ <= 0.0)
    {
      throw std::invalid_argument("max_command_velocity_rpm must be finite and positive");
    }
    driver_config_.transport.nominal_baudrate =
      static_cast<uint32_t>(std::stoul(baudrate_str));
    driver_config_.transport.data_baudrate =
      static_cast<uint32_t>(std::stoul(data_baudrate_str));
    driver_config_.transport.auto_detect = parse_bool(auto_detect_str, "auto_detect");
    driver_config_.transport.auto_detect_quick =
      parse_bool(auto_detect_quick_str, "auto_detect_quick");
    motor_io_rate_hz_ = std::stod(motor_io_rate_str);
    if (!std::isfinite(motor_io_rate_hz_) ||
      motor_io_rate_hz_ <= 0.0 || motor_io_rate_hz_ > 1000.0)
    {
      throw std::invalid_argument("motor_io_rate_hz must be in (0, 1000]");
    }
    motor_state_timeout_ns_ = static_cast<std::uint64_t>(std::ceil(
        static_cast<double>(kMotorStateWarningCycles) * 1.0e9 / motor_io_rate_hz_));
    if (touch_mode != "disable" && touch_mode != "summary" &&
      touch_mode != "raw" && touch_mode != "both")
    {
      throw std::invalid_argument("touch_mode must be disable, summary, raw or both");
    }
    log_io_stats_ = parse_bool(get_param(info, "log_io_stats", "false"), "log_io_stats");
    touch_config_.enabled = touch_mode != "disable";
    touch_config_.publish_summary = touch_mode == "summary" || touch_mode == "both";
    touch_config_.publish_raw_topics = touch_mode == "raw" || touch_mode == "both";
    REVO3_LOG_INFO("Touch mode: %s", touch_mode.c_str());
    touch_config_.required = parse_bool(touch_required_str, "touch_required");
    if (touch_config_.enabled)
    {
      const auto regions = get_param(info, "touch_regions", "all");
      touch_config_.regions = parse_touch_regions(regions);
      REVO3_LOG_INFO("Touch regions=%s", regions.c_str());
      touch_config_.publish_rate_hz = std::stod(touch_rate_str);
      if (!std::isfinite(touch_config_.publish_rate_hz) ||
        touch_config_.publish_rate_hz <= 0.0 || touch_config_.publish_rate_hz > 1000.0)
      {
        throw std::invalid_argument("touch_publish_rate_hz must be in (0, 1000]");
      }
    }
  }
  catch (const std::exception & e)
  {
    REVO3_LOG_ERROR("Failed to parse hardware parameters: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  driver_config_.transport.port = port_str;
  driver_config_.log_level = parse_log_level(log_level_str);
  driver_config_.transport.auto_detect_port = auto_detect_port_str;
  touch_config_.frame_topic = touch_frame_topic;
  if (touch_config_.publish_raw_topics && touch_config_.frame_topic.empty())
  {
    REVO3_LOG_ERROR("Touch frame topic must not be empty");
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

auto Revo3HandHardware::check_health_state(const char * context) -> bool
{
  if (!api_ || !api_->is_open())
  {
    REVO3_LOG_ERROR("%s: API not connected", context);
    return false;
  }

  // Mandatory activation precheck, before ServoSession and the I/O worker start.
  // One healthy snapshot is sufficient; three failed attempts reject activation.
  constexpr unsigned kMaxAttempts = 3;
  for (unsigned attempt = 1; attempt <= kMaxAttempts; ++attempt)
  {
    const auto health = api_->get_health(driver_config_.slave_id);
    if (health)
    {
      // Some SDK versions report Unknown when the only nonzero motor status is
      // bit 11 (Running). Accept this narrow case after checking every other
      // health field, but keep all other Unknown states blocked at activation.
      const bool running_only_unknown =
        health->safety_state == SafetyState::kUnknown &&
        has_running_only_motor_status(*health);
      const auto decoded_faulted_motors = count_motor_faults(*health);
      const bool clear =
        (health->safety_state == SafetyState::kOperational || running_only_unknown) &&
        health->system_state == 0U && health->system_error_code == 0U &&
        health->faulted_motor_count == 0U && decoded_faulted_motors == 0U;
      REVO3_LOG_INFO(
        "%s Health attempt %u/%u: safety=%s(%u) system_state=%u error=%u "
        "faulted_motors=%u decoded_faulted_motors=%zu",
        context, attempt, kMaxAttempts, safety_state_to_string(health->safety_state),
        static_cast<unsigned>(health->safety_state),
        static_cast<unsigned>(health->system_state),
        static_cast<unsigned>(health->system_error_code), health->faulted_motor_count,
        decoded_faulted_motors);
      for (std::size_t index = 0; index < health->motor_fault_codes.size(); ++index)
      {
        const auto status = health->motor_fault_codes[index];
        const auto faults = motor_fault_bits(status);
        const bool stalled = (status & kMotorStallBit) != 0U;
        if (faults == 0U && !stalled) {continue;}
        const char * joint = index < joint_names_.size() ?
          joint_names_[index].c_str() : "<unmapped>";
        if (faults != 0U)
        {
          const auto flags = motor_fault_flags(status);
          REVO3_LOG_WARN(
            "%s Health attempt %u/%u: motor_index=%zu (0-based) joint=%s "
            "status=0x%04X fault_bits=0x%04X fault_flags=%s",
            context, attempt, kMaxAttempts, index, joint,
            static_cast<unsigned>(status), static_cast<unsigned>(faults), flags.c_str());
        }
        if (stalled)
        {
          REVO3_LOG_INFO(
            "%s Health attempt %u/%u: motor_index=%zu (0-based) joint=%s "
            "status=0x%04X stall=true (non-blocking status; SDK health checks still apply)",
            context, attempt, kMaxAttempts, index, joint, static_cast<unsigned>(status));
        }
      }
      if (clear)
      {
        if (running_only_unknown)
        {
          REVO3_LOG_WARN(
            "%s: SDK safety state is Unknown with only the motor Running bit "
            "set; accepting the otherwise clear health snapshot", context);
        }
        return true;
      }
    }
    else
    {
      REVO3_LOG_WARN(
        "%s Health attempt %u/%u: snapshot unavailable", context, attempt, kMaxAttempts);
    }
    if (attempt < kMaxAttempts)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds{50});
    }
  }
  REVO3_LOG_ERROR("%s rejected: all three health checks failed", context);
  return false;
}

auto Revo3HandHardware::start_io_worker() -> bool
{
  if (!io_runtime_)
  {
    REVO3_LOG_ERROR("Cannot start I/O worker: runtime is not initialized");
    return false;
  }
  try
  {
    if (!io_runtime_->start())
    {
      REVO3_LOG_ERROR("Cannot start I/O worker: SDK connection is unavailable");
      return false;
    }
  }
  catch (const std::exception & error)
  {
    REVO3_LOG_ERROR("Failed to start Revo3 I/O worker: %s", error.what());
    return false;
  }
  return true;
}

auto Revo3HandHardware::stop_io_worker() -> void
{
  if (vision_active_publisher_ && rclcpp::ok())
  {
    vision_state_.active = false;
    vision_active_publisher_->publish(vision_state_);
  }
  if (io_runtime_)
  {
    io_runtime_->stop();
  }
}

// Touch data-path implementation lives in Revo3TouchPipeline.

// ── on_configure ─────────────────────────────────────────────────────────────

auto Revo3HandHardware::on_configure(const rclcpp_lifecycle::State & /*prev*/)
  -> hardware_interface::CallbackReturn
{
  REVO3_LOG_INFO("on_configure invoked");

  stop_io_worker();
  vision_state_ = revo3_driver::msg::HandVisionState{};
  vision_active_publisher_.reset();
  vision_state_node_.reset();
  if (io_runtime_)
  {
    io_runtime_->reset();
  }
  command_limits_.reset();
  touch_pipeline_.reset();
  if (api_)
  {
    api_->close();
    api_.reset();
  }

  hw_cmd_positions_.fill(0.0);
  hw_cmd_velocities_.fill(0.0);
  hw_cmd_feedforward_currents_ma_.fill(0.0);
  hw_cmd_kp_.fill(0.0);
  hw_cmd_kd_.fill(0.0);
  position_limit_warning_active_.fill(false);
  velocity_limit_warning_active_.fill(false);
  hw_state_positions_.fill(0.0);
  hw_state_velocities_.fill(0.0);
  hw_state_currents_.fill(0.0);
  hw_state_motor_states_.fill(0.0);

  api_ = std::make_unique<Revo3Api>(driver_config_);
  if (!api_->open())
  {
    REVO3_LOG_ERROR(
      "Failed to open Revo3 connection. "
      "Check device cable, power, and serial port permissions.");
    api_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Connection is not considered usable until identity and topology match
  // the ROS description. This prevents a swapped left/right port or another
  // Revo3 family from being driven with the Ultra-21 joint mapping.
  Revo3Api::DeviceInfoData device_info{};
  if (!api_->fetch_device_info(driver_config_.slave_id, device_info))
  {
    REVO3_LOG_ERROR("Cannot configure: connected Revo3 did not provide device metadata");
    api_->close();
    api_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }

  REVO3_LOG_INFO(
    "Revo3 device info: model=%u side=%u hw_ver=%s fw_ver=%s sn=%s",
    static_cast<unsigned>(device_info.device_type),
    static_cast<unsigned>(device_info.hand_side),
    device_info.hardware_version.c_str(),
    device_info.firmware_version.c_str(),
    device_info.serial_number.c_str());


  const auto actual_side = static_cast<HandSide>(device_info.hand_side);
  if (actual_side != expected_hand_side_)
  {
    REVO3_LOG_ERROR(
      "Cannot configure: hand side mismatch (expected=%s actual=%s raw=%u)",
      hand_side_to_string(expected_hand_side_), hand_side_to_string(actual_side),
      static_cast<unsigned>(device_info.hand_side));
    api_->close();
    api_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (device_info.serial_number.empty())
  {
    REVO3_LOG_WARN("Connected Revo3 did not report a serial number");
  }

  REVO3_LOG_INFO(
    "Revo3 descriptor records: motor_serials=%zu motor_fw_versions=%zu "
    "touch_serials=%zu touch_fw_versions=%zu",
    device_info.motor_serial_numbers.size(),
    device_info.motor_firmware_versions.size(),
    device_info.touch_serial_numbers.size(),
    device_info.touch_firmware_versions.size());

  const auto joint_layout = api_->get_joint_layout(driver_config_.slave_id);
  if (!joint_layout || joint_layout->layout_id != kSupportedJointLayoutId ||
    joint_layout->joint_count != kJointCount)
  {
    REVO3_LOG_ERROR(
      "Cannot configure: JointLayout mismatch (expected id=%s joints=%zu, "
      "actual id=%s joints=%u)",
      kSupportedJointLayoutId, kJointCount,
      joint_layout ? joint_layout->layout_id.c_str() : "unavailable",
      joint_layout ? joint_layout->joint_count : 0U);
    api_->close();
    api_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }
  REVO3_LOG_INFO(
    "Revo3 identity validation passed: model=%u side=%s layout=%s version=%u joints=%u",
    static_cast<unsigned>(device_info.device_type),
    hand_side_to_string(actual_side), joint_layout->layout_id.c_str(),
    joint_layout->version, joint_layout->joint_count);
  const uint8_t slave_id = driver_config_.slave_id;
  const auto fault_configuration_failed = [this]()
    {
      api_->close();
      api_.reset();
      return hardware_interface::CallbackReturn::ERROR;
    };

  // Startup recovery runs before the servo session and I/O worker are started.
  REVO3_LOG_INFO("Clearing Revo3 motor errors during configure (slave_id=%u)", slave_id);
  if (!api_->clear_motor_errors(slave_id))
  {
    REVO3_LOG_ERROR("Cannot configure: failed to clear motor errors");
    return fault_configuration_failed();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds{200});

  // Retry reads only: an SDK write failure is not blindly retried.
  const auto read_auto_clear = [this, slave_id](bool require_enabled) -> std::optional<bool>
    {
      constexpr unsigned kMaxAttempts = 3;
      for (unsigned attempt = 1; attempt <= kMaxAttempts; ++attempt)
      {
        const auto enabled = api_->get_auto_clear_motor_error(slave_id);
        if (enabled.has_value() && (!require_enabled || *enabled))
        {
          return enabled;
        }
        REVO3_LOG_WARN(
          "Automatic motor fault clearing read attempt %u/%u: %s",
          attempt, kMaxAttempts,
          enabled.has_value() ? "disabled" : "unavailable");
        if (attempt < kMaxAttempts)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds{50});
        }
      }
      return std::nullopt;
    };

  const auto enabled = read_auto_clear(false);
  if (!enabled.has_value())
  {
    REVO3_LOG_ERROR("Cannot configure: automatic motor fault clearing state unavailable");
    return fault_configuration_failed();
  }
  if (!*enabled)
  {
    REVO3_LOG_INFO("Enabling Revo3 automatic motor fault clearing (slave_id=%u)", slave_id);
    if (!api_->set_auto_clear_motor_error(slave_id, true))
    {
      REVO3_LOG_ERROR("Cannot configure: failed to enable automatic motor fault clearing");
      return fault_configuration_failed();
    }
    if (!read_auto_clear(true).has_value())
    {
      REVO3_LOG_ERROR("Cannot configure: automatic motor fault clearing not confirmed enabled");
      return fault_configuration_failed();
    }
  }
  REVO3_LOG_INFO("Revo3 automatic motor fault clearing confirmed enabled");
  if (!check_health_state("motor fault recovery"))
  {
    return fault_configuration_failed();
  }

  command_limits_.reset();
  const auto limits = api_->get_command_limits(slave_id);
  if (!limits || !valid_device_limits(*limits))
  {
    if (require_command_limits_)
    {
      REVO3_LOG_ERROR(
        "Cannot configure: device command limits are unavailable or invalid");
      api_->close();
      api_.reset();
      return hardware_interface::CallbackReturn::ERROR;
    }
    REVO3_LOG_WARN(
      "Device command limits unavailable; only finite-value and non-negative-gain "
      "validation will be enforced");
  }
  else
  {
    command_limits_ = *limits;
  }

  if (!touch_pipeline_.configure(*api_, driver_config_.slave_id, device_info))
  {
    touch_pipeline_.reset();
    api_->close();
    api_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }

  vision_state_.vision_touch =
    device_info.device_type == static_cast<uint8_t>(DeviceModel::kUltraVisionTouch);
  vision_state_.hand_side = device_info.hand_side;
  vision_state_.hand_serial_number = device_info.serial_number;
  vision_state_.touch_serial_numbers = device_info.touch_serial_numbers;
  const std::string side =
    device_info.hand_side == static_cast<uint8_t>(HandSide::kLeft) ? "left" : "right";
  vision_state_node_ = std::make_shared<rclcpp::Node>(
    "revo3_" + side + "_capabilities", rclcpp::NodeOptions().use_global_arguments(false));
  vision_active_publisher_ =
    vision_state_node_->create_publisher<revo3_driver::msg::HandVisionState>(
    "/revo3_" + side + "/vision_touch_state",
    rclcpp::QoS(1).reliable().transient_local());
  vision_active_publisher_->publish(vision_state_);

  io_runtime_->configure(
    *api_, touch_pipeline_, driver_config_.slave_id, motor_io_rate_hz_,
    touch_config_, log_io_stats_, hand_side_to_string(expected_hand_side_), fail_on_runtime_health_fault_);

  REVO3_LOG_INFO(
    "Runtime capabilities: touch=%s, motor=%.1f Hz, touch=%.1f Hz, health=%.1f Hz",
    touch_pipeline_.available() ? "available" : "unavailable",
    motor_io_rate_hz_, touch_config_.publish_rate_hz, kHealthSampleRateHz);

  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── on_cleanup ───────────────────────────────────────────────────────────────

auto Revo3HandHardware::on_cleanup(const rclcpp_lifecycle::State & /*prev*/)
  -> hardware_interface::CallbackReturn
{
  REVO3_LOG_INFO("on_cleanup invoked");
  stop_io_worker();
  if (io_runtime_)
  {
    io_runtime_->reset();
  }
  command_limits_.reset();
  touch_pipeline_.reset();
  if (api_)
  {
    api_->close();
    api_.reset();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── on_activate ──────────────────────────────────────────────────────────────

auto Revo3HandHardware::on_activate(const rclcpp_lifecycle::State & /*prev*/)
  -> hardware_interface::CallbackReturn
{
  REVO3_LOG_INFO("on_activate invoked");
  if (!api_ || !api_->is_open())
  {
    REVO3_LOG_ERROR("Cannot activate: API not connected");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Seed command position from a verified physical snapshot before starting the
  // mode-aware transport path. Continuing with zero/unknown state after a failed
  // snapshot could command an unsafe jump, so activation must fail here.
  if (!check_health_state("hardware activation"))
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto status = api_->get_motor_status(driver_config_.slave_id);
  if (!status)
  {
    REVO3_LOG_ERROR("Cannot activate: failed to read the initial motor state");
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (std::size_t i = 0; i < kJointCount; ++i)
  {
    if (!std::isfinite(status->positions[i]))
    {
      REVO3_LOG_ERROR("Cannot activate: joint[%zu] initial position is not finite", i);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  position_limit_warning_active_.fill(false);
  velocity_limit_warning_active_.fill(false);
  for (std::size_t i = 0; i < kJointCount; ++i)
  {
    const double direction = joint_sign(i, mpr_joint_sign_);
    hw_state_positions_[i] = direction * static_cast<double>(status->positions[i]) * kDegToRad;
    hw_state_velocities_[i] = direction * static_cast<double>(status->velocities[i]) * kRpmToRadS;
    hw_state_currents_[i] = static_cast<double>(status->currents[i]) * kMilliampToAmp;
    hw_state_motor_states_[i] = static_cast<double>(status->operating_states[i]);
    hw_cmd_positions_[i] =
      direction * clamp_position_command(i, status->positions[i]) * kDegToRad;
  }
  hw_cmd_velocities_.fill(0.0);
  hw_cmd_feedforward_currents_ma_.fill(0.0);
  hw_cmd_kp_.fill(0.0);
  hw_cmd_kd_.fill(0.0);
  try
  {
    touch_pipeline_.activate();
    io_runtime_->clear_command();
    // Hold the measured position until ros2_control activates the configured
    // controller and perform_command_mode_switch() selects its SDK send mode.
    io_runtime_->set_command_mode(MotorCommandMode::kPosition);
    io_runtime_->seed_motor_state(*status);
    motor_state_stale_reported_ = false;
    IoRuntime::MotorCommand initial_command{};
    for (std::size_t i = 0; i < kJointCount; ++i)
    {
      initial_command.values.positions[i] =
        static_cast<float>(clamp_position_command(i, status->positions[i]));
    }
    io_runtime_->submit_command(std::move(initial_command));
    if (!api_->start_servo(driver_config_.slave_id))
    {
      REVO3_LOG_ERROR("Cannot activate: failed to start ServoSession");
      touch_pipeline_.deactivate();
      io_runtime_->clear_command();
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (!start_io_worker())
    {
      touch_pipeline_.deactivate();
      (void)api_->stop_servo();
      return hardware_interface::CallbackReturn::ERROR;
    }
    vision_state_.active = true;
    vision_active_publisher_->publish(vision_state_);
  }
  catch (const std::exception & error)
  {
    REVO3_LOG_ERROR("Failed to activate asynchronous I/O: %s", error.what());
    stop_io_worker();
    touch_pipeline_.deactivate();
    (void)api_->stop_servo();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── on_deactivate ────────────────────────────────────────────────────────────

auto Revo3HandHardware::on_deactivate(const rclcpp_lifecycle::State & /*prev*/)
  -> hardware_interface::CallbackReturn
{
  REVO3_LOG_INFO("on_deactivate invoked");
  if (io_runtime_)
  {
    io_runtime_->set_command_mode(MotorCommandMode::kNone);
  }
  stop_io_worker();
  touch_pipeline_.deactivate();

  const bool servo_stopped = !api_ || api_->stop_servo();
  if (io_runtime_)
  {
    io_runtime_->clear_command();
  }
  return servo_stopped ?
    hardware_interface::CallbackReturn::SUCCESS :
    hardware_interface::CallbackReturn::ERROR;
}

// ── on_shutdown ──────────────────────────────────────────────────────────────

auto Revo3HandHardware::on_shutdown(const rclcpp_lifecycle::State & /*prev*/)
  -> hardware_interface::CallbackReturn
{
  REVO3_LOG_INFO("on_shutdown invoked");
  stop_io_worker();
  if (io_runtime_)
  {
    io_runtime_->reset();
  }
  command_limits_.reset();
  touch_pipeline_.reset();
  if (api_)
  {
    api_->close();
    api_.reset();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── on_error ─────────────────────────────────────────────────────────────────

auto Revo3HandHardware::on_error(const rclcpp_lifecycle::State & /*prev*/)
  -> hardware_interface::CallbackReturn
{
  REVO3_LOG_ERROR("on_error invoked – closing connection");
  stop_io_worker();
  if (io_runtime_)
  {
    io_runtime_->reset();
  }
  command_limits_.reset();
  touch_pipeline_.reset();
  if (api_)
  {
    api_->close();
    api_.reset();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── export_state_interfaces ──────────────────────────────────────────────────

auto Revo3HandHardware::export_state_interfaces()
  -> std::vector<hardware_interface::StateInterface>
{
  REVO3_LOG_INFO("export_state_interfaces invoked");
  std::vector<hardware_interface::StateInterface> ifaces;
  ifaces.reserve(
    kJointCount * 4 +
    Revo3TouchPipeline::kModuleSlotCount * Revo3TouchPipeline::kStateInterfaceCount);

  for (std::size_t i = 0; i < kJointCount; ++i)
  {
    const auto & name = joint_names_[i];
    ifaces.emplace_back(name, hardware_interface::HW_IF_POSITION,  &hw_state_positions_[i]);
    ifaces.emplace_back(name, hardware_interface::HW_IF_VELOCITY,  &hw_state_velocities_[i]);
    ifaces.emplace_back(name, "current",                           &hw_state_currents_[i]);
    ifaces.emplace_back(name, "motor_state",                       &hw_state_motor_states_[i]);
  }

  touch_pipeline_.append_state_interfaces(ifaces);
  return ifaces;
}

// ── export_command_interfaces ────────────────────────────────────────────────

auto Revo3HandHardware::export_command_interfaces()
  -> std::vector<hardware_interface::CommandInterface>
{
  REVO3_LOG_INFO("export_command_interfaces invoked");
  std::vector<hardware_interface::CommandInterface> ifaces;
  ifaces.reserve(kJointCount * 5);

  for (std::size_t i = 0; i < kJointCount; ++i)
  {
    const auto & name = joint_names_[i];
    ifaces.emplace_back(name, hardware_interface::HW_IF_POSITION, &hw_cmd_positions_[i]);
    ifaces.emplace_back(name, hardware_interface::HW_IF_VELOCITY, &hw_cmd_velocities_[i]);
    ifaces.emplace_back(name, hardware_interface::HW_IF_EFFORT,   &hw_cmd_feedforward_currents_ma_[i]);
    ifaces.emplace_back(name, "kp",                               &hw_cmd_kp_[i]);
    ifaces.emplace_back(name, "kd",                               &hw_cmd_kd_[i]);
  }
  return ifaces;
}

auto Revo3HandHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
  -> hardware_interface::return_type
{
  const std::array<const char *, 5> names = {
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT, "kp", "kd"};
  const auto count_claims =
    [this](const std::vector<std::string> & interfaces, const char * name)
    {
      return static_cast<std::size_t>(std::count_if(
          joint_names_.begin(), joint_names_.end(),
          [&interfaces, name](const std::string & joint)
          {
            const auto key = joint + "/" + name;
            return std::find(interfaces.begin(), interfaces.end(), key) != interfaces.end();
          }));
    };

  std::array<std::size_t, 5> starts{};
  std::size_t stopped = 0;
  for (std::size_t i = 0; i < names.size(); ++i)
  {
    starts[i] = count_claims(start_interfaces, names[i]);
    stopped += count_claims(stop_interfaces, names[i]);
  }
  const auto started = std::accumulate(starts.begin(), starts.end(), std::size_t{0});
  if (started == 0 && stopped == 0)
  {
    command_mode_switch_prepared_.store(false, std::memory_order_release);
    return hardware_interface::return_type::OK;
  }

  MotorCommandMode mode = MotorCommandMode::kNone;
  if (starts[0] == kJointCount && started == kJointCount)
  {
    mode = MotorCommandMode::kPosition;
  }
  else if (std::all_of(
      starts.begin(), starts.end(),
      [](std::size_t count) {return count == kJointCount;}))
  {
    mode = MotorCommandMode::kMit;
  }
  else if (started != 0)
  {
    REVO3_LOG_ERROR(
      "Unsupported command interfaces: got %zu; expected %zu position or %zu MIT",
      started, kJointCount, kJointCount * names.size());
    command_mode_switch_prepared_.store(false, std::memory_order_release);
    return hardware_interface::return_type::ERROR;
  }

  prepared_command_mode_.store(mode, std::memory_order_relaxed);
  command_mode_switch_prepared_.store(true, std::memory_order_release);
  return hardware_interface::return_type::OK;
}

auto Revo3HandHardware::perform_command_mode_switch(
  const std::vector<std::string> & /*start_interfaces*/,
  const std::vector<std::string> & /*stop_interfaces*/)
  -> hardware_interface::return_type
{
  if (!command_mode_switch_prepared_.exchange(false, std::memory_order_acq_rel))
  {
    return hardware_interface::return_type::OK;
  }
  const auto mode = prepared_command_mode_.load(std::memory_order_relaxed);
  if (io_runtime_)
  {
    io_runtime_->set_command_mode(mode);
  }
  const char * name = mode == MotorCommandMode::kPosition ? "position" :
    mode == MotorCommandMode::kMit ? "MIT" : "none";
  REVO3_LOG_INFO("Motor SDK command mode switched to %s", name);
  return hardware_interface::return_type::OK;
}
// ── read ─────────────────────────────────────────────────────────────────────

auto Revo3HandHardware::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  -> hardware_interface::return_type
{
  if (!io_runtime_ || !io_runtime_->is_running())
  {
    cycle_errors_.failure(info_.name + " read runtime", "unavailable",
      "asynchronous I/O is not configured", true);
    return hardware_interface::return_type::ERROR;
  }

  // Always copy the newest completely published snapshot. If the I/O worker has
  // not completed a newer SDK call, the preceding coherent state is returned;
  // received_at_ns makes that repetition visible instead of blocking read().
  IoRuntime::MotorSample sample{};
  if (!io_runtime_->read_motor_state(sample))
  {
    cycle_errors_.failure(info_.name + " read snapshot", "unavailable",
      "no motor snapshot is available", true);
    return hardware_interface::return_type::ERROR;
  }
  const auto now_ns = IoRuntime::steady_now_ns();
  const bool stale = now_ns < sample.received_at_ns ||
    now_ns - sample.received_at_ns > motor_state_timeout_ns_;
  if (stale && !motor_state_stale_reported_)
  {
    REVO3_LOG_WARN(
      "read: newest motor snapshot is stale (age=%.3f ms, warning limit=%.3f ms); "
      "continuing with the last complete snapshot while the I/O worker retries",
      now_ns >= sample.received_at_ns ?
      static_cast<double>(now_ns - sample.received_at_ns) / 1.0e6 : 0.0,
      static_cast<double>(motor_state_timeout_ns_) / 1.0e6);
    motor_state_stale_reported_ = true;
  }
  else if (!stale && motor_state_stale_reported_)
  {
    REVO3_LOG_INFO("read: motor snapshot updates resumed");
    motor_state_stale_reported_ = false;
  }

  for (std::size_t i = 0; i < kJointCount; ++i)
  {
    const double direction = joint_sign(i, mpr_joint_sign_);
    hw_state_positions_[i] = direction * static_cast<double>(sample.positions[i]) * kDegToRad;
    hw_state_velocities_[i] = direction * static_cast<double>(sample.velocities[i]) * kRpmToRadS;
    hw_state_currents_[i] = static_cast<double>(sample.currents[i]) * kMilliampToAmp;
    hw_state_motor_states_[i] = static_cast<double>(sample.operating_states[i]);
  }
  touch_pipeline_.update_exported_state();
  cycle_errors_.recovered(info_.name + " read runtime");
  cycle_errors_.recovered(info_.name + " read snapshot");
  return hardware_interface::return_type::OK;
}

// ── write ────────────────────────────────────────────────────────────────────

auto Revo3HandHardware::clamp_position_command(std::size_t index, double position_deg) -> double
{
  if (!command_limits_)
  {
    position_limit_warning_active_[index] = false;
    return position_deg;
  }

  const double minimum = command_limits_->min_position_deg[index];
  const double maximum = command_limits_->max_position_deg[index];
  const double clamped = std::clamp(position_deg, minimum, maximum);
  const double excess_deg = std::abs(position_deg - clamped);
  const bool outside_tolerance = excess_deg > kPositionLimitToleranceDeg;
  if (outside_tolerance && !position_limit_warning_active_[index])
  {
    REVO3_LOG_WARN(
      "joint[%zu]=%s position command %.6f deg saturated to %.6f deg "
      "within device limits [%.6f, %.6f]; excess=%.6f deg tolerance=%.3f deg",
      index, joint_names_[index].c_str(), position_deg, clamped, minimum, maximum,
      excess_deg, kPositionLimitToleranceDeg);
  }
  position_limit_warning_active_[index] = outside_tolerance;
  return clamped;
}

auto Revo3HandHardware::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  -> hardware_interface::return_type
{
  if (!io_runtime_ || !io_runtime_->is_running())
  {
    cycle_errors_.failure(info_.name + " write runtime", "unavailable",
      "asynchronous I/O is not configured", true);
    return hardware_interface::return_type::ERROR;
  }

  IoRuntime::MotorCommand outbound{};
  for (std::size_t i = 0; i < kJointCount; ++i)
  {
    const double direction = joint_sign(i, mpr_joint_sign_);
    const double position_deg = direction * hw_cmd_positions_[i] * kRadToDeg;
    const double velocity_rpm = direction * hw_cmd_velocities_[i] * kRadSToRpm;
    const double current_ma = direction * hw_cmd_feedforward_currents_ma_[i];
    const double kp = hw_cmd_kp_[i];
    const double kd = hw_cmd_kd_[i];

    if (!std::isfinite(position_deg) || !std::isfinite(velocity_rpm) ||
      !std::isfinite(current_ma) || !std::isfinite(kp) || !std::isfinite(kd))
    {
      cycle_errors_.failure(info_.name + " nonfinite command", std::to_string(i),
        logging::format_string(
        "write rejected: joint[%zu]=%s MIT command contains NaN/Inf",
        i, joint_names_[i].c_str()));
      return hardware_interface::return_type::ERROR;
    }
    if (kp < 0.0 || kd < 0.0)
    {
      cycle_errors_.failure(info_.name + " negative gains", std::to_string(i),
        logging::format_string(
        "write rejected: joint[%zu]=%s gains must be non-negative (kp=%.6f kd=%.6f)",
        i, joint_names_[i].c_str(), kp, kd));
      return hardware_interface::return_type::ERROR;
    }

    const double min_speed_rpm = -max_command_velocity_rpm_;
    const double limited_velocity_rpm =
      std::clamp(velocity_rpm, min_speed_rpm, max_command_velocity_rpm_);
    const bool outside_tolerance =
      std::abs(velocity_rpm - limited_velocity_rpm) > kSpeedLimitToleranceRpm;
    if (outside_tolerance && !clamp_velocity_commands_)
    {
      cycle_errors_.failure(info_.name + " velocity rejected", std::to_string(i),
        logging::format_string(
        "write rejected: joint[%zu]=%s velocity=%.6f rpm outside YAML limits [%.6f, %.6f]",
        i, joint_names_[i].c_str(), velocity_rpm,
        min_speed_rpm, max_command_velocity_rpm_));
      return hardware_interface::return_type::ERROR;
    }
    if (outside_tolerance && !velocity_limit_warning_active_[i])
    {
      REVO3_LOG_WARN(
        "joint[%zu]=%s velocity command %.6f rpm saturated to %.6f rpm "
        "within YAML limits [%.6f, %.6f]",
        i, joint_names_[i].c_str(), velocity_rpm, limited_velocity_rpm,
        min_speed_rpm, max_command_velocity_rpm_);
    }
    velocity_limit_warning_active_[i] = outside_tolerance;
    if (command_limits_)
    {
      const double current_limit_ma = effective_current_limit(*command_limits_, i);
      if (std::abs(current_ma) > current_limit_ma + kCurrentLimitToleranceMa)
      {
        cycle_errors_.failure(info_.name + " current rejected", std::to_string(i),
          logging::format_string(
            "write rejected: joint[%zu]=%s feed-forward current=%.6f mA exceeds %.6f mA",
            i, joint_names_[i].c_str(), current_ma, current_limit_ma));
        return hardware_interface::return_type::ERROR;
      }
    }

    outbound.values.kp[i] = static_cast<float>(kp);
    outbound.values.kd[i] = static_cast<float>(kd);
    outbound.values.positions[i] =
      static_cast<float>(clamp_position_command(i, position_deg));
    outbound.values.velocities[i] = static_cast<float>(limited_velocity_rpm);
    outbound.values.feedforward_currents_ma[i] = static_cast<float>(current_ma);
  }

  // Latest-value semantics: this publication atomically supersedes any command
  // the I/O worker has not consumed yet; no stale command backlog is created.
  if (!io_runtime_->command_path_healthy())
  {
    cycle_errors_.failure(info_.name + " write recovery", "unavailable",
      "asynchronous SDK I/O requires lifecycle recovery", true);
    return hardware_interface::return_type::ERROR;
  }
  io_runtime_->submit_command(std::move(outbound));
  for (const auto * operation : {"write runtime", "write recovery", "nonfinite command",
    "negative gains", "velocity rejected", "current rejected"})
  {
    cycle_errors_.recovered(info_.name + " " + operation);
  }

  return hardware_interface::return_type::OK;
}

}  // namespace revo3_driver

PLUGINLIB_EXPORT_CLASS(revo3_driver::Revo3HandHardware, hardware_interface::SystemInterface)
