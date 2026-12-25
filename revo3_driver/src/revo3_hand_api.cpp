// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0

#include "revo3_driver/revo3_hand_api.hpp"

#include <algorithm>
#include <filesystem>
#include <iterator>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <typeinfo>
#include <vector>

#include <revo3/revo3.hpp>

#include "revo3_driver/logger_macros.hpp"

namespace revo3_driver
{
namespace
{

auto to_sdk_log_level(Revo3LogLevel level) -> LogLevel
{
  switch (level)
  {
    case Revo3LogLevel::kError: return LOG_LEVEL_ERROR;
    case Revo3LogLevel::kWarn: return LOG_LEVEL_WARN;
    case Revo3LogLevel::kInfo: return LOG_LEVEL_INFO;
    case Revo3LogLevel::kDebug: return LOG_LEVEL_DEBUG;
    case Revo3LogLevel::kTrace: return LOG_LEVEL_TRACE;
  }
  return LOG_LEVEL_INFO;
}

auto to_sdk_protocol(Revo3Protocol protocol) -> revo3::ProtocolType
{
  switch (protocol)
  {
    case Revo3Protocol::kAuto: return revo3::ProtocolType::Auto;
    case Revo3Protocol::kModbus: return revo3::ProtocolType::Modbus;
    case Revo3Protocol::kCanFd: return revo3::ProtocolType::CanFd;
  }
  return revo3::ProtocolType::Auto;
}

TouchRegion to_driver_touch_region(revo3::TouchRegion region)
{
  switch (region)
  {
    case revo3::TouchRegion::Fingertip: return TouchRegion::kFingertip;
    case revo3::TouchRegion::FingerPad: return TouchRegion::kFingerPad;
    case revo3::TouchRegion::Palm: return TouchRegion::kPalm;
  }
  return TouchRegion::kUnknown;
}

TouchSignal to_driver_touch_signal(revo3::TouchSignal signal)
{
  switch (signal)
  {
    case revo3::TouchSignal::TouchPoint: return TouchSignal::kTouchPoint;
    case revo3::TouchSignal::Force3D: return TouchSignal::kForce3D;
    case revo3::TouchSignal::Torque2D: return TouchSignal::kTorque2D;
    case revo3::TouchSignal::ResultantForce: return TouchSignal::kResultantForce;
  }
  return TouchSignal::kUnknown;
}

revo3::TouchRegion to_sdk_touch_region(TouchRegion region)
{
  switch (region)
  {
    case TouchRegion::kFingertip: return revo3::TouchRegion::Fingertip;
    case TouchRegion::kFingerPad: return revo3::TouchRegion::FingerPad;
    case TouchRegion::kPalm: return revo3::TouchRegion::Palm;
    case TouchRegion::kUnknown: break;
  }
  throw std::invalid_argument("touch layout contains an unknown region");
}

revo3::TouchSignal to_sdk_touch_signal(TouchSignal signal)
{
  switch (signal)
  {
    case TouchSignal::kTouchPoint: return revo3::TouchSignal::TouchPoint;
    case TouchSignal::kForce3D: return revo3::TouchSignal::Force3D;
    case TouchSignal::kTorque2D: return revo3::TouchSignal::Torque2D;
    case TouchSignal::kResultantForce: return revo3::TouchSignal::ResultantForce;
    case TouchSignal::kUnknown: break;
  }
  throw std::invalid_argument("touch layout contains an unknown signal");
}

TouchSampleState to_driver_touch_sample_state(revo3::TouchSampleState state)
{
  switch (state)
  {
    case revo3::TouchSampleState::Valid: return TouchSampleState::kValid;
    case revo3::TouchSampleState::Disabled: return TouchSampleState::kDisabled;
    case revo3::TouchSampleState::NotSampled: return TouchSampleState::kNotSampled;
    case revo3::TouchSampleState::ReadFailed: return TouchSampleState::kReadFailed;
    case revo3::TouchSampleState::Unavailable: return TouchSampleState::kUnavailable;
    case revo3::TouchSampleState::WarmingUp: return TouchSampleState::kWarmingUp;
    case revo3::TouchSampleState::SensorFault: return TouchSampleState::kSensorFault;
  }
  return TouchSampleState::kUnknown;
}

Revo3Api::SampleTimestamp to_driver_timestamp(const CRevo3SampleTimestamp & value)
{
  return {value.sec, value.nsec, static_cast<uint8_t>(value.clock)};
}

/// Validate a public module_id before passing it to an SDK parameter named
/// module_index. In SDK 2.0 that parameter takes the public module_id itself,
/// not the position in TouchLayout::modules. This matters for sparse layouts.
/// -1 retains the documented "all modules" meaning.
auto resolve_touch_module_selector(
  const revo3::Hand & hand, std::optional<uint16_t> module_id) -> std::optional<int>
{
  if (!module_id)
  {
    return -1;  // The SDK convention for all modules.
  }

  const auto layout = hand.touch().layout();
  for (std::size_t index = 0; index < layout.modules.size(); ++index)
  {
    if (layout.modules[index].module_id == *module_id)
    {
      return static_cast<int>(*module_id);
    }
  }

  REVO3_LOG_ERROR("Touch module_id=%u is not present in the current layout", *module_id);
  return std::nullopt;
}

auto resolved_port(const std::string & port) -> std::string
{
  if (port.empty())
  {
    return {};
  }

  std::error_code ec;
  if (std::filesystem::is_symlink(port, ec))
  {
    const auto canonical = std::filesystem::canonical(port, ec);
    if (!ec)
    {
      return canonical.string();
    }
  }
  return port;
}

}  // namespace

auto log_level_to_string(Revo3LogLevel level) -> std::string
{
  switch (level)
  {
    case Revo3LogLevel::kError: return "error";
    case Revo3LogLevel::kWarn: return "warn";
    case Revo3LogLevel::kInfo: return "info";
    case Revo3LogLevel::kDebug: return "debug";
    case Revo3LogLevel::kTrace: return "trace";
  }
  return "info";
}

struct Revo3Api::Impl
{
  DriverConfig config{};
  std::optional<revo3::Manager> manager;
  std::optional<revo3::Hand> hand;
  std::optional<revo3::ServoSession> servo;
  std::optional<ConnectionInfo> connection;

  mutable std::mutex error_mutex;
  mutable std::optional<SdkErrorInfo> last_error;
  mutable logging::RepeatedErrorLog errors;

  auto clear_last_error() const -> void
  {
    std::lock_guard<std::mutex> lock(error_mutex);
    last_error.reset();
  }

  auto record_sdk_error(const char * operation, const std::exception & error) const -> void
  {
    // A non-SDK exception must not leave an older SdkError looking like the
    // result of the operation that just failed.
    clear_last_error();
    const auto * sdk_error = dynamic_cast<const revo3::SdkError *>(&error);
    if (sdk_error == nullptr)
    {
      errors.failure(operation, typeid(error).name(),
        logging::format_string("port=%s slave=%u exception=%s",
          config.transport.port.c_str(), config.slave_id, error.what()));
      return;
    }

    SdkErrorInfo info{};
    info.operation = operation;
    info.code = static_cast<SdkErrorCode>(sdk_error->code());
    info.operation_effect =
      static_cast<OperationEffect>(sdk_error->operation_effect());
    info.recovery_requirement =
      static_cast<RecoveryRequirement>(sdk_error->recovery_requirement());
    info.retryable = sdk_error->retryable();
    info.message = sdk_error->what();
    info.low_level_cause = sdk_error->low_level_cause();

    const auto signature = logging::format_string("%u/%u/%u/%u",
      static_cast<unsigned>(info.code), static_cast<unsigned>(info.operation_effect),
      static_cast<unsigned>(info.recovery_requirement), unsigned(info.retryable));
    errors.failure(operation, signature, logging::format_string(
      "port=%s slave=%u code=%u effect=%u recovery=%u retryable=%s message=%s cause=%s",
      config.transport.port.c_str(), config.slave_id,
      static_cast<unsigned>(info.code), static_cast<unsigned>(info.operation_effect),
      static_cast<unsigned>(info.recovery_requirement), info.retryable ? "true" : "false",
      info.message.c_str(), info.low_level_cause ? info.low_level_cause->c_str() : "none"));

    std::lock_guard<std::mutex> lock(error_mutex);
    last_error = std::move(info);
  }

  // Reused buffers avoid heap allocation in the ros2_control write loop.
  std::vector<float> positions = std::vector<float>(kJointCount);
  std::vector<float> velocities = std::vector<float>(kJointCount);
  std::vector<float> kp = std::vector<float>(kJointCount);
  std::vector<float> kd = std::vector<float>(kJointCount);
  std::vector<float> feedforward = std::vector<float>(kJointCount);

  [[nodiscard]] auto matches(uint8_t slave_id) const -> bool
  {
    return hand && hand->is_open() && connection &&
      (slave_id == 0 || connection->slave_id == slave_id);
  }
};

Revo3Api::Revo3Api() : impl_(std::make_unique<Impl>())
{
  configure(DriverConfig{});
}

Revo3Api::Revo3Api(const DriverConfig & config) : impl_(std::make_unique<Impl>())
{
  configure(config);
}

Revo3Api::~Revo3Api() = default;
Revo3Api::Revo3Api(Revo3Api &&) noexcept = default;
auto Revo3Api::operator=(Revo3Api &&) noexcept -> Revo3Api & = default;


auto Revo3Api::configure(const DriverConfig & config) -> void
{
  if (!impl_)
  {
    impl_ = std::make_unique<Impl>();
  }
  close();
  impl_->config = config;
  impl_->clear_last_error();
  revo3::init_logging(to_sdk_log_level(config.log_level));
}

auto Revo3Api::last_sdk_error() const -> std::optional<SdkErrorInfo>
{
  if (!impl_)
  {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> lock(impl_->error_mutex);
  return impl_->last_error;
}

auto Revo3Api::open() -> bool
{
  if (!impl_)
  {
    return false;
  }

  close();

  try
  {
    // Log the loaded binary's version, not just the vendored header version.
    // LD_LIBRARY_PATH can otherwise select another SDK at runtime and make a
    // firmware-compatibility failure look like a driver regression.
    const auto sdk_version = revo3::api_version();
    REVO3_LOG_INFO(
      "BrainCo Revo3 SDK: version=%s api=%u semantic=%u.%u.%u",
      sdk_version.version.c_str(), sdk_version.encoded,
      sdk_version.major, sdk_version.minor, sdk_version.patch);

    impl_->manager.emplace();

    revo3::DiscoveryOptions options{};
    options.scan_all = impl_->config.transport.auto_detect &&
      !impl_->config.transport.auto_detect_quick;
    options.protocol = to_sdk_protocol(impl_->config.transport.protocol);
    options.slave_id = impl_->config.slave_id;
    options.modbus_baudrate = impl_->config.transport.data_baudrate;
    options.canfd_data_baudrate = impl_->config.transport.data_baudrate;
    options.broadcast = true;

    const auto & configured_hint = impl_->config.transport.auto_detect &&
      !impl_->config.transport.auto_detect_port.empty() ?
      impl_->config.transport.auto_detect_port : impl_->config.transport.port;
    options.port = resolved_port(configured_hint);

    const auto devices = impl_->manager->discover(options);
    const auto found = std::find_if(
      devices.begin(), devices.end(),
      [this](const revo3::DetectedDevice & device)
      {
        const auto requested = to_sdk_protocol(impl_->config.transport.protocol);
        const bool protocol_matches = requested == revo3::ProtocolType::Auto ||
          device.protocol_type == requested;
        return protocol_matches &&
          (impl_->config.slave_id == 0 || device.slave_id == impl_->config.slave_id);
      });

    if (found == devices.end())
    {
      REVO3_LOG_ERROR(
        "No Revo3 device found: port=%s nominal_baudrate=%u data_baudrate=%u "
        "slave_id=%u",
        options.port.c_str(), impl_->config.transport.nominal_baudrate,
        impl_->config.transport.data_baudrate, options.slave_id);
      close();
      return false;
    }

    const revo3::DetectedDevice detected = *found;
    impl_->hand.emplace(impl_->manager->connect(detected));
    impl_->connection = ConnectionInfo{
      detected.port_name, detected.nominal_baudrate_bps, detected.slave_id};
    impl_->config.slave_id = detected.slave_id;

    REVO3_LOG_INFO(
      "Revo3 connected: port=%s nominal_baudrate=%u data_baudrate=%u slave_id=%u",
      detected.port_name.c_str(), detected.nominal_baudrate_bps,
      detected.data_baudrate_bps, detected.slave_id);
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("open", error);
    close();
    return false;
  }
}

auto Revo3Api::close() -> void
{
  if (!impl_)
  {
    return;
  }

  (void)stop_servo();

  if (impl_->hand)
  {
    try
    {
      if (impl_->hand->is_open())
      {
        impl_->hand->close();
      }
    }
    catch (const std::exception & error)
    {
      impl_->record_sdk_error("hand close", error);
    }
    impl_->hand.reset();
  }

  if (impl_->manager)
  {
    try
    {
      if (impl_->manager->is_open())
      {
        impl_->manager->close();
      }
    }
    catch (const std::exception & error)
    {
      impl_->record_sdk_error("manager close", error);
    }
    impl_->manager.reset();
  }
  impl_->connection.reset();
}

auto Revo3Api::is_open() const -> bool
{
  return impl_ && impl_->hand && impl_->hand->is_open();
}
auto Revo3Api::start_servo(uint8_t slave_id) -> bool
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return false;
  }

  (void)stop_servo();
  try
  {
    impl_->servo.emplace(impl_->hand->motion().open_servo());
    if (impl_->servo->state() != revo3::ServoSessionState::Active)
    {
      REVO3_LOG_ERROR("New Revo3 servo session is not active");
      impl_->servo.reset();
      return false;
    }
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("open servo", error);
    impl_->servo.reset();
    return false;
  }
}

auto Revo3Api::stop_servo() -> bool
{
  if (!impl_ || !impl_->servo)
  {
    return true;
  }

  bool success = true;
  try
  {
    impl_->servo->close();
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("servo close", error);
    success = false;
  }
  impl_->servo.reset();
  return success;
}

auto Revo3Api::servo_state() const -> std::optional<ServoSessionState>
{
  if (!impl_ || !impl_->servo)
  {
    return std::nullopt;
  }

  try
  {
    switch (impl_->servo->state())
    {
      case revo3::ServoSessionState::Active: return ServoSessionState::kActive;
      case revo3::ServoSessionState::Expired: return ServoSessionState::kExpired;
      case revo3::ServoSessionState::Closed: return ServoSessionState::kClosed;
    }
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("servo state", error);
  }
  return std::nullopt;
}

auto Revo3Api::fetch_device_info(uint8_t slave_id, DeviceInfoData & out) const -> bool
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return false;
  }

  try
  {
    // Discovery can leave the connected Hand with only basic identification
    // fields cached. Refresh the full descriptors before querying capabilities,
    // especially the motor/touch component inventories used for diagnostics.
    revo3::DeviceInfo device{};
    try
    {
      device = impl_->hand->refresh_device_info();
    }
    catch (const std::exception & error)
    {
      // Some firmware does not implement every extended descriptor register.
      // Preserve usable discovery data instead of failing the whole configure.
      REVO3_LOG_WARN(
        "Failed to refresh Revo3 device descriptor; using cached data: %s", error.what());
      device = impl_->hand->device_info();
    }

    revo3::FirmwareInfo firmware{};
    try
    {
      firmware = impl_->hand->refresh_firmware_info();
    }
    catch (const std::exception & error)
    {
      REVO3_LOG_WARN(
        "Failed to refresh Revo3 firmware descriptor; using cached data: %s", error.what());
      firmware = impl_->hand->firmware_info();
    }

    out.device_type = static_cast<uint8_t>(device.model);
    out.hand_side = static_cast<uint8_t>(device.hand_side);
    out.serial_number = device.serial_number;
    out.firmware_version = firmware.controller_firmware_version;
    out.hardware_version = device.hardware_revision;
    out.motor_serial_numbers = device.motor_serial_numbers;
    out.touch_serial_numbers = device.touch_serial_numbers;
    out.motor_firmware_versions = firmware.motor_firmware_versions;
    out.touch_firmware_versions = firmware.touch_firmware_versions;
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("device information", error);
    return false;
  }
}

auto Revo3Api::get_joint_layout(uint8_t slave_id) const
  -> std::optional<JointLayoutData>
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return std::nullopt;
  }

  try
  {
    const auto layout = impl_->hand->joint_layout();
    if (!layout)
    {
      REVO3_LOG_ERROR("Connected Revo3 did not report a JointLayout");
      return std::nullopt;
    }
    return JointLayoutData{layout->layout_id, layout->version, layout->joint_count};
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("joint layout", error);
    return std::nullopt;
  }
}

auto Revo3Api::get_health(uint8_t slave_id) const -> std::optional<HealthData>
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return std::nullopt;
  }

  try
  {
    const auto snapshot = impl_->hand->health().snapshot();
    HealthData result{};
    result.system_state = snapshot.system_state;
    result.system_error_code = snapshot.system_error_code;
    result.safety_state = static_cast<SafetyState>(snapshot.safety_state);
    result.motor_fault_codes = snapshot.motor_fault_codes;
    result.faulted_motor_count = snapshot.faulted_motor_count;
    result.current_ma = snapshot.current_ma;
    result.voltage_v = snapshot.voltage_v;
    result.power_w = snapshot.power_w;
    result.temperature_c = snapshot.temperature_c;
    result.observed_at = to_driver_timestamp(snapshot.observed_at);
    impl_->errors.recovered("health snapshot");
    return result;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("health snapshot", error);
    return std::nullopt;
  }
}

auto Revo3Api::get_command_limits(uint8_t slave_id) const
  -> std::optional<CommandLimitsData>
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return std::nullopt;
  }

  try
  {
    const auto config = impl_->hand->config().snapshot();
    CommandLimitsData result{};
    result.joint_protect_current_ma = config.joint_protect_current_ma;
    result.min_position_deg = config.joint_min_position_deg;
    result.max_position_deg = config.joint_max_position_deg;
    result.min_speed_rpm = config.joint_min_speed_rpm;
    result.max_speed_rpm = config.joint_max_speed_rpm;
    return result;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("device config snapshot", error);
    return std::nullopt;
  }
}

auto Revo3Api::get_motor_status(uint8_t slave_id) const -> std::optional<MotorStatus>
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return std::nullopt;
  }

  try
  {
    // The vendor SDK owns the Modbus/CAN FD register mapping and returns one
    // coherent 21-motor snapshot. Do not replace this with independent reads
    // unless the SDK provides a timestamped split-read API: independently read
    // position, current, and operating-state arrays may describe different instants.
    const auto snapshot = impl_->hand->state().snapshot();
    MotorStatus result{};
    std::copy(std::begin(snapshot.motors.positions_deg),
      std::end(snapshot.motors.positions_deg), result.positions.begin());
    std::copy(std::begin(snapshot.motors.velocities_rpm),
      std::end(snapshot.motors.velocities_rpm), result.velocities.begin());
    std::copy(std::begin(snapshot.motors.currents_ma),
      std::end(snapshot.motors.currents_ma), result.currents.begin());
    std::copy(std::begin(snapshot.motors.operating_states),
      std::end(snapshot.motors.operating_states), result.operating_states.begin());
    result.timestamp = to_driver_timestamp(snapshot.timestamp);
    impl_->errors.recovered("state snapshot");
    return result;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("state snapshot", error);
    return std::nullopt;
  }
}

auto Revo3Api::send_mit_command(uint8_t slave_id, const MitCommand & cmd) -> bool
{
  if (!impl_ || !impl_->matches(slave_id) || !impl_->servo)
  {
    return false;
  }

  try
  {
    std::copy(cmd.positions.begin(), cmd.positions.end(), impl_->positions.begin());
    std::copy(cmd.velocities.begin(), cmd.velocities.end(), impl_->velocities.begin());
    std::copy(cmd.kp.begin(), cmd.kp.end(), impl_->kp.begin());
    std::copy(cmd.kd.begin(), cmd.kd.end(), impl_->kd.begin());
    std::copy(cmd.feedforward_currents_ma.begin(), cmd.feedforward_currents_ma.end(),
      impl_->feedforward.begin());
    impl_->servo->send_mit(
      impl_->positions, impl_->velocities, impl_->kp, impl_->kd, impl_->feedforward);
    impl_->errors.recovered("send MIT");
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("send MIT", error);
    return false;
  }
}

auto Revo3Api::send_position_command(
  uint8_t slave_id, const std::array<float, kJointCount> & positions_deg) -> bool
{
  if (!impl_ || !impl_->matches(slave_id) || !impl_->servo)
  {
    return false;
  }

  try
  {
    std::copy(positions_deg.begin(), positions_deg.end(), impl_->positions.begin());
    impl_->servo->send_position(impl_->positions);
    impl_->errors.recovered("send position");
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("send position", error);
    return false;
  }
}

auto Revo3Api::clear_motor_errors(uint8_t slave_id) -> bool
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return false;
  }
  try
  {
    impl_->hand->health().clear_motor_faults();
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("clear motor faults", error);
    return false;
  }
}

auto Revo3Api::set_auto_clear_motor_error(uint8_t slave_id, bool enabled) -> bool
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return false;
  }
  try
  {
    impl_->hand->config().set_auto_clear_motor_faults(enabled);
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("set auto-clear motor faults", error);
    return false;
  }
}

auto Revo3Api::get_auto_clear_motor_error(uint8_t slave_id) const -> std::optional<bool>
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return std::nullopt;
  }
  try
  {
    return impl_->hand->config().snapshot().auto_clear_motor_faults_enabled;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("get auto-clear motor faults", error);
    return std::nullopt;
  }
}

// Touch sensing ---------------------------------------------------------------

// Convert SDK-owned vectors into driver-owned records so the public header does
// not expose vendor ABI types to ROS and application code.
auto Revo3Api::get_touch_layout(uint8_t slave_id) const -> std::optional<TouchLayout>
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return std::nullopt;
  }

  try
  {
    const auto sdk_layout = impl_->hand->touch().layout();
    TouchLayout result{};
    result.regions.reserve(sdk_layout.regions.size());
    for (const auto & sdk_region : sdk_layout.regions)
    {
      TouchRegionLayout region{};
      region.region = to_driver_touch_region(sdk_region.region);
      region.module_ids = sdk_region.module_ids;
      result.regions.push_back(std::move(region));
    }
    result.modules.reserve(sdk_layout.modules.size());
    for (const auto & sdk_module : sdk_layout.modules)
    {
      TouchModuleLayout module{};
      module.module_id = sdk_module.module_id;
      module.region = to_driver_touch_region(sdk_module.region);
      module.region_index = sdk_module.region_index;
      module.point_count = sdk_module.point_count;
      module.layout_id = sdk_module.layout_id;
      module.signals.reserve(sdk_module.signals.size());
      for (const auto signal : sdk_module.signals)
      {
        module.signals.push_back(to_driver_touch_signal(signal));
      }
      result.modules.push_back(std::move(module));
    }
    return result;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("touch layout", error);
    return std::nullopt;
  }
}

auto Revo3Api::set_touch_layout(uint8_t slave_id, const TouchLayout & layout) -> bool
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return false;
  }

  try
  {
    // The SDK serializes module records and reconstructs region grouping from
    // each module region when the layout is subsequently read back.
    revo3::TouchLayout sdk_layout{};
    sdk_layout.modules.reserve(layout.modules.size());
    for (const auto & module : layout.modules)
    {
      revo3::TouchModuleLayout sdk_module{};
      sdk_module.module_id = module.module_id;
      sdk_module.region = to_sdk_touch_region(module.region);
      sdk_module.region_index = module.region_index;
      sdk_module.point_count = module.point_count;
      sdk_module.layout_id = module.layout_id;
      sdk_module.signals.reserve(module.signals.size());
      for (const auto signal : module.signals)
      {
        sdk_module.signals.push_back(to_sdk_touch_signal(signal));
      }
      sdk_layout.modules.push_back(std::move(sdk_module));
    }
    impl_->hand->touch().set_layout(sdk_layout);
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("set touch layout", error);
    return false;
  }
}

auto Revo3Api::get_touch_frame(uint8_t slave_id) const -> std::optional<TouchFrame>
{
  return get_touch_frame(slave_id, {});
}

auto Revo3Api::get_touch_frame(
  uint8_t slave_id, const std::vector<std::uint8_t> & module_ids) const -> std::optional<TouchFrame>
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return std::nullopt;
  }

  try
  {
    const auto touch = impl_->hand->touch();
    const auto sdk_frame = module_ids.empty() ? touch.snapshot() : touch.snapshot(module_ids);
    TouchFrame result{};
    result.sequence = sdk_frame.sequence;
    result.timestamp = to_driver_timestamp(sdk_frame.timestamp);
    result.modules.reserve(sdk_frame.modules.size());
    for (const auto & sdk_module : sdk_frame.modules)
    {
      TouchModuleData module{};
      module.module_id = sdk_module.module_id;
      module.region = to_driver_touch_region(sdk_module.region);
      module.region_index = sdk_module.region_index;
      module.layout_id = sdk_module.layout_id;
      module.sample_state = to_driver_touch_sample_state(sdk_module.sample_state);
      if (module.sample_state == TouchSampleState::kValid && !sdk_module.points.empty())
      {
        module.points = sdk_module.points;
      }
      module.has_regional_forces = sdk_module.has_regional_forces;
      module.regional_forces_mn = sdk_module.regional_forces_mn;
      module.has_force3d = sdk_module.has_force3d;
      module.force3d = {
        sdk_module.force3d.x, sdk_module.force3d.y, sdk_module.force3d.z};
      module.has_torque2d = sdk_module.has_torque2d;
      module.torque2d = {sdk_module.torque2d.x, sdk_module.torque2d.y};
      module.has_resultant_force = sdk_module.has_resultant_force;
      module.resultant_force_mn = sdk_module.resultant_force_mn;

      module.has_diagnostics = sdk_module.has_diagnostics;
      module.module_status_raw = sdk_module.diagnostics.module_status_raw;
      module.sensor_fault_code_raw = sdk_module.diagnostics.sensor_fault_code_raw;
      result.modules.push_back(std::move(module));
    }
    impl_->errors.recovered("touch frame");
    return result;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("touch frame", error);
    return std::nullopt;
  }
}

auto Revo3Api::configure_touch_force_output(uint8_t slave_id) -> bool
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return false;
  }
  try
  {
    auto touch = impl_->hand->touch();
    const auto layout = touch.layout();
    const auto is_family = [](const auto & module, const char * prefix)
      {
        return module.layout_id.rfind(prefix, 0) == 0;
      };

    // MT can still be left in the deprecated summary mode by older software.
    // Force PointArray internally so force_z always has point samples to sum.
    const auto has_mt = std::any_of(
      layout.modules.begin(), layout.modules.end(),
      [&is_family](const auto & module) {return is_family(module, "mt_");});
    if (has_mt)
    {
      touch.set_read_mode(revo3::TouchReadMode::PointArray);
      if (touch.read_mode() != revo3::TouchReadMode::PointArray)
      {
        REVO3_LOG_ERROR("Touch device did not remain in point-array mode");
        return false;
      }
    }

    // ADC is a diagnostic representation and is not part of the ROS driver
    // contract. Configure every MT/MX module by its public, possibly sparse ID.
    for (const auto & module : layout.modules)
    {
      if (!is_family(module, "mt_") && !is_family(module, "mx_")) continue;
      const auto module_id = static_cast<int>(module.module_id);
      touch.set_value_mode(revo3::TouchValueMode::Force, module_id);
      if (touch.value_mode(module_id) != revo3::TouchValueMode::Force)
      {
        REVO3_LOG_ERROR(
          "Touch module_id=%u did not remain in calibrated-force mode", module.module_id);
        return false;
      }
    }
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("configure touch force output", error);
    return false;
  }
}

auto Revo3Api::tare_touch(
  uint8_t slave_id, std::optional<uint16_t> module_id) -> bool
{
  if (!impl_ || !impl_->matches(slave_id))
  {
    return false;
  }
  try
  {
    const auto module_selector = resolve_touch_module_selector(*impl_->hand, module_id);
    if (!module_selector)
    {
      return false;
    }
    impl_->hand->touch().tare(*module_selector);
    return true;
  }
  catch (const std::exception & error)
  {
    impl_->record_sdk_error("touch tare", error);
    return false;
  }
}

}  // namespace revo3_driver
