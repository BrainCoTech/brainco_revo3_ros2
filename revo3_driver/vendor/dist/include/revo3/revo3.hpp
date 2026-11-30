#pragma once

#include <revo3-sdk.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace revo3 {

inline void init_logging(LogLevel level = LOG_LEVEL_INFO,
                         bool enable_file_logging = true) {
  revo3_init_logging(level, enable_file_logging);
}

struct ApiVersion {
  std::uint32_t encoded = 0;
  std::uint16_t major = 0;
  std::uint16_t minor = 0;
  std::uint16_t patch = 0;
  std::string version;
};

enum class SdkErrorCode : std::uint32_t {
  Unknown = 0,
  ConnectionFailed = 1,
  InvalidArgument = 2,
  InvalidState = 3,
  Timeout = 4,
  UnsupportedCapability = 5,
  DeviceFault = 6,
  Internal = 7,
  ControlConflict = 8,
};

enum class OperationEffect : std::uint32_t {
  Unknown = 0,
  NotApplied = 1,
  PartiallyApplied = 2,
  Indeterminate = 3,
};

enum class RecoveryRequirement : std::uint32_t {
  None = 0,
  Retry = 1,
  Reconnect = 2,
  OperatorAction = 3,
};

class SdkError : public std::runtime_error {
 public:
  SdkError(std::string message,
           SdkErrorCode code = SdkErrorCode::Unknown,
           OperationEffect operation_effect = OperationEffect::Unknown,
           RecoveryRequirement recovery_requirement = RecoveryRequirement::None,
           bool retryable = false,
           std::optional<std::string> low_level_cause = std::nullopt)
      : std::runtime_error(std::move(message)), code_(code),
        operation_effect_(operation_effect),
        recovery_requirement_(recovery_requirement), retryable_(retryable),
        low_level_cause_(std::move(low_level_cause)) {}

  SdkErrorCode code() const noexcept { return code_; }
  OperationEffect operation_effect() const noexcept {
    return operation_effect_;
  }
  RecoveryRequirement recovery_requirement() const noexcept {
    return recovery_requirement_;
  }
  bool retryable() const noexcept { return retryable_; }
  const std::optional<std::string> &low_level_cause() const noexcept {
    return low_level_cause_;
  }

 private:
  SdkErrorCode code_;
  OperationEffect operation_effect_;
  RecoveryRequirement recovery_requirement_;
  bool retryable_;
  std::optional<std::string> low_level_cause_;
};

namespace detail {

template <std::size_t Size>
std::string string_from(const char (&value)[Size]) {
  std::size_t length = 0;
  while (length < Size && value[length] != '\0') {
    ++length;
  }
  return std::string(value, length);
}

template <std::size_t Size>
std::optional<std::string> optional_string_from(const char (&value)[Size]) {
  auto result = string_from(value);
  if (result.empty()) {
    return std::nullopt;
  }
  return result;
}

inline SdkError sdk_error_from(const CRevo3ErrorInfo &error,
                               std::string message) {
  return SdkError(std::move(message),
                  static_cast<SdkErrorCode>(error.code),
                  static_cast<OperationEffect>(error.operation_effect),
                  static_cast<RecoveryRequirement>(error.recovery_requirement),
                  error.retryable,
                  optional_string_from(error.low_level_cause));
}

[[noreturn]] inline void throw_last_error(const char *operation) {
  CRevo3ErrorInfo error{};
  std::string message(operation);
  if (revo3_get_last_error(&error, sizeof(error)) == 0 &&
      error.message[0] != '\0') {
    message += ": ";
    message += error.message;
    throw sdk_error_from(error, std::move(message));
  }
  throw SdkError(message + " failed");
}

inline void check(int result, const char *operation) {
  if (result != 0) {
    throw_last_error(operation);
  }
}

class DeviceControl {
 public:
  explicit DeviceControl(Revo3DeviceHandle *handle) noexcept : handle_(handle) {}

  ~DeviceControl() {
    if (handle_ != nullptr) {
      revo3_device_destroy(handle_);
    }
  }

  DeviceControl(const DeviceControl &) = delete;
  DeviceControl &operator=(const DeviceControl &) = delete;

  Revo3DeviceHandle *get() const {
    if (handle_ == nullptr || closed_.load()) {
      throw SdkError("hand is closed");
    }
    return handle_;
  }

  void close() {
    if (handle_ != nullptr && !closed_.exchange(true)) {
      check(revo3_device_close(handle_), "hand close");
    }
  }

  bool is_open() const noexcept {
    return handle_ != nullptr && !closed_.load();
  }

 private:
  Revo3DeviceHandle *handle_;
  std::atomic<bool> closed_{false};
};

class SubscriptionControl {
 public:
  bool is_closed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return closed_;
  }

  bool wait_until(std::chrono::steady_clock::time_point deadline) {
    std::unique_lock<std::mutex> lock(mutex_);
    return closed_ || changed_.wait_until(lock, deadline, [this] { return closed_; });
  }

  void close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
    }
    changed_.notify_all();
  }

 private:
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  bool closed_ = false;
};

}  // namespace detail

inline ApiVersion api_version() {
  CRevo3ApiVersion raw{};
  detail::check(revo3_get_api_version(&raw, sizeof(raw)), "get API version");
  return ApiVersion{raw.api_version, raw.major, raw.minor, raw.patch,
                    detail::string_from(raw.version)};
}

struct DetectedDevice;

using DiscoveryCallback = std::function<bool(const DetectedDevice &device)>;

enum class ProtocolType : std::uint8_t {
  Auto = REVO3_PROTOCOL_TYPE_AUTO,
  Modbus = REVO3_PROTOCOL_TYPE_MODBUS,
  CanFd = REVO3_PROTOCOL_TYPE_CAN_FD,
};

enum class HandSide : std::uint8_t {
  Left = REVO3_HAND_SIDE_LEFT,
  Right = REVO3_HAND_SIDE_RIGHT,
  Unknown = REVO3_HAND_SIDE_UNKNOWN,
};

struct DiscoveryOptions {
  bool scan_all = false;
  std::string port;
  ProtocolType protocol = ProtocolType::Auto;
  std::uint8_t slave_id = 0;
  std::uint32_t modbus_baudrate = 0;
  std::uint32_t canfd_data_baudrate = 0;
  bool broadcast = true;
  DiscoveryCallback on_found = nullptr;
};

struct DetectedDevice {
  ProtocolType protocol_type = ProtocolType::Auto;
  std::string port_name;
  std::uint8_t slave_id = 0;
  std::uint32_t nominal_baudrate_bps = 0;
  std::uint32_t data_baudrate_bps = 0;
  Revo3Model model{};
  HandSide hand_side = HandSide::Unknown;
  std::string serial_number;
  std::string firmware_version;
  std::string hardware_revision;
};

struct DeviceInfo {
  Revo3Model model{};
  HandSide hand_side = HandSide::Unknown;
  std::string serial_number;
  std::string hardware_revision;
  std::vector<std::string> motor_serial_numbers;
  std::vector<std::string> touch_serial_numbers;
  std::string product_code;
};

struct FirmwareInfo {
  std::string controller_firmware_version;
  std::vector<std::string> motor_firmware_versions;
  std::vector<std::string> touch_firmware_versions;
};

struct JointLayout {
  std::string layout_id;
  std::uint16_t version = 0;
  std::uint16_t joint_count = 0;
};

/// @brief Status of an asynchronous write operation or motion task.
enum class OperationState : int {
  Pending = 0,        ///< Task enqueued, waiting to start
  Running = 1,        ///< Motion in progress
  Succeeded = 2,      ///< Motion completed successfully
  Cancelled = 3,      ///< Explicitly cancelled by user
  Preempted = 4,      ///< Overridden by a newer motion command
  Failed = 5,         ///< Operation failed (e.g. invalid bounds, error ack)
  Indeterminate = 6,  ///< Timeout waiting for ack; actual hardware state is unknown
};

class OperationHandle {
 public:
  OperationHandle() noexcept = default;
  explicit OperationHandle(Revo3OperationHandle *handle) noexcept
      : handle_(handle) {}

  ~OperationHandle() { reset(); }

  OperationHandle(const OperationHandle &) = delete;
  OperationHandle &operator=(const OperationHandle &) = delete;

  OperationHandle(OperationHandle &&other) noexcept
      : handle_(std::exchange(other.handle_, nullptr)) {}

  OperationHandle &operator=(OperationHandle &&other) noexcept {
    if (this != &other) {
      reset();
      handle_ = std::exchange(other.handle_, nullptr);
    }
    return *this;
  }

  OperationState state() const {
    ensure_open();
    return checked_state(revo3_operation_get_state(handle_), "motion state");
  }

  /// Transfer fraction (0..1); firmware success is reported separately by state().
  std::optional<float> progress() const {
    ensure_open();
    float value = 0.0f;
    bool available = false;
    detail::check(revo3_operation_get_progress(handle_, &value, &available),
                  "operation progress");
    return available ? std::optional<float>(value) : std::nullopt;
  }

  OperationState wait(std::chrono::milliseconds timeout) const {
    ensure_open();
    if (timeout.count() < 0) {
      throw std::invalid_argument("timeout must be non-negative");
    }
    return checked_state(
        revo3_operation_wait(handle_,
                             static_cast<std::uint64_t>(timeout.count())),
        "motion wait");
  }

  OperationState cancel() const {
    ensure_open();
    return checked_state(revo3_operation_cancel(handle_), "motion cancel");
  }

  std::optional<SdkError> error() const {
    ensure_open();
    CRevo3ErrorInfo error{};
    bool available = false;
    detail::check(revo3_operation_get_error(handle_, &error, sizeof(error),
                                             &available),
                  "motion error");
    if (!available) {
      return std::nullopt;
    }
    return detail::sdk_error_from(error, detail::string_from(error.message));
  }

  explicit operator bool() const noexcept { return handle_ != nullptr; }

 private:
  static OperationState checked_state(int state, const char *operation) {
    if (state < 0) {
      detail::throw_last_error(operation);
    }
    return static_cast<OperationState>(state);
  }

  void ensure_open() const {
    if (handle_ == nullptr) {
      throw SdkError("motion handle is closed");
    }
  }

  void reset() noexcept {
    if (handle_ != nullptr) {
      revo3_operation_destroy(handle_);
      handle_ = nullptr;
    }
  }

  Revo3OperationHandle *handle_ = nullptr;
};

struct HandState {
  CRevo3SampleTimestamp timestamp{};
  CRevo3MotorStatusData motors{};
};

enum class TouchRegion : std::uint8_t {
  Fingertip = 1,
  FingerPad = 2,
  Palm = 3,
};

enum class TouchSignal : std::uint8_t {
  TouchPoint = 1,
  Force3D = 2,
  Torque2D = 3,
  ResultantForce = 4,
};

enum class TouchSampleState : std::uint8_t {
  Valid = 1,
  Disabled = 2,
  NotSampled = 3,
  ReadFailed = 4,
  Unavailable = 5,
  WarmingUp = 6,
  SensorFault = 7,
};

struct TouchRegionLayout {
  TouchRegion region = TouchRegion::Palm;
  std::vector<std::uint16_t> module_ids;
};

struct TouchModuleLayout {
  std::uint16_t module_id = 0;
  TouchRegion region = TouchRegion::Palm;
  std::uint8_t region_index = 0;
  std::vector<TouchSignal> signals;
  std::uint16_t point_count = 0;
  std::string layout_id;
};

struct TouchLayout {
  std::vector<TouchRegionLayout> regions;
  std::vector<TouchModuleLayout> modules;
};

struct TouchForce3D {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
};

struct TouchTorque2D {
  float x = 0.0F;
  float y = 0.0F;
};

struct TouchModuleDiagnostics {
  std::uint16_t module_status_raw = 0;
  std::uint16_t sensor_fault_code_raw = 0;
};

struct TouchModuleData {
  TouchRegion region = TouchRegion::Palm;
  std::uint8_t region_index = 0;
  std::uint16_t module_id = 0;
  std::string layout_id;
  TouchSampleState sample_state = TouchSampleState::Unavailable;
  std::vector<std::uint16_t> points;
  bool has_regional_forces = false;
  std::vector<std::uint16_t> regional_forces_mn;
  bool has_force3d = false;
  bool has_torque2d = false;
  bool has_resultant_force = false;
  bool has_diagnostics = false;
  TouchForce3D force3d{};
  TouchTorque2D torque2d{};
  float resultant_force_mn = 0.0F;
  TouchModuleDiagnostics diagnostics{};
};

struct TouchFrame {
  std::uint64_t sequence = 0;
  CRevo3SampleTimestamp timestamp{};
  std::vector<TouchModuleData> modules;
};

struct HealthSnapshot {
  std::uint8_t system_state = 0;
  std::uint8_t system_error_code = 0;
  std::uint8_t safety_state = 0;
  std::array<std::uint16_t, REVO3_DEVICE_CONFIG_JOINT_COUNT>
      motor_fault_codes{};
  std::uint32_t faulted_motor_count = 0;
  std::uint16_t current_ma = 0;
  float voltage_v = 0.0F;
  float power_w = 0.0F;
  std::uint16_t temperature_c = 0;
  CRevo3SampleTimestamp observed_at{};
};

struct DeviceConfig {
  std::uint8_t slave_id = 0;
  std::uint32_t rs485_baudrate = 0;
  std::uint32_t canfd_baudrate = 0;
  bool buzzer_enabled = false;
  bool vibration_enabled = false;
  bool touch_screen_enabled = false;
  bool teaching_mode_enabled = false;
  bool software_stop_enabled = false;
  bool use_broadcast_id = false;
  bool power_on_auto_calibration_enabled = false;
  bool auto_clear_motor_faults_enabled = false;
  std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> joint_protect_current_ma{};
  std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> joint_min_position_deg{};
  std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> joint_max_position_deg{};
  std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> joint_min_speed_rpm{};
  std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> joint_max_speed_rpm{};
};

enum class Rs485Baudrate : std::uint8_t {
  Baud1Mbps = RS485_BAUDRATE_BAUD1_MBPS,
  Baud2Mbps = RS485_BAUDRATE_BAUD2_MBPS,
  Baud3Mbps = RS485_BAUDRATE_BAUD3_MBPS,
  Baud5Mbps = RS485_BAUDRATE_BAUD5_MBPS,
};

enum class CanFdBaudrate : std::uint8_t {
  Baud1Mbps = CAN_FD_BAUDRATE_BAUD1_MBPS,
  Baud2Mbps = CAN_FD_BAUDRATE_BAUD2_MBPS,
  Baud4Mbps = CAN_FD_BAUDRATE_BAUD4_MBPS,
  Baud5Mbps = CAN_FD_BAUDRATE_BAUD5_MBPS,
};

struct MotorModuleDiagnostics {
  std::array<std::uint16_t, REVO3_DEVICE_CONFIG_JOINT_COUNT> temperatures_c{};
  std::uint32_t online_mask = 0;
  std::vector<std::string> serial_numbers;
};

enum class TouchReadMode : std::uint8_t {
  PointArray = 0,
  LegacyForceSummary = 1,
};

enum class TouchValueMode : std::uint8_t {
  Adc = 0,
  Force = 2,
};

enum class TouchTareStatus : std::uint8_t {
  NotTared = 0,
  Tared = 1,
  BusyOrFailed = 2,
};

enum class FirmwareTarget : std::uint8_t {
  MainFirmware = 0,
  Image = 1,
  MotorFirmware = 2,
};

struct RuntimeOptions {
  std::chrono::milliseconds state_subscription_period{20};
  std::chrono::milliseconds touch_subscription_period{20};
  std::chrono::milliseconds health_subscription_period{1000};
  std::chrono::milliseconds servo_command_timeout{100};
};

struct RuntimeStatistics {
  std::uint64_t state_reads = 0;
  std::uint64_t touch_reads = 0;
  std::uint64_t commands_sent = 0;
  std::uint64_t failed_operations = 0;
  std::uint64_t servo_command_timeouts = 0;
  std::uint64_t servo_commands = 0;
  double state_read_fps = 0.0;
  double servo_command_fps = 0.0;
  double touch_read_fps = 0.0;
};

enum class CollisionDetectionSource : std::uint8_t {
  HardwareOnly = 0,
  SoftwareOnly = 1,
  Hybrid = 2,
};

enum class CollisionProtectionStrategy : std::uint8_t {
  SoftStop = 0,
  ZeroForce = 1,
  HoldActualPosition = 2,
};

struct ExperimentalCollisionConfig {
  bool enabled = false;
  CollisionDetectionSource source = CollisionDetectionSource::HardwareOnly;
  CollisionProtectionStrategy strategy = CollisionProtectionStrategy::SoftStop;
  float position_error_threshold_deg = 15.0F;
  float current_threshold_ma = 800.0F;
  std::chrono::milliseconds debounce_time{100};
  std::chrono::milliseconds max_cached_status_age{50};
  std::chrono::milliseconds auto_clear_time{1000};
};

enum class ServoSessionState : int {
  Active = 0,
  Expired = 1,
  Closed = 2,
};

enum class HandControlMode : std::uint16_t {
  Position = C_REVO3_HAND_CONTROL_MODE_POSITION,
  Damping = C_REVO3_HAND_CONTROL_MODE_DAMPING,
  Mit = C_REVO3_HAND_CONTROL_MODE_MIT,
};

enum class ServoFilterMode : std::uint8_t {
  Disabled = C_REVO3_SERVO_FILTER_MODE_DISABLED,
  FirstOrderLpf = C_REVO3_SERVO_FILTER_MODE_FIRST_ORDER_LPF,
  SecondOrderCriticallyDamped =
      C_REVO3_SERVO_FILTER_MODE_SECOND_ORDER_CRITICALLY_DAMPED,
};

class ServoSession {
 public:
  ServoSession() noexcept = default;
  explicit ServoSession(Revo3ServoHandle *handle) noexcept : handle_(handle) {}

  ~ServoSession() { reset(); }

  ServoSession(const ServoSession &) = delete;
  ServoSession &operator=(const ServoSession &) = delete;

  ServoSession(ServoSession &&other) noexcept
      : handle_(std::exchange(other.handle_, nullptr)) {}

  ServoSession &operator=(ServoSession &&other) noexcept {
    if (this != &other) {
      reset();
      handle_ = std::exchange(other.handle_, nullptr);
    }
    return *this;
  }

  void send_position(const std::vector<float> &position_deg) const {
    send_values(position_deg, revo3_servo_send_position, "send position");
  }

  void send_velocity(const std::vector<float> &velocity_rpm) const {
    send_values(velocity_rpm, revo3_servo_send_velocity, "send velocity");
  }

  void send_current(const std::vector<float> &current_ma) const {
    send_values(current_ma, revo3_servo_send_current, "send current");
  }

  void send_impedance(const std::vector<float> &position_deg,
                      const std::vector<float> &velocity_rpm, float kp,
                      float kd) const {
    ensure_open();
    if (position_deg.empty() || position_deg.size() != velocity_rpm.size()) {
      throw std::invalid_argument(
          "position and velocity arrays must have the same non-zero length");
    }
    detail::check(revo3_servo_send_impedance(
                      handle_, position_deg.data(), velocity_rpm.data(),
                      position_deg.size(), kp, kd),
                  "send impedance");
  }

  void send_mit(const std::vector<float> &position_deg,
                const std::vector<float> &velocity_rpm,
                const std::vector<float> &kp,
                const std::vector<float> &kd,
                const std::vector<float> &feedforward_current_ma) const {
    ensure_open();
    const auto count = position_deg.size();
    if (count == 0 || velocity_rpm.size() != count || kp.size() != count ||
        kd.size() != count || feedforward_current_ma.size() != count) {
      throw std::invalid_argument(
          "all MIT parameter arrays must have the same non-zero length");
    }
    detail::check(
        revo3_servo_send_mit(handle_, position_deg.data(),
                             velocity_rpm.data(), kp.data(), kd.data(),
                             feedforward_current_ma.data(), count),
        "send MIT");
  }

  ServoSessionState state() const {
    ensure_open();
    CRevo3ServoSessionState state{};
    detail::check(revo3_servo_get_state(handle_, &state),
                  "servo session state");
    return static_cast<ServoSessionState>(state);
  }

  void close() {
    if (handle_ != nullptr) {
      detail::check(revo3_servo_close(handle_), "servo close");
    }
  }

 private:
  using SendValues = int (*)(const Revo3ServoHandle *, const float *,
                             std::uintptr_t);

  void send_values(const std::vector<float> &values, SendValues send,
                   const char *operation) const {
    ensure_open();
    if (values.empty()) {
      throw std::invalid_argument("servo values must not be empty");
    }
    detail::check(send(handle_, values.data(), values.size()), operation);
  }

  void ensure_open() const {
    if (handle_ == nullptr) {
      throw SdkError("servo session is closed");
    }
  }

  void reset() noexcept {
    if (handle_ != nullptr) {
      revo3_servo_destroy(handle_);
      handle_ = nullptr;
    }
  }

  Revo3ServoHandle *handle_ = nullptr;
};

struct MotionOptions {
  std::chrono::milliseconds duration{0};
  float speed_rpm = 0.0F;
  std::chrono::milliseconds period{10};
  std::vector<float> kp;
  std::vector<float> kd;

  static MotionOptions by_duration(
      std::chrono::milliseconds value,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) {
    MotionOptions options;
    options.duration = value;
    options.period = period;
    return options;
  }

  static MotionOptions by_speed(
      float value_rpm,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) {
    MotionOptions options;
    options.speed_rpm = value_rpm;
    options.period = period;
    return options;
  }

  MotionOptions &with_gains(float kp_value, float kd_value) {
    kp = {kp_value};
    kd = {kd_value};
    return *this;
  }

  MotionOptions &with_joint_gains(std::vector<float> kp_values,
                                  std::vector<float> kd_values) {
    kp = std::move(kp_values);
    kd = std::move(kd_values);
    return *this;
  }
};

class Motion {
 public:
  // Requires supporting firmware; ordinary commands never switch modes implicitly.
  HandControlMode get_control_mode() const {
    std::uint16_t mode = 0;
    detail::check(revo3_device_get_control_mode(control_->get(), &mode), "get control mode");
    return static_cast<HandControlMode>(mode);
  }

  // Explicit whole-hand mode change; conflicts with active motion, Servo, or dragging.
  void set_control_mode(HandControlMode mode) const {
    detail::check(revo3_device_set_control_mode(control_->get(), static_cast<std::uint16_t>(mode)),
                  "set control mode");
  }

  // Send once; firmware may keep executing after this method returns.
  void set_position(const std::vector<float> &position_deg) const {
    if (position_deg.empty()) {
      throw std::invalid_argument("position_deg must not be empty");
    }
    detail::check(revo3_device_set_position(control_->get(), position_deg.data(),
                                           position_deg.size()), "set position");
  }

  void set_current(const std::vector<float> &current_ma) const {
    if (current_ma.empty()) {
      throw std::invalid_argument("current_ma must not be empty");
    }
    detail::check(revo3_device_set_current(control_->get(), current_ma.data(),
                                          current_ma.size()), "set current");
  }

  // No watchdog or background resend; the fifth term is feedforward current in mA.
  void set_mit(const std::vector<float> &position_deg,
               const std::vector<float> &velocity_rpm,
               const std::vector<float> &kp,
               const std::vector<float> &kd,
               const std::vector<float> &feedforward_current_ma) const {
    const auto count = position_deg.size();
    if (count == 0 || velocity_rpm.size() != count || kp.size() != count ||
        kd.size() != count || feedforward_current_ma.size() != count) {
      throw std::invalid_argument(
          "all MIT parameter arrays must have the same non-zero length");
    }
    detail::check(revo3_device_set_mit(control_->get(), position_deg.data(),
        velocity_rpm.data(), kp.data(), kd.data(), feedforward_current_ma.data(),
        count), "set MIT");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_joint_position(std::uint16_t joint_index, float position_deg) const {
    detail::check(revo3_device_set_joint_position(control_->get(), joint_index, position_deg), "set joint position");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_joint_current(std::uint16_t joint_index, float current_ma) const {
    detail::check(revo3_device_set_joint_current(control_->get(), joint_index, current_ma), "set joint current");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_joint_mit(std::uint16_t joint_index, float position_deg, float velocity_rpm, float kp, float kd, float feedforward_current_ma) const {
    detail::check(revo3_device_set_joint_mit(control_->get(), joint_index, position_deg, velocity_rpm, kp, kd, feedforward_current_ma), "set joint mit");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_finger_position(std::uint16_t finger_index, const std::vector<float> &position_deg) const {
    if (position_deg.size() != 4) {
      throw std::invalid_argument("each finger target array must contain 4 values");
    }
    detail::check(revo3_device_set_finger_position(control_->get(), finger_index, position_deg.data(), 4), "set finger position");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_finger_current(std::uint16_t finger_index, const std::vector<float> &current_ma) const {
    if (current_ma.size() != 4) {
      throw std::invalid_argument("each finger target array must contain 4 values");
    }
    detail::check(revo3_device_set_finger_current(control_->get(), finger_index, current_ma.data(), 4), "set finger current");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_finger_mit(std::uint16_t finger_index, const std::vector<float> &position_deg, const std::vector<float> &velocity_rpm, const std::vector<float> &kp, const std::vector<float> &kd, const std::vector<float> &feedforward_current_ma) const {
    if (position_deg.size() != 4 || velocity_rpm.size() != 4 || kp.size() != 4 || kd.size() != 4 || feedforward_current_ma.size() != 4) {
      throw std::invalid_argument("each finger target array must contain 4 values");
    }
    detail::check(revo3_device_set_finger_mit(control_->get(), finger_index, position_deg.data(), velocity_rpm.data(), kp.data(), kd.data(), feedforward_current_ma.data(), 4), "set finger mit");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_thumb_position(const std::vector<float> &position_deg) const {
    if (position_deg.size() != 5) {
      throw std::invalid_argument("each thumb target array must contain 5 values");
    }
    detail::check(revo3_device_set_thumb_position(control_->get(), position_deg.data(), 5), "set thumb position");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_thumb_current(const std::vector<float> &current_ma) const {
    if (current_ma.size() != 5) {
      throw std::invalid_argument("each thumb target array must contain 5 values");
    }
    detail::check(revo3_device_set_thumb_current(control_->get(), current_ma.data(), 5), "set thumb current");
  }

  // Select logical joints only; no trajectory, heartbeat, or automatic resend.
  void set_thumb_mit(const std::vector<float> &position_deg, const std::vector<float> &velocity_rpm, const std::vector<float> &kp, const std::vector<float> &kd, const std::vector<float> &feedforward_current_ma) const {
    if (position_deg.size() != 5 || velocity_rpm.size() != 5 || kp.size() != 5 || kd.size() != 5 || feedforward_current_ma.size() != 5) {
      throw std::invalid_argument("each thumb target array must contain 5 values");
    }
    detail::check(revo3_device_set_thumb_mit(control_->get(), position_deg.data(), velocity_rpm.data(), kp.data(), kd.data(), feedforward_current_ma.data(), 5), "set thumb mit");
  }

  OperationHandle move_to(const std::vector<float> &target_positions,
                       const MotionOptions &options) const {
    auto c_options = to_c_options(options);
    auto *operation = revo3_device_move_to_with_options(
        control_->get(), target_positions.data(), target_positions.size(),
        &c_options, sizeof(c_options));
    if (operation == nullptr) {
      detail::throw_last_error("move_to");
    }
    return OperationHandle(operation);
  }

  OperationHandle move_to(const std::vector<float> &target_positions,
                       std::chrono::milliseconds duration,
                       std::chrono::milliseconds period =
                           std::chrono::milliseconds(10)) const {
    if (target_positions.empty()) {
      throw std::invalid_argument("target_positions must not be empty");
    }
    if (duration.count() <= 0 || period.count() <= 0) {
      throw std::invalid_argument("duration and period must be positive");
    }
    auto *operation = revo3_device_move_to(
        control_->get(), target_positions.data(), target_positions.size(),
        std::chrono::duration<float>(duration).count(),
        std::chrono::duration<float>(period).count());
    if (operation == nullptr) {
      detail::throw_last_error("move_to");
    }
    return OperationHandle(operation);
  }

  OperationHandle move_joint(
      std::uint16_t joint_index, float target_position,
      std::chrono::milliseconds duration,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) const {
    if (duration.count() <= 0 || period.count() <= 0) {
      throw std::invalid_argument("duration and period must be positive");
    }
    auto *operation = revo3_device_move_joint(
        control_->get(), joint_index, target_position,
        std::chrono::duration<float>(duration).count(),
        std::chrono::duration<float>(period).count());
    if (operation == nullptr) {
      detail::throw_last_error("move_joint");
    }
    return OperationHandle(operation);
  }

  OperationHandle move_joint(std::uint16_t joint_index, float target_position,
                          const MotionOptions &options) const {
    auto c_options = to_c_options(options);
    auto *operation = revo3_device_move_joint_with_options(
        control_->get(), joint_index, target_position, &c_options,
        sizeof(c_options));
    if (operation == nullptr) {
      detail::throw_last_error("move_joint");
    }
    return OperationHandle(operation);
  }

  OperationHandle move_finger(
      std::uint16_t finger_index,
      const std::vector<float> &target_positions,
      std::chrono::milliseconds duration,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) const {
    if (target_positions.size() != 4) {
      throw std::invalid_argument("target_positions must contain 4 values");
    }
    if (duration.count() <= 0 || period.count() <= 0) {
      throw std::invalid_argument("duration and period must be positive");
    }
    auto *operation = revo3_device_move_finger(
        control_->get(), finger_index, target_positions.data(),
        target_positions.size(),
        std::chrono::duration<float>(duration).count(),
        std::chrono::duration<float>(period).count());
    if (operation == nullptr) {
      detail::throw_last_error("move_finger");
    }
    return OperationHandle(operation);
  }

  OperationHandle move_finger(std::uint16_t finger_index,
                           const std::vector<float> &target_positions,
                           const MotionOptions &options) const {
    auto c_options = to_c_options(options);
    auto *operation = revo3_device_move_finger_with_options(
        control_->get(), finger_index, target_positions.data(),
        target_positions.size(), &c_options, sizeof(c_options));
    if (operation == nullptr) {
      detail::throw_last_error("move_finger");
    }
    return OperationHandle(operation);
  }

  OperationHandle flex_finger(
      std::uint16_t finger_index, float flexion_position,
      std::chrono::milliseconds duration,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) const {
    if (duration.count() <= 0 || period.count() <= 0) {
      throw std::invalid_argument("duration and period must be positive");
    }
    auto *operation = revo3_device_flex_finger(
        control_->get(), finger_index, flexion_position,
        std::chrono::duration<float>(duration).count(),
        std::chrono::duration<float>(period).count());
    if (operation == nullptr) {
      detail::throw_last_error("flex_finger");
    }
    return OperationHandle(operation);
  }

  OperationHandle flex_finger(std::uint16_t finger_index, float flexion_position,
                           const MotionOptions &options) const {
    auto c_options = to_c_options(options);
    auto *operation = revo3_device_flex_finger_with_options(
        control_->get(), finger_index, flexion_position, &c_options,
        sizeof(c_options));
    if (operation == nullptr) {
      detail::throw_last_error("flex_finger");
    }
    return OperationHandle(operation);
  }

  OperationHandle move_thumb(
      const std::vector<float> &target_positions,
      std::chrono::milliseconds duration,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) const {
    if (target_positions.size() != 5) {
      throw std::invalid_argument("target_positions must contain 5 values");
    }
    if (duration.count() <= 0 || period.count() <= 0) {
      throw std::invalid_argument("duration and period must be positive");
    }
    auto *operation = revo3_device_move_thumb(
        control_->get(), target_positions.data(), target_positions.size(),
        std::chrono::duration<float>(duration).count(),
        std::chrono::duration<float>(period).count());
    if (operation == nullptr) {
      detail::throw_last_error("move_thumb");
    }
    return OperationHandle(operation);
  }

  OperationHandle move_thumb(const std::vector<float> &target_positions,
                          const MotionOptions &options) const {
    auto c_options = to_c_options(options);
    auto *operation = revo3_device_move_thumb_with_options(
        control_->get(), target_positions.data(), target_positions.size(),
        &c_options, sizeof(c_options));
    if (operation == nullptr) {
      detail::throw_last_error("move_thumb");
    }
    return OperationHandle(operation);
  }

  void set_zero_force_enabled(bool enabled) const {
    detail::check(revo3_device_set_zero_force_enabled(control_->get(), enabled),
                  "set_zero_force_enabled");
  }

  void software_stop() const {
    detail::check(revo3_device_set_software_stop(control_->get(), true),
                  "software_stop");
  }

  void recover_software_stop() const {
    detail::check(revo3_device_set_software_stop(control_->get(), false),
                  "recover_software_stop");
  }

  ServoSession open_servo() const {
    auto *session = revo3_device_open_servo(control_->get());
    if (session == nullptr) {
      detail::throw_last_error("open_servo");
    }
    return ServoSession(session);
  }

  ServoSession open_servo(std::chrono::milliseconds command_timeout) const {
    if (command_timeout.count() <= 0) {
      throw std::invalid_argument("servo command timeout must be positive");
    }
    auto *session = revo3_device_open_servo_with_command_timeout(
        control_->get(), static_cast<std::uint64_t>(command_timeout.count()));
    if (session == nullptr) {
      detail::throw_last_error("open_servo");
    }
    return ServoSession(session);
  }

  void start_servo_drag(
      std::uint16_t joint_index, float target_position, float kp = 2.0F,
      float kd = 0.25F, float vel_cap_rpm = 60.0F,
      std::chrono::milliseconds interval = std::chrono::milliseconds(15),
      std::chrono::milliseconds idle_timeout = std::chrono::milliseconds(300),
      ServoFilterMode filter_mode = ServoFilterMode::Disabled,
      float omega = 35.0F) const {
    if (interval.count() <= 0 || idle_timeout.count() < 0) {
      throw std::invalid_argument(
          "servo drag interval must be positive and idle timeout non-negative");
    }
    detail::check(
        revo3_device_start_servo_drag(
            control_->get(), joint_index, target_position, kp, kd,
            vel_cap_rpm, static_cast<std::uint64_t>(interval.count()),
            static_cast<std::uint64_t>(idle_timeout.count()),
            static_cast<std::uint8_t>(filter_mode),
            omega),
        "start_servo_drag");
  }

  void update_servo_drag(std::uint16_t joint_index,
                         float target_position) const {
    detail::check(revo3_device_update_servo_drag(
                      control_->get(), joint_index, target_position),
                  "update_servo_drag");
  }

  void cancel_servo_drag(std::uint16_t joint_index) const {
    detail::check(
        revo3_device_cancel_servo_drag(control_->get(), joint_index),
        "cancel_servo_drag");
  }

  void stop_servo_drag(std::uint16_t joint_index, float final_position) const {
    detail::check(revo3_device_stop_servo_drag(
                      control_->get(), joint_index, final_position),
                  "stop_servo_drag");
  }

  std::vector<float> teach_joint(
      std::uint16_t joint_index, std::chrono::milliseconds duration,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) const {
    const auto capacity = recording_capacity(duration, period);
    std::vector<float> positions(capacity);
    std::size_t count = 0;
    detail::check(revo3_device_teach_joint(
                      control_->get(), joint_index,
                      std::chrono::duration<float>(duration).count(),
                      std::chrono::duration<float>(period).count(),
                      positions.data(), positions.size(), &count),
                  "teach joint");
    positions.resize(count);
    return positions;
  }

  std::vector<std::vector<float>> teach_hand(
      std::chrono::milliseconds duration,
      std::chrono::milliseconds period = std::chrono::milliseconds(10)) const {
    const auto joints = joint_count();
    const auto capacity = recording_capacity(duration, period);
    std::vector<float> values(capacity * joints);
    std::size_t count = 0;
    detail::check(revo3_device_teach_hand(
                      control_->get(),
                      std::chrono::duration<float>(duration).count(),
                      std::chrono::duration<float>(period).count(), values.data(),
                      capacity, joints, &count),
                  "teach hand");
    std::vector<std::vector<float>> trajectory;
    trajectory.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
      trajectory.emplace_back(values.begin() + index * joints,
                              values.begin() + (index + 1) * joints);
    }
    return trajectory;
  }

  void replay_joint(
      std::uint16_t joint_index, const std::vector<float> &positions,
      std::chrono::milliseconds period = std::chrono::milliseconds(10),
      float kp = 1.0F, float kd = 0.1F) const {
    if (positions.empty()) {
      throw std::invalid_argument("positions must not be empty");
    }
    detail::check(revo3_device_replay_joint(
                      control_->get(), joint_index, positions.data(),
                      positions.size(),
                      std::chrono::duration<float>(period).count(), kp, kd),
                  "replay joint");
  }

  void replay_hand(
      const std::vector<std::vector<float>> &trajectory,
      std::chrono::milliseconds period = std::chrono::milliseconds(10),
      float kp = 1.0F, float kd = 0.1F) const {
    const auto joints = joint_count();
    if (trajectory.empty() ||
        std::any_of(trajectory.begin(), trajectory.end(),
                    [joints](const auto &frame) { return frame.size() != joints; })) {
      throw std::invalid_argument(
          "trajectory frames must match the hand joint count");
    }
    std::vector<float> values;
    values.reserve(trajectory.size() * joints);
    for (const auto &frame : trajectory) {
      values.insert(values.end(), frame.begin(), frame.end());
    }
    detail::check(revo3_device_replay_hand(
                      control_->get(), values.data(), trajectory.size(), joints,
                      std::chrono::duration<float>(period).count(), kp, kd),
                  "replay hand");
  }

 private:
  friend class Hand;
  static CRevo3MotionOptions to_c_options(const MotionOptions &options) {
    if (options.kp.size() != options.kd.size()) {
      throw std::invalid_argument(
          "kp and kd must contain the same number of values");
    }
    if (options.kp.size() > REVO3_DEVICE_CONFIG_JOINT_COUNT) {
      throw std::invalid_argument("too many gain values");
    }
    CRevo3MotionOptions result{};
    detail::check(revo3_motion_options_init(&result, sizeof(result)),
                  "initialize motion options");
    result.duration = std::chrono::duration<float>(options.duration).count();
    result.speed_rpm = options.speed_rpm;
    result.dt = std::chrono::duration<float>(options.period).count();
    result.gain_count = static_cast<std::uint16_t>(options.kp.size());
    std::copy(options.kp.begin(), options.kp.end(), result.kp);
    std::copy(options.kd.begin(), options.kd.end(), result.kd);
    return result;
  }

  static std::size_t recording_capacity(std::chrono::milliseconds duration,
                                        std::chrono::milliseconds period) {
    if (duration.count() <= 0 || period.count() <= 0) {
      throw std::invalid_argument("duration and period must be positive");
    }
    return static_cast<std::size_t>(
        (duration.count() + period.count() - 1) / period.count());
  }

  std::size_t joint_count() const {
    CRevo3HandDescriptor descriptor{};
    detail::check(revo3_device_get_descriptor(
                      control_->get(), &descriptor, sizeof(descriptor)),
                  "joint layout");
    if (descriptor.joint_count == 0) {
      throw SdkError("joint layout is unavailable");
    }
    return descriptor.joint_count;
  }

  explicit Motion(std::shared_ptr<detail::DeviceControl> control) noexcept
      : control_(std::move(control)) {}
  std::shared_ptr<detail::DeviceControl> control_;
};

class State {
 public:
  /// Read only the 21 joint positions in degrees, in HandState joint order.
  std::array<float, 21> positions_deg() const {
    std::array<float, 21> values{};
    detail::check(revo3_device_get_positions_deg(control_->get(), values.data(), values.size()),
                  "read joint positions in degrees");
    return values;
  }

  /// Read only the 21 joint velocities in rpm, in HandState joint order.
  std::array<float, 21> velocities_rpm() const {
    std::array<float, 21> values{};
    detail::check(revo3_device_get_velocities_rpm(control_->get(), values.data(), values.size()),
                  "read joint velocities in rpm");
    return values;
  }

  /// Read only the 21 joint currents in mA, in HandState joint order.
  std::array<float, 21> currents_ma() const {
    std::array<float, 21> values{};
    detail::check(revo3_device_get_currents_ma(control_->get(), values.data(), values.size()),
                  "read joint currents in mA");
    return values;
  }

  /// Read only the 21 joint operating-state bitmasks, in HandState joint order.
  std::array<std::uint16_t, 21> operating_states() const {
    std::array<std::uint16_t, 21> values{};
    detail::check(revo3_device_get_operating_states(control_->get(), values.data(), values.size()),
                  "read joint operating-state bitmasks");
    return values;
  }

  HandState snapshot() const {
    CRevo3HandState snapshot{};
    detail::check(
        revo3_device_get_state_snapshot(control_->get(), &snapshot,
                                         sizeof(snapshot)),
        "state snapshot");
    return HandState{snapshot.timestamp, snapshot.status};
  }

  class Subscription {
   public:
    HandState next() {
      ensure_open();
      if (!first_ && cancellation_->wait_until(next_read_at_)) {
        throw SdkError("state subscription is closed");
      }
      first_ = false;
      ensure_open();
      next_read_at_ = std::chrono::steady_clock::now() + period_;
      return State(control_).snapshot();
    }

    void close() { cancellation_->close(); }

   private:
    friend class State;
    Subscription(std::shared_ptr<detail::DeviceControl> control,
                 std::chrono::milliseconds period)
        : control_(std::move(control)), period_(period) {}

    void ensure_open() const {
      if (cancellation_->is_closed()) {
        throw SdkError("state subscription is closed");
      }
    }

    std::shared_ptr<detail::DeviceControl> control_;
    std::chrono::milliseconds period_;
    std::chrono::steady_clock::time_point next_read_at_{};
    bool first_ = true;
    std::shared_ptr<detail::SubscriptionControl> cancellation_ =
        std::make_shared<detail::SubscriptionControl>();
  };

  Subscription subscribe(std::chrono::milliseconds period) const {
    if (period.count() <= 0) {
      throw std::invalid_argument("subscription period must be positive");
    }
    return Subscription(control_, period);
  }

 private:
  friend class Hand;
  explicit State(std::shared_ptr<detail::DeviceControl> control) noexcept
      : control_(std::move(control)) {}
  std::shared_ptr<detail::DeviceControl> control_;
};

class Touch {
 public:
    std::vector<std::uint16_t> point_counts() const {
      const auto current_layout = layout();
      std::vector<std::uint16_t> counts;
      counts.reserve(current_layout.modules.size());
      for (const auto &module : current_layout.modules) {
        counts.push_back(module.point_count);
      }
      return counts;
    }

    TouchReadMode read_mode() const {
      std::uint8_t value = 0;
      detail::check(revo3_device_touch_get_read_mode(control_->get(), &value),
                    "get touch read mode");
      return static_cast<TouchReadMode>(value);
    }

    void set_read_mode(TouchReadMode mode) const {
      detail::check(revo3_device_touch_set_read_mode(
                        control_->get(), static_cast<std::uint8_t>(mode)),
                    "set touch read mode");
    }

    TouchValueMode value_mode(int module_index = -1) const {
      std::uint8_t value = 0;
      detail::check(revo3_device_touch_get_value_mode(
                        control_->get(), module_index, &value),
                    "get touch value mode");
      return static_cast<TouchValueMode>(value);
    }

    void set_value_mode(TouchValueMode mode, int module_index = -1) const {
      detail::check(revo3_device_touch_set_value_mode(
                        control_->get(), static_cast<std::uint8_t>(mode),
                        module_index),
                    "set touch value mode");
    }



    void cancel_tare(int module_index = -1) const {
      detail::check(revo3_device_touch_cancel_tare(control_->get(), module_index),
                    "cancel touch tare");
    }

    TouchTareStatus tare_status(int module_index = -1) const {
      std::uint8_t value = 0;
      detail::check(revo3_device_touch_get_tare_status(
                        control_->get(), module_index, &value),
                    "touch tare status");
      return static_cast<TouchTareStatus>(value);
    }

    void restart(int module_index = -1) const {
      detail::check(revo3_device_touch_restart(control_->get(), module_index),
                    "restart touch");
  }

  TouchLayout layout() const {
    CRevo3TouchLayout raw{};
    detail::check(revo3_device_touch_get_layout(
                      control_->get(), &raw, sizeof(raw)),
                  "touch layout");
    TouchLayout result{};
    result.modules.reserve(REVO3_TOUCH_FRAME_MODULE_COUNT);
    for (std::size_t index = 0; index < REVO3_TOUCH_FRAME_MODULE_COUNT;
         ++index) {
      const auto &source = raw.modules[index];
      if (source.layout_id[0] == '\0') {
        break;
      }
      TouchModuleLayout capability{};
      capability.module_id = source.module_id;
      capability.region = static_cast<TouchRegion>(source.region);
      capability.region_index = source.region_index;
      const auto signal_count =
          std::min<std::size_t>(source.signal_count, REVO3_TOUCH_SIGNAL_COUNT);
      capability.signals.reserve(signal_count);
      for (std::size_t signal_index = 0; signal_index < signal_count;
           ++signal_index) {
        capability.signals.push_back(
            static_cast<TouchSignal>(source.signals[signal_index]));
      }
      capability.point_count = source.point_count;
      capability.layout_id = detail::string_from(source.layout_id);
      result.modules.push_back(std::move(capability));
    }
    result.regions.reserve(REVO3_TOUCH_REGION_LAYOUT_COUNT);
    for (const auto &source : raw.regions) {
      if (source.region == C_REVO3_TOUCH_REGION_UNKNOWN) {
        break;
      }
      TouchRegionLayout region_layout{};
      region_layout.region = static_cast<TouchRegion>(source.region);
      for (const auto &module : result.modules) {
        if (module.region == region_layout.region) {
          region_layout.module_ids.push_back(module.module_id);
        }
      }
      result.regions.push_back(std::move(region_layout));
    }
    return result;
  }

  void set_layout(const TouchLayout &layout) const {
    if (layout.modules.size() > REVO3_TOUCH_FRAME_MODULE_COUNT) {
      throw SdkError("touch layout contains too many modules");
    }
    CRevo3TouchLayout raw{};
    raw.struct_size = sizeof(raw);
    for (std::size_t index = 0; index < layout.modules.size(); ++index) {
      const auto &source = layout.modules[index];
      if (source.signals.size() > REVO3_TOUCH_SIGNAL_COUNT) {
        throw SdkError("touch module layout contains too many signals");
      }
      if (source.layout_id.size() >= REVO3_TOUCH_LAYOUT_ID_CAPACITY) {
        throw SdkError("touch module layout_id is too long");
      }
      auto &target = raw.modules[index];
      target.module_id = source.module_id;
      target.region = static_cast<CRevo3TouchRegion>(source.region);
      target.region_index = source.region_index;
      target.signal_count = static_cast<std::uint8_t>(source.signals.size());
      for (std::size_t signal_index = 0;
           signal_index < source.signals.size(); ++signal_index) {
        target.signals[signal_index] =
            static_cast<CRevo3TouchSignal>(source.signals[signal_index]);
      }
      target.point_count = source.point_count;
      std::copy(source.layout_id.begin(), source.layout_id.end(),
                target.layout_id);
      target.layout_id[source.layout_id.size()] = '\0';
    }
    detail::check(revo3_device_touch_set_layout(control_->get(), &raw,
                                                 sizeof(raw)),
                  "set touch layout");
  }

  TouchFrame snapshot() const {
    CRevo3TouchFrame raw{};
    detail::check(revo3_device_touch_get_snapshot(control_->get(), &raw,
                                                   sizeof(raw)),
                  "touch snapshot");
    return frame_from_c(raw);
  }

  TouchFrame snapshot(const std::vector<std::uint8_t> &module_indices) const {
    if (module_indices.empty()) {
      throw std::invalid_argument("touch module selection must not be empty");
    }
    CRevo3TouchFrame raw{};
    detail::check(revo3_device_touch_get_snapshot_modules(
                      control_->get(), module_indices.data(),
                      module_indices.size(), &raw, sizeof(raw)),
                  "selected touch snapshot");
    return frame_from_c(raw);
  }

  TouchModuleData module_snapshot(std::uint8_t module_index) const {
    auto frame = snapshot(std::vector<std::uint8_t>{module_index});
    return std::move(frame.modules.front());
  }

  void set_module_enabled(std::uint8_t module_index, bool enabled) const {
    detail::check(revo3_device_touch_set_module_enabled(
                      control_->get(), module_index, enabled),
                  "set touch module enabled");
  }

  bool module_enabled(std::uint8_t module_index) const {
    bool enabled = false;
    detail::check(revo3_device_touch_get_module_enabled(
                      control_->get(), module_index, &enabled),
                  "get touch module enabled");
    return enabled;
  }

  void set_enabled_mask(std::uint16_t enabled_mask) const {
    detail::check(revo3_device_touch_set_enabled_mask(control_->get(), enabled_mask),
                  "set touch enabled mask");
  }

  std::uint16_t enabled_mask() const {
    std::uint16_t value = 0;
    detail::check(revo3_device_touch_get_enabled_mask(control_->get(), &value),
                  "get touch enabled mask");
    return value;
  }

  void tare(int module_index = -1) const {
    detail::check(revo3_device_touch_tare(control_->get(), module_index),
                  "calibrate touch zero");
  }

 private:
  static TouchFrame frame_from_c(const CRevo3TouchFrame &raw) {
    TouchFrame result{};
    result.sequence = raw.sequence;
    result.timestamp = raw.timestamp;
    const auto module_count =
        std::min<std::size_t>(raw.module_count, REVO3_TOUCH_FRAME_MODULE_COUNT);
    result.modules.reserve(module_count);
    for (std::size_t index = 0; index < module_count; ++index) {
      const auto &source = raw.modules[index];
      TouchModuleData module{};
      module.region = static_cast<TouchRegion>(source.region);
      module.region_index = source.region_index;
      module.module_id = source.module_id;
      module.layout_id = detail::string_from(source.layout_id);
      module.sample_state =
          static_cast<TouchSampleState>(source.sample_state);
      const auto point_count =
          std::min<std::size_t>(source.point_count, REVO3_TOUCH_MAX_POINTS);
      module.points.assign(std::begin(source.points),
                           std::begin(source.points) + point_count);
      module.has_regional_forces = source.has_regional_forces;
      const auto regional_force_count =
          std::min<std::size_t>(source.regional_force_count, 6);
      module.regional_forces_mn.assign(
          std::begin(source.regional_forces_mn),
          std::begin(source.regional_forces_mn) + regional_force_count);
      module.has_force3d = source.has_force3d;
      module.has_torque2d = source.has_torque2d;
      module.has_resultant_force = source.has_resultant_force;
      module.has_diagnostics = source.has_diagnostics;
      module.force3d = {source.force3d.x, source.force3d.y, source.force3d.z};
      module.torque2d = {source.torque2d.x, source.torque2d.y};
      module.resultant_force_mn = source.resultant_force_mn;
      module.diagnostics = {source.diagnostics.module_status_raw,
                            source.diagnostics.sensor_fault_code_raw};
      result.modules.push_back(std::move(module));
    }
    return result;
  }

 public:

  class Subscription {
   public:
    TouchFrame next() {
      ensure_open();
      if (!first_ && cancellation_->wait_until(next_read_at_)) {
        throw SdkError("touch subscription is closed");
      }
      first_ = false;
      ensure_open();
      next_read_at_ = std::chrono::steady_clock::now() + period_;
      return Touch(control_).snapshot();
    }

    void close() { cancellation_->close(); }

   private:
    friend class Touch;
    Subscription(std::shared_ptr<detail::DeviceControl> control,
                 std::chrono::milliseconds period)
        : control_(std::move(control)), period_(period) {}

    void ensure_open() const {
      if (cancellation_->is_closed()) {
        throw SdkError("touch subscription is closed");
      }
    }

    std::shared_ptr<detail::DeviceControl> control_;
    std::chrono::milliseconds period_;
    std::chrono::steady_clock::time_point next_read_at_{};
    bool first_ = true;
    std::shared_ptr<detail::SubscriptionControl> cancellation_ =
        std::make_shared<detail::SubscriptionControl>();
  };

  Subscription subscribe(std::chrono::milliseconds period) const {
    if (period.count() <= 0) {
      throw std::invalid_argument("subscription period must be positive");
    }
    return Subscription(control_, period);
  }

 private:
  friend class Hand;
  explicit Touch(std::shared_ptr<detail::DeviceControl> control) noexcept
      : control_(std::move(control)) {}

  std::shared_ptr<detail::DeviceControl> control_;
};

class Maintenance {
 public:
  explicit Maintenance(std::shared_ptr<detail::DeviceControl> control)
      : control_(std::move(control)) {}

  OperationHandle reboot() const {
    ensure_open();
    auto *operation = revo3_device_reboot(control_->get());
    if (operation == nullptr) {
      detail::throw_last_error("reboot");
    }
    return OperationHandle(operation);
  }

  OperationHandle update_firmware(const std::string &file_path,
                               std::size_t wait_seconds = 10) const {
    ensure_open();
    if (file_path.empty()) {
      throw std::invalid_argument("firmware file path must not be empty");
    }
    auto *operation = revo3_device_update_firmware(
        control_->get(), file_path.c_str(), wait_seconds);
    if (operation == nullptr) {
      detail::throw_last_error("update firmware");
    }
    return OperationHandle(operation);
  }

  OperationHandle update_firmware(const std::string &file_path,
                               FirmwareTarget target,
                               std::size_t wait_seconds = 10) const {
    ensure_open();
    if (file_path.empty()) {
      throw std::invalid_argument("firmware file path must not be empty");
    }
    auto *operation = revo3_device_update_firmware_target(
        control_->get(), file_path.c_str(), static_cast<std::uint8_t>(target),
        wait_seconds);
    if (operation == nullptr) {
      detail::throw_last_error("update firmware target");
    }
    return OperationHandle(operation);
  }

  void factory_reset() const {
    detail::check(revo3_device_factory_reset(control_->get()), "factory reset");
  }

  void factory_set_key(const std::string &operation_key) const {
    if (operation_key.find('\0') != std::string::npos) {
      throw std::invalid_argument("factory key must not contain NUL");
    }
    detail::check(revo3_device_factory_set_key(control_->get(), operation_key.c_str()),
                  "set factory key");
  }

  void factory_set_device_sn(const std::string &sn) const {
    if (sn.find('\0') != std::string::npos) {
      throw std::invalid_argument("serial number must not contain NUL");
    }
    detail::check(revo3_device_factory_set_device_sn(control_->get(), sn.c_str()),
                  "set serial number");
  }

  void abort_firmware_update() const {
    detail::check(revo3_device_abort_firmware_update(control_->get()),
                  "abort firmware update");
  }

  void reset_firmware_update_state() const {
    detail::check(revo3_device_reset_firmware_update_state(control_->get()),
                  "reset firmware update state");
  }

 private:
  void ensure_open() const {
    if (control_ == nullptr || !control_->is_open()) {
      throw SdkError("hand is closed");
    }
  }

  std::shared_ptr<detail::DeviceControl> control_;
};

class Health {
 public:
  class Subscription {
   public:
    HealthSnapshot next() {
      ensure_open();
      if (!first_ && cancellation_->wait_until(next_read_at_)) {
        throw SdkError("health subscription is closed");
      }
      first_ = false;
      ensure_open();
      next_read_at_ = std::chrono::steady_clock::now() + period_;
      return Health(control_).snapshot();
    }

    void close() { cancellation_->close(); }

   private:
    friend class Health;
    Subscription(std::shared_ptr<detail::DeviceControl> control,
                 std::chrono::milliseconds period)
        : control_(std::move(control)), period_(period) {}

    void ensure_open() const {
      if (cancellation_->is_closed()) {
        throw SdkError("health subscription is closed");
      }
    }

    std::shared_ptr<detail::DeviceControl> control_;
    std::chrono::milliseconds period_;
    std::chrono::steady_clock::time_point next_read_at_{};
    bool first_ = true;
    std::shared_ptr<detail::SubscriptionControl> cancellation_ =
        std::make_shared<detail::SubscriptionControl>();
  };

  Subscription subscribe(std::chrono::milliseconds period =
                             std::chrono::milliseconds(1000)) const {
    if (period.count() <= 0) {
      throw std::invalid_argument("subscription period must be positive");
    }
    return Subscription(control_, period);
  }

  HealthSnapshot snapshot() const {
    CRevo3HealthSnapshot raw{};
    detail::check(revo3_device_get_health_snapshot(control_->get(), &raw,
                                                    sizeof(raw)),
                  "health snapshot");
    HealthSnapshot result{};
    result.system_state = raw.system_state;
    result.system_error_code = raw.system_error_code;
    result.safety_state = raw.safety_state;
    std::copy(std::begin(raw.motor_fault_codes),
              std::end(raw.motor_fault_codes),
              result.motor_fault_codes.begin());
    result.faulted_motor_count = raw.faulted_motor_count;
    result.current_ma = raw.current_ma;
    result.voltage_v = raw.voltage_v;
    result.power_w = raw.power_w;
    result.temperature_c = raw.temperature_c;
    result.observed_at = raw.observed_at;
    return result;
  }

  void clear_motor_faults() const {
    detail::check(revo3_device_clear_motor_faults(control_->get()),
                  "clear motor faults");
  }

  MotorModuleDiagnostics motor_module_diagnostics() const {
    CRevo3MotorModuleDiagnostics raw{};
    detail::check(revo3_device_get_motor_module_diagnostics(
                      control_->get(), &raw, sizeof(raw)),
                  "motor module diagnostics");
    MotorModuleDiagnostics result{};
    std::copy(std::begin(raw.temperatures_c), std::end(raw.temperatures_c),
              result.temperatures_c.begin());
    result.online_mask = raw.online_mask;
    result.serial_numbers.reserve(raw.serial_number_count);
    for (std::size_t index = 0; index < raw.serial_number_count; ++index) {
      result.serial_numbers.push_back(
          detail::string_from(raw.serial_numbers[index]));
    }
    return result;
  }

  RuntimeStatistics statistics() const {
    CRevo3RuntimeStatistics statistics{};
    detail::check(revo3_device_get_runtime_statistics(
                      control_->get(), &statistics, sizeof(statistics)),
                  "runtime statistics");
    return RuntimeStatistics{
        statistics.state_reads,
        statistics.touch_reads,
        statistics.commands_sent,
        statistics.failed_operations,
        statistics.servo_command_timeouts,
        statistics.servo_commands,
        statistics.state_read_fps,
        statistics.servo_command_fps,
        statistics.touch_read_fps,
    };
  }

 private:
  friend class Hand;
  explicit Health(std::shared_ptr<detail::DeviceControl> control) noexcept
      : control_(std::move(control)) {}
  std::shared_ptr<detail::DeviceControl> control_;
};

// Experimental SDK-side collision detection. Disabled by default and not a
// functional-safety mechanism; transport timing and cached-state age affect
// detection latency, false positives, and missed collisions.
class ExperimentalCollision {
 public:
  void configure(const ExperimentalCollisionConfig &config) const {
    if (config.debounce_time.count() < 0 ||
        config.max_cached_status_age.count() < 0 ||
        config.auto_clear_time.count() < 0) {
      throw std::invalid_argument("collision durations must be non-negative");
    }
    CRevo3ExperimentalCollisionConfig raw{};
    detail::check(revo3_experimental_collision_config_init(&raw, sizeof(raw)),
                  "initialize experimental collision config");
    raw.enable = config.enabled;
    raw.source = static_cast<std::uint8_t>(config.source);
    raw.strategy = static_cast<std::uint8_t>(config.strategy);
    raw.position_error_threshold_deg = config.position_error_threshold_deg;
    raw.current_threshold_ma = config.current_threshold_ma;
    raw.debounce_time_ms =
        static_cast<std::uint32_t>(config.debounce_time.count());
    raw.max_cached_status_age_ms =
        static_cast<std::uint32_t>(config.max_cached_status_age.count());
    raw.auto_clear_time_ms =
        static_cast<std::uint32_t>(config.auto_clear_time.count());
    detail::check(revo3_experimental_collision_configure(
                      control_->get(), &raw, sizeof(raw)),
                  "configure experimental collision detection");
  }

  std::array<bool, REVO3_DEVICE_CONFIG_JOINT_COUNT> active_joints() const {
    std::array<bool, REVO3_DEVICE_CONFIG_JOINT_COUNT> values{};
    detail::check(revo3_experimental_collision_get_active(
                      control_->get(), values.data(), values.size()),
                  "get experimental collision state");
    return values;
  }

  void reset() const {
    detail::check(revo3_experimental_collision_reset(control_->get()),
                  "reset experimental collision state");
  }

 private:
  friend class Hand;
  explicit ExperimentalCollision(
      std::shared_ptr<detail::DeviceControl> control) noexcept
      : control_(std::move(control)) {}
  std::shared_ptr<detail::DeviceControl> control_;
};

class Config {
 public:
  RuntimeOptions runtime_options() const {
    CRevo3RuntimeOptions options{};
    detail::check(revo3_device_get_runtime_options(control_->get(), &options,
                                                    sizeof(options)),
                  "runtime options");
    return RuntimeOptions{
        std::chrono::milliseconds(options.state_subscription_period_ms),
        std::chrono::milliseconds(options.touch_subscription_period_ms),
        std::chrono::milliseconds(options.health_subscription_period_ms),
        std::chrono::milliseconds(options.servo_command_timeout_ms),
    };
  }

  void set_runtime_options(const RuntimeOptions &options) const {
    if (options.state_subscription_period.count() <= 0 ||
        options.touch_subscription_period.count() <= 0 ||
        options.health_subscription_period.count() <= 0 ||
        options.servo_command_timeout.count() <= 0) {
      throw std::invalid_argument("runtime option durations must be positive");
    }
    CRevo3RuntimeOptions raw{};
    detail::check(revo3_runtime_options_init(&raw, sizeof(raw)),
                  "initialize runtime options");
    raw.state_subscription_period_ms =
        static_cast<std::uint64_t>(options.state_subscription_period.count());
    raw.touch_subscription_period_ms =
        static_cast<std::uint64_t>(options.touch_subscription_period.count());
    raw.health_subscription_period_ms =
        static_cast<std::uint64_t>(options.health_subscription_period.count());
    raw.servo_command_timeout_ms =
        static_cast<std::uint64_t>(options.servo_command_timeout.count());
    detail::check(revo3_device_set_runtime_options(control_->get(), &raw,
                                                    sizeof(raw)),
                  "set runtime options");
  }

  DeviceConfig snapshot() const {
    CRevo3DeviceConfig raw{};
    detail::check(revo3_device_get_config(control_->get(), &raw, sizeof(raw)),
                  "device config");
    DeviceConfig result{};
    result.slave_id = raw.slave_id;
    result.rs485_baudrate = raw.rs485_baudrate;
    result.canfd_baudrate = raw.canfd_baudrate;
    result.buzzer_enabled = raw.buzzer_enabled;
    result.vibration_enabled = raw.vibration_enabled;
    result.touch_screen_enabled = raw.touch_screen_enabled;
    result.teaching_mode_enabled = raw.teaching_mode_enabled;
    result.software_stop_enabled = raw.software_stop_enabled;
    result.use_broadcast_id = raw.use_broadcast_id;
    result.power_on_auto_calibration_enabled =
        raw.power_on_auto_calibration_enabled;
    result.auto_clear_motor_faults_enabled = raw.auto_clear_motor_faults_enabled;
    std::copy(std::begin(raw.joint_protect_current_ma),
              std::end(raw.joint_protect_current_ma),
              result.joint_protect_current_ma.begin());
    std::copy(std::begin(raw.joint_min_position_deg),
              std::end(raw.joint_min_position_deg),
              result.joint_min_position_deg.begin());
    std::copy(std::begin(raw.joint_max_position_deg),
              std::end(raw.joint_max_position_deg),
              result.joint_max_position_deg.begin());
    std::copy(std::begin(raw.joint_min_speed_rpm),
              std::end(raw.joint_min_speed_rpm),
              result.joint_min_speed_rpm.begin());
    std::copy(std::begin(raw.joint_max_speed_rpm),
              std::end(raw.joint_max_speed_rpm),
              result.joint_max_speed_rpm.begin());
    return result;
  }

  void set_buzzer(bool enabled) const { set_switch(REVO3_CONFIG_SWITCH_BUZZER, enabled); }
  void set_vibration(bool enabled) const { set_switch(REVO3_CONFIG_SWITCH_VIBRATION, enabled); }
  void set_touch_screen(bool enabled) const { set_switch(REVO3_CONFIG_SWITCH_TOUCH_SCREEN, enabled); }
  void set_use_broadcast_id(bool enabled) const { set_switch(REVO3_CONFIG_SWITCH_USE_BROADCAST_ID, enabled); }
  void set_power_on_auto_calibration(bool enabled) const { set_switch(REVO3_CONFIG_SWITCH_POWER_ON_AUTO_CALIBRATION, enabled); }
  void set_auto_clear_motor_faults(bool enabled) const { set_switch(REVO3_CONFIG_SWITCH_AUTO_CLEAR_MOTOR_FAULTS, enabled); }

  void set_rs485_baudrate(Rs485Baudrate baudrate) const {
    detail::check(revo3_device_set_rs485_baudrate(
                      control_->get(), static_cast<std::uint8_t>(baudrate)),
                  "set RS485 baudrate");
  }

  void set_slave_id(std::uint8_t new_slave_id) const {
    detail::check(revo3_device_set_slave_id(control_->get(), new_slave_id),
                  "set slave id");
  }

  void set_canfd_baudrate(CanFdBaudrate baudrate) const {
    detail::check(revo3_device_set_canfd_baudrate(
                      control_->get(), static_cast<std::uint8_t>(baudrate)),
                  "set CANFD baudrate");
  }

  void set_max_continuous_current(float current_ma) const { detail::check(revo3_device_set_max_continuous_current(control_->get(), current_ma), "set max continuous current"); }
  void set_joint_protect_current(std::uint16_t joint, float current_ma) const { detail::check(revo3_device_set_joint_protect_current(control_->get(), joint, current_ma), "set joint protect current"); }
  void set_joint_position_limits(std::uint16_t joint, float min_degree, float max_degree) const { detail::check(revo3_device_set_joint_position_limits(control_->get(), joint, min_degree, max_degree), "set joint position limits"); }
  void set_all_joint_position_limits(const std::array<float, 21> &minimums, const std::array<float, 21> &maximums) const { detail::check(revo3_device_set_all_joint_position_limits(control_->get(), minimums.data(), maximums.data()), "set all joint position limits"); }
  void set_joint_speed_limits(std::uint16_t joint, float min_rpm, float max_rpm) const { detail::check(revo3_device_set_joint_speed_limits(control_->get(), joint, min_rpm, max_rpm), "set joint speed limits"); }

 private:
  friend class Hand;
  explicit Config(std::shared_ptr<detail::DeviceControl> control) noexcept
      : control_(std::move(control)) {}
  void set_switch(std::uint8_t field, bool enabled) const {
    detail::check(revo3_device_set_config_switch(control_->get(), field, enabled),
                  "set device config switch");
  }
  std::shared_ptr<detail::DeviceControl> control_;
};

class Calibration {
 public:
  void calibrate_joints() const {
    detail::check(revo3_device_calibrate_joints(control_->get()),
                  "calibrate joints");
  }
  void set_current(float current_ma) const { detail::check(revo3_device_set_calibration_current(control_->get(), current_ma), "set calibration current"); }
  std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> zero_positions() const {
    std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> values{};
    detail::check(revo3_device_get_zero_positions(control_->get(), values.data(), values.size()), "get zero positions");
    return values;
  }
  void set_zero_positions(const std::array<float, REVO3_DEVICE_CONFIG_JOINT_COUNT> &values) const { detail::check(revo3_device_set_zero_positions(control_->get(), values.data(), values.size()), "set zero positions"); }
  void set_current_position_as_zero() const { detail::check(revo3_device_set_current_position_as_zero(control_->get()), "set current position as zero"); }
  void reset_finger_defaults() const { detail::check(revo3_device_reset_finger_defaults(control_->get()), "reset finger defaults"); }

 private:
  friend class Hand;
  explicit Calibration(std::shared_ptr<detail::DeviceControl> control) noexcept
      : control_(std::move(control)) {}
  std::shared_ptr<detail::DeviceControl> control_;
};

class Hand {
 public:
  Hand() noexcept = default;
  explicit Hand(Revo3DeviceHandle *handle)
      : control_(std::make_shared<detail::DeviceControl>(handle)) {}
  ~Hand() = default;

  Hand(const Hand &) = delete;
  Hand &operator=(const Hand &) = delete;

  Hand(Hand &&other) noexcept = default;
  Hand &operator=(Hand &&other) noexcept = default;

  DeviceInfo device_info() const {
    const auto descriptor = descriptor_snapshot();
    if (!descriptor.device_info_available) {
      throw SdkError("device information is unavailable");
    }
    DeviceInfo result{};
    result.product_code = detail::string_from(descriptor.product_code);
    result.model = static_cast<Revo3Model>(descriptor.model);
    result.hand_side = static_cast<HandSide>(descriptor.hand_side);
    result.serial_number = detail::string_from(descriptor.serial_number);
    result.hardware_revision = detail::string_from(descriptor.hardware_revision);
    result.motor_serial_numbers.reserve(descriptor.motor_serial_number_count);
    for (std::size_t index = 0; index < descriptor.motor_serial_number_count;
         ++index) {
      result.motor_serial_numbers.push_back(
          detail::string_from(descriptor.motor_serial_numbers[index]));
    }
    result.touch_serial_numbers.reserve(descriptor.touch_serial_number_count);
    for (std::size_t index = 0; index < descriptor.touch_serial_number_count;
         ++index) {
      result.touch_serial_numbers.push_back(
          detail::string_from(descriptor.touch_serial_numbers[index]));
    }
    return result;
  }

  FirmwareInfo firmware_info() const {
    const auto descriptor = descriptor_snapshot();
    FirmwareInfo result{};
    result.controller_firmware_version =
        detail::string_from(descriptor.controller_firmware_version);
    result.motor_firmware_versions.reserve(descriptor.motor_firmware_version_count);
    for (std::size_t index = 0; index < descriptor.motor_firmware_version_count;
         ++index) {
      result.motor_firmware_versions.push_back(
          detail::string_from(descriptor.motor_firmware_versions[index]));
    }
    result.touch_firmware_versions.reserve(descriptor.touch_firmware_version_count);
    for (std::size_t index = 0; index < descriptor.touch_firmware_version_count;
         ++index) {
      result.touch_firmware_versions.push_back(
          detail::string_from(descriptor.touch_firmware_versions[index]));
    }
    return result;
  }

  std::uint8_t slave_id() const {
    ensure_open();
    std::uint8_t id = 0;
    detail::check(revo3_device_get_slave_id(control_->get(), &id),
                  "get slave id");
    return id;
  }

  FirmwareInfo refresh_firmware_info() const {
    detail::check(revo3_device_refresh_firmware_info(control_->get()),
                  "refresh firmware info");
    return firmware_info();
  }

  DeviceInfo refresh_device_info() const {
    detail::check(revo3_device_refresh_device_info(control_->get()),
                  "refresh device info");
    return device_info();
  }

  /// Read the hardware traceability code without factory authentication.
  /// Return an empty string for unsupported registers or unprovisioned data.
  /// Transport, access, and malformed-data failures throw SdkError.
  std::string hardware_traceability_code() const {
    ensure_open();
    char code[41] = {};
    detail::check(revo3_device_get_hardware_traceability_code(control_->get(), code,
                                                            sizeof(code)),
                  "read hardware traceability code");
    return std::string(code);
  }

  std::optional<JointLayout> joint_layout() const {
    const auto descriptor = descriptor_snapshot();
    if (!descriptor.joint_layout_available) {
      return std::nullopt;
    }
    return JointLayout{detail::string_from(descriptor.joint_layout_id),
                       descriptor.joint_layout_version, descriptor.joint_count};
  }

  Motion motion() const {
    ensure_open();
    return Motion(control_);
  }

  State state() const {
    ensure_open();
    return State(control_);
  }

  Touch touch() const {
    ensure_open();
    return Touch(control_);
  }

  Health health() const {
    ensure_open();
    return Health(control_);
  }

  ExperimentalCollision experimental_collision() const {
    ensure_open();
    return ExperimentalCollision(control_);
  }

  Config config() const {
    ensure_open();
    return Config(control_);
  }

  Calibration calibration() const {
    ensure_open();
    return Calibration(control_);
  }

  Maintenance maintenance() const {
    ensure_open();
    return Maintenance(control_);
  }

  RuntimeStatistics statistics() const {
    CRevo3RuntimeStatistics statistics{};
    detail::check(revo3_device_get_runtime_statistics(
                      control_->get(), &statistics, sizeof(statistics)),
                  "runtime statistics");
    return RuntimeStatistics{
        statistics.state_reads,
        statistics.touch_reads,
        statistics.commands_sent,
        statistics.failed_operations,
        statistics.servo_command_timeouts,
        statistics.servo_commands,
        statistics.state_read_fps,
        statistics.servo_command_fps,
        statistics.touch_read_fps,
    };
  }

  void close() {
    ensure_present();
    control_->close();
  }

  bool is_open() const noexcept {
    return control_ != nullptr && control_->is_open();
  }

 private:
  CRevo3HandDescriptor descriptor_snapshot() const {
    ensure_open();
    CRevo3HandDescriptor descriptor{};
    detail::check(revo3_device_get_descriptor(control_->get(), &descriptor,
                                               sizeof(descriptor)),
                  "hand descriptor");
    return descriptor;
  }

  void ensure_present() const {
    if (control_ == nullptr) {
      throw SdkError("hand is closed");
    }
  }

  void ensure_open() const {
    ensure_present();
    static_cast<void>(control_->get());
  }

  std::shared_ptr<detail::DeviceControl> control_;
};

class Manager {
 public:
  Manager() : handle_(revo3_manager_create()) {
    if (handle_ == nullptr) {
      detail::throw_last_error("manager create");
    }
  }

  ~Manager() { reset(); }

  Manager(const Manager &) = delete;
  Manager &operator=(const Manager &) = delete;

  Manager(Manager &&other) noexcept
      : handle_(std::exchange(other.handle_, nullptr)),
        closed_(std::exchange(other.closed_, true)) {}

  Manager &operator=(Manager &&other) noexcept {
    if (this != &other) {
      reset();
      handle_ = std::exchange(other.handle_, nullptr);
      closed_ = std::exchange(other.closed_, true);
    }
    return *this;
  }

  std::vector<DetectedDevice> discover(
      const DiscoveryOptions &options = DiscoveryOptions{}) const {
    ensure_open();
    const char *port = options.port.empty() ? nullptr : options.port.c_str();
    std::vector<DetectedDevice> result;

    struct Context {
      const DiscoveryCallback *callback;
      std::vector<DetectedDevice> *devices;
      std::exception_ptr error;
    } context{options.on_found == nullptr ? nullptr : &options.on_found,
              &result, {}};

    auto on_detected = [](const CRevo3DetectedDevice *item,
                          void *user_data) -> bool {
      if (item == nullptr || user_data == nullptr) {
        return true;
      }
      auto *context = static_cast<Context *>(user_data);
      try {
        DetectedDevice device{};
        device.protocol_type = static_cast<ProtocolType>(item->protocol_type);
        device.port_name =
            item->port_name == nullptr ? std::string{} : item->port_name;
        device.slave_id = item->slave_id;
        device.nominal_baudrate_bps = item->nominal_baudrate_bps;
        device.data_baudrate_bps = item->data_baudrate_bps;
        device.model = static_cast<Revo3Model>(item->model);
        device.hand_side = static_cast<HandSide>(item->hand_side);
        device.serial_number = item->serial_number == nullptr
                                   ? std::string{}
                                   : item->serial_number;
        device.firmware_version = item->firmware_version == nullptr
                                      ? std::string{}
                                      : item->firmware_version;
        device.hardware_revision = item->hardware_revision == nullptr
                                      ? std::string{}
                                      : item->hardware_revision;
        bool should_continue = true;
        if (context->callback != nullptr) {
          should_continue = (*(context->callback))(device);
        }
        context->devices->push_back(std::move(device));
        return should_continue;
      } catch (...) {
        context->error = std::current_exception();
        return false;
      }
    };

    auto *handle = revo3_auto_detect_start(
        !options.scan_all, port, static_cast<std::uint8_t>(options.protocol),
        options.slave_id,
        options.modbus_baudrate, options.canfd_data_baudrate,
        options.broadcast, on_detected, &context);
    if (handle == nullptr) {
      detail::throw_last_error("discover");
    }
    const std::unique_ptr<Revo3AutoDetectHandle,
                          void (*)(Revo3AutoDetectHandle *)>
        scan(handle, revo3_auto_detect_free_handle);
    revo3_auto_detect_join(scan.get());
    if (context.error != nullptr) {
      std::rethrow_exception(context.error);
    }
    return result;
  }

  Hand connect(const DetectedDevice &detected) {
    ensure_open();
    CRevo3DetectedDevice raw{};
    raw.protocol_type = static_cast<std::uint8_t>(detected.protocol_type);
    raw.port_name = detected.port_name.c_str();
    raw.slave_id = detected.slave_id;
    raw.nominal_baudrate_bps = detected.nominal_baudrate_bps;
    raw.data_baudrate_bps = detected.data_baudrate_bps;
    raw.model = static_cast<std::uint8_t>(detected.model);
    raw.hand_side = static_cast<std::uint8_t>(detected.hand_side);
    raw.serial_number = detected.serial_number.empty()
                            ? nullptr
                            : detected.serial_number.c_str();
    raw.firmware_version =
        detected.firmware_version.empty()
            ? nullptr
            : detected.firmware_version.c_str();
    raw.hardware_revision =
        detected.hardware_revision.empty()
            ? nullptr
            : detected.hardware_revision.c_str();
    Revo3DeviceHandle *device = revo3_manager_connect(handle_, &raw);
    if (device == nullptr) {
      detail::throw_last_error("connect");
    }
    return Hand(device);
  }

  std::vector<Hand> connect_all(const std::vector<DetectedDevice> &devices) {
    std::vector<Hand> result;
    result.reserve(devices.size());
    for (const auto &device : devices) {
      result.push_back(connect(device));
    }
    return result;
  }

  Hand connect_auto(const DiscoveryOptions &options = DiscoveryOptions{}) {
    auto devices = discover(options);
    if (devices.empty()) {
      throw SdkError("connect_auto: no Revo3 hand found");
    }
    return connect(devices.front());
  }

  void close() {
    if (handle_ != nullptr && !closed_) {
      detail::check(revo3_manager_close(handle_), "manager close");
      closed_ = true;
    }
  }

  bool is_open() const noexcept { return handle_ != nullptr && !closed_; }

 private:
  void ensure_open() const {
    if (!is_open()) {
      throw SdkError("manager is closed");
    }
  }

  void reset() noexcept {
    if (handle_ != nullptr) {
      revo3_manager_destroy(handle_);
      handle_ = nullptr;
      closed_ = true;
    }
  }

  Revo3ManagerHandle *handle_ = nullptr;
  bool closed_ = false;
};

namespace units {

inline float deg_to_rad(float deg) noexcept {
  return revo3_deg_to_rad(deg);
}

inline float rad_to_deg(float rad) noexcept {
  return revo3_rad_to_deg(rad);
}

inline float rpm_to_rad_s(float rpm) noexcept {
  return revo3_rpm_to_rad_s(rpm);
}

inline float rad_s_to_rpm(float rad_s) noexcept {
  return revo3_rad_s_to_rpm(rad_s);
}

inline float ma_to_a(float ma) noexcept {
  return revo3_ma_to_a(ma);
}

inline float a_to_ma(float a) noexcept {
  return revo3_a_to_ma(a);
}

inline std::vector<float> deg_to_rad(const std::vector<float> &degs) {
  std::vector<float> rads(degs.size());
  if (!degs.empty()) {
    revo3_deg_to_rad_array(degs.data(), rads.data(), degs.size());
  }
  return rads;
}

inline std::vector<float> rad_to_deg(const std::vector<float> &rads) {
  std::vector<float> degs(rads.size());
  if (!rads.empty()) {
    revo3_rad_to_deg_array(rads.data(), degs.data(), rads.size());
  }
  return degs;
}

inline std::vector<float> rpm_to_rad_s(const std::vector<float> &rpms) {
  std::vector<float> rad_s(rpms.size());
  if (!rpms.empty()) {
    revo3_rpm_to_rad_s_array(rpms.data(), rad_s.data(), rpms.size());
  }
  return rad_s;
}

inline std::vector<float> rad_s_to_rpm(const std::vector<float> &rad_s) {
  std::vector<float> rpms(rad_s.size());
  if (!rad_s.empty()) {
    revo3_rad_s_to_rpm_array(rad_s.data(), rpms.data(), rad_s.size());
  }
  return rpms;
}

inline std::vector<float> ma_to_a(const std::vector<float> &mas) {
  std::vector<float> as(mas.size());
  if (!mas.empty()) {
    revo3_ma_to_a_array(mas.data(), as.data(), mas.size());
  }
  return as;
}

inline std::vector<float> a_to_ma(const std::vector<float> &as) {
  std::vector<float> mas(as.size());
  if (!as.empty()) {
    revo3_a_to_ma_array(as.data(), mas.data(), as.size());
  }
  return mas;
}

template <std::size_t N>
inline std::array<float, N> deg_to_rad(const std::array<float, N> &degs) {
  std::array<float, N> rads{};
  if (N > 0) {
    revo3_deg_to_rad_array(degs.data(), rads.data(), N);
  }
  return rads;
}

template <std::size_t N>
inline std::array<float, N> rad_to_deg(const std::array<float, N> &rads) {
  std::array<float, N> degs{};
  if (N > 0) {
    revo3_rad_to_deg_array(rads.data(), degs.data(), N);
  }
  return degs;
}

template <std::size_t N>
inline std::array<float, N> rpm_to_rad_s(const std::array<float, N> &rpms) {
  std::array<float, N> rad_s{};
  if (N > 0) {
    revo3_rpm_to_rad_s_array(rpms.data(), rad_s.data(), N);
  }
  return rad_s;
}

template <std::size_t N>
inline std::array<float, N> rad_s_to_rpm(const std::array<float, N> &rad_s) {
  std::array<float, N> rpms{};
  if (N > 0) {
    revo3_rad_s_to_rpm_array(rad_s.data(), rpms.data(), N);
  }
  return rpms;
}

template <std::size_t N>
inline std::array<float, N> ma_to_a(const std::array<float, N> &mas) {
  std::array<float, N> as{};
  if (N > 0) {
    revo3_ma_to_a_array(mas.data(), as.data(), N);
  }
  return as;
}

template <std::size_t N>
inline std::array<float, N> a_to_ma(const std::array<float, N> &as) {
  std::array<float, N> mas{};
  if (N > 0) {
    revo3_a_to_ma_array(as.data(), mas.data(), N);
  }
  return mas;
}

}  // namespace units

}  // namespace revo3
