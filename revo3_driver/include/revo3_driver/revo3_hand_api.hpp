// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace revo3_driver
{

/// Number of logical joints in the SDK's Revo3 Ultra 21 layout.
/// The hardware plugin validates the connected JointLayout before control starts.
static constexpr std::size_t kJointCount{21};
/// Compatibility alias retained for existing controller-side code.
static constexpr std::size_t kMotorCount{kJointCount};

enum class Revo3LogLevel : uint8_t
{
  kError = 0,
  kWarn  = 1,
  kInfo  = 2,
  kDebug = 3,
  kTrace = 4,
};

enum class Revo3Protocol : uint8_t
{
  kAuto = 0,
  kModbus = 1,
  kCanFd = 2,
};

/// Runtime state of the SDK high-rate streaming-control session.
enum class ServoSessionState : uint8_t
{
  kActive = 0,
  kExpired = 1,
  kClosed = 2,
};


/// SDK-reported device family values used by strict connection validation.
enum class DeviceModel : uint8_t
{
  kUnknown = 0,
  kUltra = 20,
  kUltraTouch = 21,
  kUltraVisionTouch = 22,
  kPro = 23,
  kProTouch = 24,
  kBasic = 26,
  kBasicTouch = 27,
};

enum class HandSide : uint8_t
{
  kLeft = 0,
  kRight = 1,
  kUnknown = 255,
};

enum class SafetyState : uint8_t
{
  kOperational = 0,
  kRecoveryRequired = 1,
  kFaulted = 2,
  kUnknown = 3,
};

enum class SdkErrorCode : uint32_t
{
  kUnknown = 0,
  kConnectionFailed = 1,
  kInvalidArgument = 2,
  kInvalidState = 3,
  kTimeout = 4,
  kUnsupportedCapability = 5,
  kDeviceFault = 6,
  kInternal = 7,
  kControlConflict = 8,
};

enum class OperationEffect : uint32_t
{
  kUnknown = 0,
  kNotApplied = 1,
  kPartiallyApplied = 2,
  kIndeterminate = 3,
};

enum class RecoveryRequirement : uint32_t
{
  kNone = 0,
  kRetry = 1,
  kReconnect = 2,
  kOperatorAction = 3,
};

/// Physical area occupied by a touch module on the hand.
enum class TouchRegion : uint8_t
{
  kUnknown = 0,
  kFingertip = 1,
  kFingerPad = 2,
  kPalm = 3,
};

/// Optional signal channels advertised by a touch-module layout.
enum class TouchSignal : uint8_t
{
  kUnknown = 0,
  kTouchPoint = 1,
  kForce3D = 2,
  kTorque2D = 3,
  kResultantForce = 4,
};

/// Per-module validity returned with each touch frame.
enum class TouchSampleState : uint8_t
{
  kUnknown = 0,
  kValid = 1,
  kDisabled = 2,
  kNotSampled = 3,
  kReadFailed = 4,
  kUnavailable = 5,
  kWarmingUp = 6,
  kSensorFault = 7,
};

auto log_level_to_string(Revo3LogLevel level) -> std::string;

/// Stable driver-facing adapter for the vendor C++ SDK.
///
/// Protocol selection remains the responsibility of revo3::Manager.
/// PImpl only hides vendor types; it does not select a protocol.
class Revo3Api
{
public:
  /// Protocol-independent discovery settings passed to revo3::Manager.
  struct TransportConfig
  {
    Revo3Protocol protocol{Revo3Protocol::kAuto};
    std::string port{"/dev/ttyUSB0"};
    /// CAN FD nominal/arbitration bitrate. The current SDK discovery API does
    /// not expose a separate input for this value, so it is retained for
    /// transport configuration/validation when that SDK capability is added.
    uint32_t nominal_baudrate{0};
    /// Active wire/data bitrate: Modbus RTU bitrate for RS-485, or CAN FD data
    /// phase bitrate. A value of 0 asks SDK discovery to probe its defaults.
    uint32_t data_baudrate{5000000};
    bool auto_detect{false};
    bool auto_detect_quick{true};
    std::string auto_detect_port;
  };

  struct DriverConfig
  {
    uint8_t slave_id{1};
    Revo3LogLevel log_level{Revo3LogLevel::kInfo};
    TransportConfig transport{};
  };

  struct ConnectionInfo
  {
    std::string port;
    uint32_t baudrate{0};
    uint8_t slave_id{0};
  };

  struct DeviceInfoData
  {
    uint8_t device_type{0};
    uint8_t hand_side{0};
    std::string serial_number;
    std::string firmware_version;
    std::string hardware_version;
    std::vector<std::string> motor_serial_numbers;
    std::vector<std::string> touch_serial_numbers;
    std::vector<std::string> motor_firmware_versions;
    std::vector<std::string> touch_firmware_versions;
  };


  /// Structured SDK failure retained after a bool/optional adapter call fails.
  struct SdkErrorInfo
  {
    std::string operation;
    SdkErrorCode code{SdkErrorCode::kUnknown};
    OperationEffect operation_effect{OperationEffect::kUnknown};
    RecoveryRequirement recovery_requirement{RecoveryRequirement::kNone};
    bool retryable{false};
    std::string message;
    std::optional<std::string> low_level_cause;
  };


  /// Read-only logical joint topology reported for this connection.
  struct JointLayoutData
  {
    std::string layout_id;
    uint16_t version{0};
    uint16_t joint_count{0};
  };

  /// SDK receive/completion timestamp. It is not a firmware sampling clock and
  /// must not be used to claim synchronization between different hands.
  struct SampleTimestamp
  {
    int64_t seconds{0};
    int64_t nanoseconds{0};
    uint8_t clock{0};  /// 0: process monotonic; 1: Unix realtime.
  };
  struct MotorStatus
  {
    std::array<float, kJointCount> positions{};   ///< degrees
    std::array<float, kJointCount> velocities{};  ///< rpm
    std::array<float, kJointCount> currents{};    ///< mA
    /// Raw firmware operating-state values. These are not fault codes.
    std::array<uint16_t, kJointCount> operating_states{};
    SampleTimestamp timestamp{};
  };


  /// Low-rate, read-only device diagnostic snapshot. This is not a
  /// functional-safety signal and does not replace an E-stop or STO circuit.
  struct HealthData
  {
    uint8_t system_state{0};
    uint8_t system_error_code{0};
    SafetyState safety_state{SafetyState::kUnknown};
    std::array<uint16_t, kJointCount> motor_fault_codes{};
    uint32_t faulted_motor_count{0};
    uint16_t current_ma{0};
    float voltage_v{0.0F};
    float power_w{0.0F};
    uint16_t temperature_c{0};
    SampleTimestamp observed_at{};
  };

  /// Device-owned position, speed, and current protection limits.
  struct CommandLimitsData
  {
    std::array<float, kJointCount> joint_protect_current_ma{};
    std::array<float, kJointCount> min_position_deg{};
    std::array<float, kJointCount> max_position_deg{};
    std::array<float, kJointCount> min_speed_rpm{};
    std::array<float, kJointCount> max_speed_rpm{};
  };

  struct MitCommand
  {
    std::array<float, kJointCount> kp{};
    std::array<float, kJointCount> kd{};
    std::array<float, kJointCount> positions{};   // degrees
    std::array<float, kJointCount> velocities{};  // rpm
    /// SDK MIT feed-forward current. This is electrical current, not Nm torque.
    std::array<float, kJointCount> feedforward_currents_ma{};
  };

  /// SDK touch force vector in the module-local frame, in mN.
  struct TouchForce3D
  {
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};
  };

  /// SDK touch torque around the module-local x/y axes, in Nm.
  struct TouchTorque2D
  {
    float x{0.0F};
    float y{0.0F};
  };

  /// Static capabilities and geometry metadata for one touch module.
  struct TouchModuleLayout
  {
    uint16_t module_id{0};
    TouchRegion region{TouchRegion::kUnknown};
    uint8_t region_index{0};
    std::vector<TouchSignal> signals;
    uint16_t point_count{0};
    std::string layout_id;
  };

  /// Groups module IDs by their physical hand region.
  struct TouchRegionLayout
  {
    TouchRegion region{TouchRegion::kUnknown};
    std::vector<uint16_t> module_ids;
  };

  /// Touch topology reported by the connected hand.
  struct TouchLayout
  {
    std::vector<TouchRegionLayout> regions;
    std::vector<TouchModuleLayout> modules;
  };

  /// One module data record in a coherent touch snapshot.
  /// A missing optional channel is different from a valid sample whose value is zero.
  struct TouchModuleData
  {
    uint16_t module_id{0};
    TouchRegion region{TouchRegion::kUnknown};
    uint8_t region_index{0};
    std::string layout_id;       ///< Firmware layout identifier for decoding points.
    TouchSampleState sample_state{TouchSampleState::kUnknown};
    /// Calibrated point forces in mN after driver configuration. std::nullopt
    /// means that this frame did not provide points; it is not an all-zero sample.
    std::optional<std::vector<uint16_t>> points;
    // Keep the adapter model aligned with the SDK even though the current ROS
    // touch pipeline intentionally publishes only MT/MX point-array data.
    bool has_regional_forces{false};
    std::vector<uint16_t> regional_forces_mn;
    bool has_force3d{false};
    TouchForce3D force3d{};
    bool has_torque2d{false};
    TouchTorque2D torque2d{};
    bool has_resultant_force{false};
    float resultant_force_mn{0.0F};

    bool has_diagnostics{false};
    uint16_t module_status_raw{0};
    uint16_t sensor_fault_code_raw{0};
  };

  /// A coherent touch sample containing all modules returned by the SDK.
  struct TouchFrame
  {
    uint64_t sequence{0};
    SampleTimestamp timestamp{};
    std::vector<TouchModuleData> modules;
  };

  Revo3Api();
  explicit Revo3Api(const DriverConfig & config);
  ~Revo3Api();

  Revo3Api(const Revo3Api &) = delete;
  Revo3Api & operator=(const Revo3Api &) = delete;
  Revo3Api(Revo3Api &&) noexcept;
  Revo3Api & operator=(Revo3Api &&) noexcept;

  auto configure(const DriverConfig & config) -> void;
  /// Connect a Hand through Manager discovery; does not open ServoSession.
  [[nodiscard]] auto open() -> bool;
  auto close() -> void;
  [[nodiscard]] auto is_open() const -> bool;

  [[nodiscard]] auto fetch_device_info(uint8_t slave_id, DeviceInfoData & out) const -> bool;
  [[nodiscard]] auto get_joint_layout(uint8_t slave_id) const
    -> std::optional<JointLayoutData>;

  [[nodiscard]] auto get_health(uint8_t slave_id) const -> std::optional<HealthData>;
  [[nodiscard]] auto get_command_limits(uint8_t slave_id) const
    -> std::optional<CommandLimitsData>;

  /// Last structured SDK error observed by this adapter.
  [[nodiscard]] auto last_sdk_error() const -> std::optional<SdkErrorInfo>;

  /// Start streaming control only when the lifecycle is ready to send frames.
  /// Expired sessions are discarded because the SDK forbids reusing them.
  [[nodiscard]] auto start_servo(uint8_t slave_id) -> bool;
  [[nodiscard]] auto stop_servo() -> bool;
  [[nodiscard]] auto servo_state() const -> std::optional<ServoSessionState>;
  // Read one coherent SDK motor snapshot for all 21 joints.
  [[nodiscard]] auto get_motor_status(uint8_t slave_id) const
    -> std::optional<MotorStatus>;

  [[nodiscard]] auto send_mit_command(uint8_t slave_id, const MitCommand & cmd) -> bool;
  [[nodiscard]] auto send_position_command(
    uint8_t slave_id, const std::array<float, kJointCount> & positions_deg) -> bool;

  [[nodiscard]] auto clear_motor_errors(uint8_t slave_id) -> bool;
  [[nodiscard]] auto set_auto_clear_motor_error(uint8_t slave_id, bool enabled) -> bool;
  [[nodiscard]] auto get_auto_clear_motor_error(uint8_t slave_id) const
    -> std::optional<bool>;

  /// Read the topology and capabilities advertised by the connected hand.
  /// When the tactile layout is unavailable, throw SdkError and do not return an empty layout.
  [[nodiscard]] auto get_touch_layout(uint8_t slave_id) const
    -> std::optional<TouchLayout>;

  /// Override SDK frame parsing for this connection; it does not write device
  /// registers and the override is lost when the Hand reconnects.
  [[nodiscard]] auto set_touch_layout(uint8_t slave_id, const TouchLayout & layout) -> bool;

  /// Read one coherent frame from every currently enabled touch module.
  [[nodiscard]] auto get_touch_frame(uint8_t slave_id) const
    -> std::optional<TouchFrame>;

  /// Read a frame by public module IDs. An empty selection reads the full layout.
  [[nodiscard]] auto get_touch_frame(
    uint8_t slave_id, const std::vector<std::uint8_t> & module_ids) const
    -> std::optional<TouchFrame>;

  /// Internally require MT point arrays and calibrated-force samples for MT/MX.
  /// The driver intentionally does not expose ADC or legacy summary selection.
  [[nodiscard]] auto configure_touch_force_output(uint8_t slave_id) -> bool;

  /// Start touch zeroing. nullopt applies to all modules. Only invoke this while
  /// the sensors are unloaded. Success means the SDK call succeeded, not completion.
  [[nodiscard]] auto tare_touch(
    uint8_t slave_id, std::optional<uint16_t> module_id = std::nullopt) -> bool;

private:
  // Owns vendor SDK objects in the .cpp; unrelated to protocol selection.
  // revo3::Manager remains the sole transport/discovery implementation.
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace revo3_driver
