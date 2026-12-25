// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0

#include "revo3_driver/revo3_touch_pipeline.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <numeric>
#include <limits>
#include <stdexcept>
#include <thread>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "revo3_driver/latest_value_buffer.hpp"
#include "revo3_driver/logger_macros.hpp"
#include "revo3_driver/msg/touch_frame.hpp"

namespace revo3_driver
{

namespace
{
constexpr std::array<const char *, Revo3TouchPipeline::kStateInterfaceCount>
kTouchStateInterfaceNames{
  "sample_state", "force_z", "sensor_fault_code", "frame_sequence",
};

auto model_has_touch(uint8_t device_type) -> bool
{
  switch (static_cast<DeviceModel>(device_type))
  {
    case DeviceModel::kUltraTouch:
    case DeviceModel::kUltraVisionTouch:
    case DeviceModel::kProTouch:
    case DeviceModel::kBasicTouch:
      return true;
    case DeviceModel::kUnknown:
    case DeviceModel::kUltra:
    case DeviceModel::kPro:
    case DeviceModel::kBasic:
      return false;
  }
  return false;
}

bool touch_module_family(
  const Revo3Api::TouchModuleLayout & module, const std::string & prefix)
{
  return module.layout_id.compare(0, prefix.size(), prefix) == 0;
}

std::string make_node_name(std::string name)
{
  for (auto & character : name)
  {
    if (!std::isalnum(static_cast<unsigned char>(character)) && character != '_')
    {
      character = '_';
    }
  }
  return name + "_touch_publisher";
}
}  // namespace

class Revo3TouchPipeline::Impl
{
public:
  using Config = Revo3TouchPipeline::Config;
  static constexpr std::size_t kModuleSlotCount = Revo3TouchPipeline::kModuleSlotCount;
  static constexpr std::size_t kPublishQueueCapacity{4};

  struct TouchStateData
  {
    double sample_state{std::numeric_limits<double>::quiet_NaN()};
    double force_z{std::numeric_limits<double>::quiet_NaN()};
    double sensor_fault_code{std::numeric_limits<double>::quiet_NaN()};
    double frame_sequence{std::numeric_limits<double>::quiet_NaN()};
  };

  auto initialize(const hardware_interface::HardwareInfo & info, const Config & config) -> bool;
  auto configure(
    Revo3Api & api, std::uint8_t slave_id,
    const Revo3Api::DeviceInfoData & device_info) -> bool;
  [[nodiscard]] auto available() const -> bool {return touch_available_;}
  auto activate() -> void;
  auto deactivate() -> void;
  auto reset() -> void;
  auto append_state_interfaces(
    std::vector<hardware_interface::StateInterface> & interfaces) -> void;
  auto update_exported_state() -> void;
  auto accept_frame(Revo3Api::TouchFrame && frame) -> void;

private:
  using TouchStates = std::array<TouchStateData, kModuleSlotCount>;

  auto configure_touch(Revo3Api & api) -> bool;
  auto publish_touch_frame(Revo3Api::TouchFrame && frame) -> void;
  auto cache_touch_state(const Revo3Api::TouchFrame & frame) -> void;
  auto update_exported_touch_state() -> void;
  auto reset_touch_state_buffers() -> void;
  auto start_touch_publishing() -> void;
  auto stop_touch_publishing() -> void;
  auto reset_touch_publish_queue() -> void;
  auto enqueue_touch_frame(Revo3Api::TouchFrame && frame) -> bool;
  auto try_dequeue_touch_frame(Revo3Api::TouchFrame & frame) -> bool;
  auto touch_publish_loop() -> void;
  auto reset_touch_runtime() -> void;

  Config touch_config_{};
  std::string system_name_;
  std::array<std::string, kModuleSlotCount> touch_sensor_names_{};
  std::uint8_t slave_id_{0};
  Revo3Api::DeviceInfoData device_info_{};
  bool touch_available_{false};
  logging::RepeatedErrorLog frame_errors_;
  std::optional<Revo3Api::TouchLayout> touch_layout_;
  TouchStates hw_touch_states_{};
  LatestValueBuffer<TouchStates> touch_state_buffer_;
  rclcpp::Node::SharedPtr touch_node_;
  rclcpp::Publisher<revo3_driver::msg::TouchFrame>::SharedPtr touch_frame_publisher_;
  // One producer (the shared I/O worker) and one consumer (ROS publishing) own the
  // queue. Release/acquire sequences publish fully constructed slots without
  // taking a frame-data mutex; capacity is bounded to prevent latency growth.
  std::array<std::optional<Revo3Api::TouchFrame>, kPublishQueueCapacity>
    touch_publish_queue_{};
  alignas(64) std::atomic<std::uint64_t> touch_publish_write_sequence_{0};
  alignas(64) std::atomic<std::uint64_t> touch_publish_read_sequence_{0};
  std::uint64_t dropped_touch_publish_frames_{0};
  // This mutex protects only the condition-variable sleep handshake. It does
  // not protect touch frames and is not held while publish() runs.
  std::atomic<bool> stop_touch_publish_thread_{false};
  std::condition_variable touch_publish_wakeup_;
  std::mutex touch_publish_wakeup_mutex_;
  std::thread touch_publish_thread_;
};

// ── Touch telemetry helpers ───────────────────────────────────────────────────

auto Revo3TouchPipeline::Impl::configure_touch(Revo3Api & api) -> bool
{
  if (!model_has_touch(device_info_.device_type))
  {
    REVO3_LOG_INFO(
      "Device model=%u is non-tactile; touch acquisition is disabled automatically",
      static_cast<unsigned>(device_info_.device_type));
    return true;
  }

  REVO3_LOG_INFO(
    "Device model=%u advertises touch; discovering its complete touch layout",
    static_cast<unsigned>(device_info_.device_type));

  touch_layout_ = api.get_touch_layout(slave_id_);
  if (!touch_layout_ || touch_layout_->modules.empty())
  {
    // The model says touch is present, so an empty layout is a firmware/SDK
    // topology-discovery problem. Optional deployments may still run motors.
    const char * message = "Device did not provide a usable touch layout";
    if (touch_config_.required)
    {
      REVO3_LOG_ERROR("%s, but touch_required=true", message);
      return false;
    }
    REVO3_LOG_WARN("%s; motor control will continue without touch telemetry", message);
    REVO3_LOG_WARN(
      "Touch descriptor records: serials=%zu firmware_versions=%zu controller_fw=%s",
      device_info_.touch_serial_numbers.size(),
      device_info_.touch_firmware_versions.size(),
      device_info_.firmware_version.c_str());
    touch_layout_.reset();
    return true;
  }

  // Fixed state resources cover every public module_id in the SDK's 0..10
  // namespace. Sparse topologies leave the corresponding resources as NaN.
  if (touch_layout_->modules.size() > kModuleSlotCount)
  {
    REVO3_LOG_ERROR(
      "Touch layout has %zu modules, exceeding the %zu exported sensor slots",
      touch_layout_->modules.size(), kModuleSlotCount);
    return false;
  }

  // TouchTopology is SDK-private. The supported public discriminator is each
  // TouchLayout module's schema key (layout_id), with signals as a capability
  // cross-check. This driver intentionally consumes only MT/MX point arrays;
  // HP and independent vision-tactile fingertips require a separate pipeline.
  const auto has_touch_points = [](const auto & module)
    {
      return std::find(
        module.signals.begin(), module.signals.end(), TouchSignal::kTouchPoint) !=
        module.signals.end();
    };
  const bool is_vision_touch =
    device_info_.device_type == static_cast<uint8_t>(DeviceModel::kUltraVisionTouch);
  constexpr std::array<uint16_t, 6> kVisionMainLinkIds{0, 2, 4, 6, 8, 10};
  std::array<bool, kVisionMainLinkIds.size()> vision_ids_seen{};
  std::array<bool, kModuleSlotCount> module_ids_seen{};

  for (const auto & module : touch_layout_->modules)
  {
    if (module.module_id >= kModuleSlotCount || module_ids_seen[module.module_id])
    {
      REVO3_LOG_ERROR(
        "Touch layout contains out-of-range or duplicate public module_id=%u",
        module.module_id);
      return false;
    }
    module_ids_seen[module.module_id] = true;

    const bool is_mt = touch_module_family(module, "mt_");
    const bool is_mx = touch_module_family(module, "mx_");
    if ((!is_mt && !is_mx) || !has_touch_points(module) || module.point_count == 0)
    {
      REVO3_LOG_ERROR(
        "Unsupported touch module: module_id=%u layout_id=%s points=%u; "
        "the ROS driver accepts only non-empty mt_*/mx_* point arrays",
        module.module_id, module.layout_id.c_str(), module.point_count);
      return false;
    }

    if (is_vision_touch)
    {
      const auto id = std::find(
        kVisionMainLinkIds.begin(), kVisionMainLinkIds.end(), module.module_id);
      if (id == kVisionMainLinkIds.end())
      {
        REVO3_LOG_ERROR(
          "Ultra VisionTouch main-link layout contains unexpected module_id=%u",
          module.module_id);
        return false;
      }
      const auto slot = static_cast<std::size_t>(std::distance(kVisionMainLinkIds.begin(), id));
      const auto expected_region = slot == 0 ? TouchRegion::kPalm : TouchRegion::kFingerPad;
      const auto expected_region_index = static_cast<uint8_t>(slot == 0 ? 0 : slot - 1);
      if (vision_ids_seen[slot] || module.region != expected_region ||
        module.region_index != expected_region_index)
      {
        REVO3_LOG_ERROR(
          "Invalid Ultra VisionTouch main-link module mapping: id=%u region=%u index=%u",
          module.module_id, static_cast<unsigned>(module.region), module.region_index);
        return false;
      }
      vision_ids_seen[slot] = true;
    }
  }

  for (const auto id : touch_config_.module_ids)
  {
    if (id >= module_ids_seen.size() || !module_ids_seen[id])
    {
      REVO3_LOG_ERROR("touch_module_ids contains module %u outside the detected layout", id);
      return false;
    }
  }
  if (is_vision_touch &&
    (!std::all_of(vision_ids_seen.begin(), vision_ids_seen.end(), [](bool seen) {return seen;})))
  {
    REVO3_LOG_ERROR(
      "Ultra VisionTouch main-link layout must contain palm 0 and finger pads 2/4/6/8/10");
    return false;
  }
  reset_touch_state_buffers();

  REVO3_LOG_INFO(
    "Touch layout discovered: modules=%zu regions=%zu fw=%s",
    touch_layout_->modules.size(), touch_layout_->regions.size(),
    device_info_.firmware_version.c_str());
  for (const auto & module : touch_layout_->modules)
  {
    REVO3_LOG_INFO(
      "  touch module_id=%u region=%u region_index=%u layout_id=%s points=%u signals=%zu",
      module.module_id, static_cast<unsigned>(module.region), module.region_index,
      module.layout_id.c_str(), module.point_count, module.signals.size());
  }

  // The ROS contract is narrower than the SDK: MT always uses point arrays and
  // MT/MX always return calibrated force. The sampling loop only reads frames.
  if (!api.configure_touch_force_output(slave_id_))
  {
    REVO3_LOG_ERROR("Touch cannot satisfy the point-array calibrated-force contract");
    return false;
  }

  if (!touch_config_.publish_raw_topics)
  {
    touch_available_ = true;
    REVO3_LOG_INFO(
      "Touch scalar state sampling ready: raw topics disabled, rate=%.1f Hz",
      touch_config_.publish_rate_hz);
    return true;
  }

  try
  {
    rclcpp::NodeOptions node_options;
    node_options.use_global_arguments(false);
    touch_node_ = std::make_shared<rclcpp::Node>(
      make_node_name(system_name_), node_options);

    touch_frame_publisher_ = touch_node_->create_publisher<revo3_driver::msg::TouchFrame>(
      touch_config_.frame_topic, rclcpp::SensorDataQoS().keep_last(2));
  }
  catch (const std::exception & error)
  {
    REVO3_LOG_ERROR("Failed to create touch frame publisher: %s", error.what());
    return false;
  }

  touch_available_ = true;
  REVO3_LOG_INFO(
    "Touch telemetry ready: frame_topic=%s rate=%.1f Hz",
    touch_config_.frame_topic.c_str(), touch_config_.publish_rate_hz);
  return true;
}

auto Revo3TouchPipeline::Impl::publish_touch_frame(Revo3Api::TouchFrame && frame) -> void
{
  if (!touch_frame_publisher_ || !touch_node_ || !touch_layout_)
  {
    return;
  }
  // The frame topic is volatile sensor data. With no subscribers there is no
  // value in allocating and copying the full point arrays into a ROS message.
  if (touch_frame_publisher_->get_subscription_count() == 0 &&
    touch_frame_publisher_->get_intra_process_subscription_count() == 0)
  {
    return;
  }

  revo3_driver::msg::TouchFrame message{};
  message.header.stamp = touch_node_->now();
  message.header.frame_id = system_name_;
  message.serial_number = device_info_.serial_number;
  message.firmware_version = device_info_.firmware_version;
  message.hardware_version = device_info_.hardware_version;
  message.sequence = frame.sequence;
  message.sdk_seconds = frame.timestamp.seconds;
  message.sdk_nanoseconds = frame.timestamp.nanoseconds;
  message.sdk_clock = frame.timestamp.clock;
  message.modules.reserve(frame.modules.size());

  for (auto & source : frame.modules)
  {
    revo3_driver::msg::TouchModuleData target{};
    target.module_id = source.module_id;
    target.region = static_cast<uint8_t>(source.region);
    target.region_index = source.region_index;
    target.layout_id = source.layout_id;

    // Static layout metadata is repeated intentionally so a frame remains
    // self-describing for late subscribers and recorded datasets. Match by
    // public module_id because mixed topologies use sparse IDs.
    const auto layout_module = std::find_if(
      touch_layout_->modules.begin(), touch_layout_->modules.end(),
      [&source](const auto & candidate)
      {return candidate.module_id == source.module_id;});
    if (layout_module == touch_layout_->modules.end() ||
      layout_module->region != source.region ||
      layout_module->region_index != source.region_index ||
      layout_module->layout_id != source.layout_id)
    {
      frame_errors_.failure(system_name_ + " layout", std::to_string(source.module_id),
        logging::format_string(
        "Touch frame module_id=%u does not match the configured layout; "
        "dropping frame and requiring hardware reconfiguration",
        source.module_id));
      return;
    }
    // The ROS contract exposes only calibrated MT/MX point arrays. HP-only
    // diagnostic signals remain available inside Revo3Api but are not published.
    target.signals.push_back(static_cast<uint8_t>(TouchSignal::kTouchPoint));
    target.point_count = layout_module->point_count;
    target.sample_state = static_cast<uint8_t>(source.sample_state);
    if (source.sample_state == TouchSampleState::kValid &&
      (!source.points || source.points->size() != layout_module->point_count))
    {
      frame_errors_.failure(system_name_ + " point count", std::to_string(source.module_id),
        logging::format_string(
        "Valid touch sample module_id=%u has %zu points, expected %u; dropping frame",
        source.module_id, source.points ? source.points->size() : 0U,
        layout_module->point_count));
      return;
    }
    if (source.points)
    {
      target.points = std::move(*source.points);
    }
    message.modules.push_back(std::move(target));
  }

  touch_frame_publisher_->publish(message);
  frame_errors_.recovered(system_name_ + " layout");
  frame_errors_.recovered(system_name_ + " point count");
  frame_errors_.recovered(system_name_ + " publish");
}

auto Revo3TouchPipeline::Impl::reset_touch_state_buffers() -> void
{
  hw_touch_states_.fill(TouchStateData{});
  touch_state_buffer_.reset(TouchStates{});
}

auto Revo3TouchPipeline::Impl::cache_touch_state(const Revo3Api::TouchFrame & frame) -> void
{
  std::array<TouchStateData, kModuleSlotCount> states{};
  if (touch_layout_)
  {
    for (const auto & layout_module : touch_layout_->modules)
    {
      // Resource N represents public module_id N, not TouchLayout.modules[N].
      // This remains correct for mixed topologies whose arrays are compact but
      // whose module IDs are sparse (for example 0/2/4/6/8/10).
      auto & state = states[layout_module.module_id];
      state.frame_sequence = static_cast<double>(frame.sequence);

      const auto sample = std::find_if(
        frame.modules.begin(), frame.modules.end(),
        [&layout_module](const auto & module)
        {return module.module_id == layout_module.module_id;});
      if (sample == frame.modules.end())
      {
        state.sample_state = static_cast<double>(TouchSampleState::kNotSampled);
        continue;
      }

      state.sample_state = static_cast<double>(sample->sample_state);
      state.sensor_fault_code = static_cast<double>(sample->sensor_fault_code_raw);
      if (sample->sample_state != TouchSampleState::kValid)
      {
        continue;
      }
      // MT/MX expose point arrays. Keep this derived scalar separate from the
      // deprecated LegacyForceSummary and never apply it to HP/Vitai channels.
      if (sample->points &&
        (touch_module_family(layout_module, "mt_") ||
        touch_module_family(layout_module, "mx_")))
      {
        state.force_z =
          std::accumulate(sample->points->begin(), sample->points->end(), 0.0);
      }
    }
  }

  touch_state_buffer_.publish(std::move(states));
}

auto Revo3TouchPipeline::Impl::accept_frame(Revo3Api::TouchFrame && frame) -> void
{
  if (!touch_available_)
  {
    return;
  }

  if (touch_config_.publish_summary) cache_touch_state(frame);
  if (touch_config_.publish_raw_topics && !enqueue_touch_frame(std::move(frame)))
  {
    ++dropped_touch_publish_frames_;
    if (dropped_touch_publish_frames_ == 1 || dropped_touch_publish_frames_ % 100 == 0)
    {
      REVO3_LOG_WARN(
        "Touch publish queue full; dropped %llu raw frames",
        static_cast<unsigned long long>(dropped_touch_publish_frames_));
    }
  }
}

auto Revo3TouchPipeline::Impl::update_exported_touch_state() -> void
{
  (void)touch_state_buffer_.read_latest(hw_touch_states_);
}

auto Revo3TouchPipeline::Impl::reset_touch_publish_queue() -> void
{
  for (auto & slot : touch_publish_queue_)
  {
    slot.reset();
  }
  touch_publish_write_sequence_.store(0, std::memory_order_relaxed);
  touch_publish_read_sequence_.store(0, std::memory_order_relaxed);
  dropped_touch_publish_frames_ = 0;
}

auto Revo3TouchPipeline::Impl::enqueue_touch_frame(Revo3Api::TouchFrame && frame) -> bool
{
  const auto write_sequence = touch_publish_write_sequence_.load(std::memory_order_relaxed);
  const auto read_sequence = touch_publish_read_sequence_.load(std::memory_order_acquire);
  if (write_sequence - read_sequence >= kPublishQueueCapacity)
  {
    return false;
  }

  auto & slot = touch_publish_queue_[write_sequence % kPublishQueueCapacity];
  slot.emplace(std::move(frame));
  touch_publish_write_sequence_.store(write_sequence + 1, std::memory_order_release);

  // The queue data path is lock-free. This very short critical section only
  // closes the condition-variable check-to-sleep race; it never protects a frame.
  {
    std::lock_guard<std::mutex> wake_lock(touch_publish_wakeup_mutex_);
  }
  touch_publish_wakeup_.notify_one();
  return true;
}

auto Revo3TouchPipeline::Impl::try_dequeue_touch_frame(Revo3Api::TouchFrame & frame) -> bool
{
  const auto read_sequence = touch_publish_read_sequence_.load(std::memory_order_relaxed);
  const auto write_sequence = touch_publish_write_sequence_.load(std::memory_order_acquire);
  if (read_sequence == write_sequence)
  {
    return false;
  }

  auto & slot = touch_publish_queue_[read_sequence % kPublishQueueCapacity];
  if (!slot)
  {
    return false;
  }
  frame = std::move(*slot);
  slot.reset();
  touch_publish_read_sequence_.store(read_sequence + 1, std::memory_order_release);
  return true;
}

auto Revo3TouchPipeline::Impl::start_touch_publishing() -> void
{
  if (!touch_available_ || !touch_config_.publish_raw_topics ||
    touch_publish_thread_.joinable())
  {
    return;
  }

  reset_touch_publish_queue();
  stop_touch_publish_thread_.store(false, std::memory_order_relaxed);
  touch_publish_thread_ = std::thread(&Revo3TouchPipeline::Impl::touch_publish_loop, this);
}

auto Revo3TouchPipeline::Impl::stop_touch_publishing() -> void
{
  stop_touch_publish_thread_.store(true, std::memory_order_release);
  {
    std::lock_guard<std::mutex> wake_lock(touch_publish_wakeup_mutex_);
  }
  touch_publish_wakeup_.notify_all();
  if (touch_publish_thread_.joinable())
  {
    touch_publish_thread_.join();
  }
  reset_touch_publish_queue();
}

auto Revo3TouchPipeline::Impl::touch_publish_loop() -> void
{
  while (true)
  {
    {
      std::unique_lock<std::mutex> wake_lock(touch_publish_wakeup_mutex_);
      touch_publish_wakeup_.wait(
        wake_lock,
        [this]()
        {
          return stop_touch_publish_thread_.load(std::memory_order_acquire) ||
                 touch_publish_write_sequence_.load(std::memory_order_acquire) !=
                 touch_publish_read_sequence_.load(std::memory_order_acquire);
        });
    }

    Revo3Api::TouchFrame latest_frame{};
    Revo3Api::TouchFrame queued_frame{};
    bool have_frame = false;
    while (try_dequeue_touch_frame(queued_frame))
    {
      latest_frame = std::move(queued_frame);
      have_frame = true;
    }

    if (have_frame)
    {
      try
      {
        publish_touch_frame(std::move(latest_frame));
      }
      catch (const std::exception & error)
      {
        frame_errors_.failure(system_name_ + " publish", "exception", error.what());
      }
    }

    if (stop_touch_publish_thread_.load(std::memory_order_acquire) &&
      touch_publish_write_sequence_.load(std::memory_order_acquire) ==
      touch_publish_read_sequence_.load(std::memory_order_acquire))
    {
      break;
    }
  }
}

auto Revo3TouchPipeline::Impl::reset_touch_runtime() -> void
{
  stop_touch_publishing();
  touch_frame_publisher_.reset();
  touch_node_.reset();
  touch_layout_.reset();
  touch_available_ = false;
  reset_touch_state_buffers();
}


auto Revo3TouchPipeline::Impl::initialize(
  const hardware_interface::HardwareInfo & info, const Config & config) -> bool
{
  reset();
  touch_config_ = config;
  system_name_ = info.name;
  touch_sensor_names_.fill({});

  std::array<bool, kModuleSlotCount> module_ids_seen{};
  if (info.sensors.size() != kModuleSlotCount)
  {
    REVO3_LOG_ERROR(
      "Expected %zu touch sensor slots but URDF defines %zu sensors",
      kModuleSlotCount, info.sensors.size());
    return false;
  }

  for (const auto & sensor : info.sensors)
  {
    const auto module_id_parameter = sensor.parameters.find("module_id");
    if (module_id_parameter == sensor.parameters.end())
    {
      REVO3_LOG_ERROR("Sensor %s has no module_id parameter", sensor.name.c_str());
      return false;
    }

    std::size_t parsed_characters = 0;
    std::size_t slot = 0;
    try
    {
      slot = std::stoul(module_id_parameter->second, &parsed_characters);
    }
    catch (const std::exception & error)
    {
      REVO3_LOG_ERROR(
        "Invalid module_id for sensor %s: %s", sensor.name.c_str(), error.what());
      return false;
    }
    if (parsed_characters != module_id_parameter->second.size() ||
      slot >= kModuleSlotCount || module_ids_seen[slot])
    {
      REVO3_LOG_ERROR(
        "Sensor %s has invalid or duplicate module_id=%s",
        sensor.name.c_str(), module_id_parameter->second.c_str());
      return false;
    }
    if (sensor.state_interfaces.size() != kTouchStateInterfaceNames.size())
    {
      REVO3_LOG_ERROR(
        "Touch sensor %s must define exactly %zu state interfaces",
        sensor.name.c_str(), kTouchStateInterfaceNames.size());
      return false;
    }
    for (const auto * expected_interface : kTouchStateInterfaceNames)
    {
      const auto found = std::find_if(
        sensor.state_interfaces.begin(), sensor.state_interfaces.end(),
        [expected_interface](const auto & interface)
        {return interface.name == expected_interface;});
      if (found == sensor.state_interfaces.end())
      {
        REVO3_LOG_ERROR(
          "Touch sensor %s is missing state interface %s",
          sensor.name.c_str(), expected_interface);
        return false;
      }
    }
    touch_sensor_names_[slot] = sensor.name;
    module_ids_seen[slot] = true;
    REVO3_LOG_INFO("  TouchSensor[module_id=%zu] = %s", slot, sensor.name.c_str());
  }

  reset_touch_state_buffers();
  return true;
}

auto Revo3TouchPipeline::Impl::configure(
  Revo3Api & api, std::uint8_t slave_id,
  const Revo3Api::DeviceInfoData & device_info) -> bool
{
  reset_touch_runtime();
  slave_id_ = slave_id;
  device_info_ = device_info;
  if (!touch_config_.enabled)
  {
    REVO3_LOG_INFO("Touch disabled: skipping touch setup, acquisition and publication");
    return true;
  }
  if (!configure_touch(api))
  {
    reset_touch_runtime();
    if (touch_config_.required)
    {
      reset();
      return false;
    }
    REVO3_LOG_WARN(
      "Touch setup failed but touch_required=false; continuing with motor control "
      "and touch telemetry disabled");
    return true;
  }
  return true;
}

auto Revo3TouchPipeline::Impl::activate() -> void
{
  reset_touch_state_buffers();
  if (touch_available_)
  {
    start_touch_publishing();
  }
}

auto Revo3TouchPipeline::Impl::deactivate() -> void
{
  stop_touch_publishing();
  reset_touch_state_buffers();
}

auto Revo3TouchPipeline::Impl::reset() -> void
{
  reset_touch_runtime();
  slave_id_ = 0;
  device_info_ = Revo3Api::DeviceInfoData{};
}

auto Revo3TouchPipeline::Impl::append_state_interfaces(
  std::vector<hardware_interface::StateInterface> & interfaces) -> void
{
  for (std::size_t slot = 0; slot < kModuleSlotCount; ++slot)
  {
    const auto & name = touch_sensor_names_[slot];
    auto & state = hw_touch_states_[slot];
    interfaces.emplace_back(name, "sample_state", &state.sample_state);
    interfaces.emplace_back(name, "force_z", &state.force_z);
    interfaces.emplace_back(name, "sensor_fault_code", &state.sensor_fault_code);
    interfaces.emplace_back(name, "frame_sequence", &state.frame_sequence);
  }
}

auto Revo3TouchPipeline::Impl::update_exported_state() -> void
{
  if (touch_config_.publish_summary && touch_available_) update_exported_touch_state();
}

Revo3TouchPipeline::Revo3TouchPipeline()
: impl_(std::make_unique<Impl>())
{
}

Revo3TouchPipeline::~Revo3TouchPipeline()
{
  impl_->reset();
}

auto Revo3TouchPipeline::initialize(
  const hardware_interface::HardwareInfo & info, const Config & config) -> bool
{
  return impl_->initialize(info, config);
}

auto Revo3TouchPipeline::configure(
  Revo3Api & api, std::uint8_t slave_id,
  const Revo3Api::DeviceInfoData & device_info) -> bool
{
  return impl_->configure(api, slave_id, device_info);
}

auto Revo3TouchPipeline::available() const -> bool
{
  return impl_->available();
}

auto Revo3TouchPipeline::activate() -> void
{
  impl_->activate();
}

auto Revo3TouchPipeline::deactivate() -> void
{
  impl_->deactivate();
}

auto Revo3TouchPipeline::reset() -> void
{
  impl_->reset();
}

auto Revo3TouchPipeline::append_state_interfaces(
  std::vector<hardware_interface::StateInterface> & interfaces) -> void
{
  impl_->append_state_interfaces(interfaces);
}

auto Revo3TouchPipeline::update_exported_state() -> void
{
  impl_->update_exported_state();
}

auto Revo3TouchPipeline::accept_frame(Revo3Api::TouchFrame && frame) -> void
{
  impl_->accept_frame(std::move(frame));
}

}  // namespace revo3_driver
