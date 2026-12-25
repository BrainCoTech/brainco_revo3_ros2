// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"

#include "revo3_driver/revo3_hand_api.hpp"

namespace revo3_driver
{

/// Owns the complete touch data path: layout discovery, scalar state projection,
/// frame ingestion, scalar projection, bounded SPSC handoff, and ROS publication.
/// SDK acquisition is owned by Revo3HandHardware's single I/O worker so motor and
/// touch operations can never race on the shared physical transport.
class Revo3TouchPipeline
{
public:
  struct Config
  {
    // Derived from touch_mode; disabled paths do not acquire/process frames.
    bool enabled{true};
    bool publish_summary{true};
    // Publish the complete self-describing frame ROS topic.
    bool publish_raw_topics{false};
    // required=true makes any touch setup failure fail hardware configure.
    // required=false keeps motor control available when touch cannot initialize.
    bool required{false};
    // Target acquisition rate used by the shared I/O scheduler. The publisher
    // consumes the newest queued frame and may intentionally discard stale data.
    double publish_rate_hz{20.0};
    // Each volatile frame carries the static metadata required for decoding.
    std::string frame_topic{"touch/frame"};
    // Public SDK module IDs in acquisition order. Empty selects the full layout.
    std::vector<std::uint8_t> module_ids;
  };

  static constexpr std::size_t kModuleSlotCount{11};
  static constexpr std::size_t kStateInterfaceCount{4};

  Revo3TouchPipeline();
  ~Revo3TouchPipeline();

  Revo3TouchPipeline(const Revo3TouchPipeline &) = delete;
  auto operator=(const Revo3TouchPipeline &) -> Revo3TouchPipeline & = delete;
  Revo3TouchPipeline(Revo3TouchPipeline &&) = delete;
  auto operator=(Revo3TouchPipeline &&) -> Revo3TouchPipeline & = delete;

  /// Validate the ros2_control sensor declarations and retain immutable config.
  [[nodiscard]] auto initialize(
    const hardware_interface::HardwareInfo & info, const Config & config) -> bool;

  /// Use the connected API synchronously to discover/configure touch before the
  /// active I/O worker starts, then create publishers. The API is not retained.
  [[nodiscard]] auto configure(
    Revo3Api & api,
    std::uint8_t slave_id,
    const Revo3Api::DeviceInfoData & device_info) -> bool;

  /// True only when the connected hardware model advertises touch and a usable
  /// layout was discovered. The ros2_control touch slots remain exported either way.
  [[nodiscard]] auto available() const -> bool;

  /// Reset scalar states and start the optional ROS publication thread.
  auto activate() -> void;

  /// Stop publication and reset scalar states. Acquisition must already be stopped.
  auto deactivate() -> void;

  /// Stop all work and release publishers plus borrowed API references.
  auto reset() -> void;

  /// Append the 11 x 4 stable scalar state-interface handles.
  auto append_state_interfaces(
    std::vector<hardware_interface::StateInterface> & interfaces) -> void;

  /// Copy the latest sampled scalar projection into exported state storage.
  auto update_exported_state() -> void;

  /// Accept one completed SDK frame from the shared I/O worker. This is the sole
  /// active-state producer for scalar touch state and the raw publish queue.
  auto accept_frame(Revo3Api::TouchFrame && frame) -> void;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace revo3_driver
