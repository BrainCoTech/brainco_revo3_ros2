// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <utility>

namespace revo3_driver
{

/// Lock-free latest-value handoff for exactly one producer and one consumer.
///
/// The producer and consumer each own one slot while the third slot is exchanged
/// atomically. Publishing overwrites the previous unconsumed value, which is the
/// desired policy for realtime commands and hardware snapshots: consumers need
/// the newest coherent value, not a backlog of stale samples.
///
/// reset() may only be called while producer and consumer activity is stopped.
template<typename T>
class LatestValueBuffer
{
public:
  LatestValueBuffer()
  {
    reset(T{});
  }

  explicit LatestValueBuffer(const T & initial_value)
  {
    reset(initial_value);
  }

  LatestValueBuffer(const LatestValueBuffer &) = delete;
  auto operator=(const LatestValueBuffer &) -> LatestValueBuffer & = delete;

  auto reset(const T & initial_value) -> void
  {
    slots_.fill(initial_value);
    producer_index_ = 0;
    consumer_index_ = 2;
    middle_.store(1, std::memory_order_relaxed);
  }

  auto publish(const T & value) -> void
  {
    slots_[producer_index_] = value;
    const auto previous_middle = middle_.exchange(
      static_cast<std::uint8_t>(producer_index_ | kDirtyBit),
      std::memory_order_acq_rel);
    producer_index_ = static_cast<std::uint8_t>(previous_middle & kIndexMask);
  }

  auto publish(T && value) -> void
  {
    slots_[producer_index_] = std::move(value);
    const auto previous_middle = middle_.exchange(
      static_cast<std::uint8_t>(producer_index_ | kDirtyBit),
      std::memory_order_acq_rel);
    producer_index_ = static_cast<std::uint8_t>(previous_middle & kIndexMask);
  }

  /// Copy the newest completely published value into out. Returns true when a
  /// newer publication was consumed; false means out receives the same latest
  /// value as the consumer's preceding call.
  [[nodiscard]] auto read_latest(T & out) -> bool
  {
    const auto observed_middle = middle_.load(std::memory_order_acquire);
    const bool updated = (observed_middle & kDirtyBit) != 0;
    if (updated)
    {
      const auto previous_middle = middle_.exchange(
        consumer_index_, std::memory_order_acq_rel);
      consumer_index_ = static_cast<std::uint8_t>(previous_middle & kIndexMask);
    }
    out = slots_[consumer_index_];
    return updated;
  }

private:
  static constexpr std::uint8_t kDirtyBit{0x80};
  static constexpr std::uint8_t kIndexMask{0x03};

  std::array<T, 3> slots_{};
  std::uint8_t producer_index_{0};
  std::uint8_t consumer_index_{2};
  std::atomic<std::uint8_t> middle_{1};
};

}  // namespace revo3_driver
