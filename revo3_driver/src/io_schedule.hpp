// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <chrono>

namespace revo3_driver
{
struct IoSchedule
{
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  using Duration = Clock::duration;

  struct Task
  {
    Time due;
    Duration period;
    Duration max_lag{};

    void complete(Time finished, bool success)
    {
      // Preserve phase through short stalls, but bound catch-up after a
      // long one. Every dispatch reads fresh inputs, never queued commands.
      due = success ? std::max(due + period, finished - max_lag) : finished + period;
    }
  };

  IoSchedule(Time start, Duration motor_period, Duration touch_period,
    Duration health_period, bool touch_enabled)
  : motor{start, motor_period, motor_period},
    touch{touch_enabled ? start : Time::max(), touch_period},
    health{start + health_period, health_period} {}

  Time wake_at() const {return std::min({motor.due, touch.due, health.due});}

  Task motor;
  Task touch;
  Task health;
};
}  // namespace revo3_driver
