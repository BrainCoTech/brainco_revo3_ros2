// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <stdexcept>
#include <string>

#include <revo3/revo3.hpp>

namespace revo3_driver
{
inline bool declares_touch_points(const revo3::TouchModuleLayout & module)
{
  return std::find(module.signals.begin(), module.signals.end(), revo3::TouchSignal::TouchPoint)
         != module.signals.end();
}

template<typename Touch>
void configure_point_output(Touch & touch, const revo3::TouchLayout & layout)
{
  for (const auto & module : layout.modules)
  {
    if (!declares_touch_points(module) || module.point_count == 0)
    {
      throw std::runtime_error(
        "Expected a non-empty TouchPoint array for module " + std::to_string(module.module_id));
    }
  }

  // Only devices with a selectable read mode can be left in legacy summary mode.
  bool needs_point_mode = false;
  try
  {
    needs_point_mode = touch.read_mode() != revo3::TouchReadMode::PointArray;
  }
  catch (const revo3::SdkError & error)
  {
    if (error.code() != revo3::SdkErrorCode::UnsupportedCapability) throw;
  }
  if (needs_point_mode)
  {
    touch.set_read_mode(revo3::TouchReadMode::PointArray);
    if (touch.read_mode() != revo3::TouchReadMode::PointArray)
    {
      throw std::runtime_error("Touch device did not remain in point-array mode");
    }
  }

  for (const auto & module : layout.modules)
  {
    const auto id = static_cast<int>(module.module_id);
    touch.set_value_mode(revo3::TouchValueMode::Force, id);
    if (touch.value_mode(id) != revo3::TouchValueMode::Force)
    {
      throw std::runtime_error(
        "Failed to verify calibrated-force mode for module " + std::to_string(id));
    }
  }
}
}  // namespace revo3_driver
