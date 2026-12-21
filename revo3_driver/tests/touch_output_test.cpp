// SPDX-License-Identifier: Apache-2.0
#include "../src/touch_output.hpp"

#include <vector>

namespace
{
struct FakeTouch
{
  revo3::TouchReadMode mode{revo3::TouchReadMode::LegacyForceSummary};
  bool fixed_mode{true};
  std::vector<int> configured;

  revo3::TouchReadMode read_mode() const
  {
    if (fixed_mode)
    {
      throw revo3::SdkError("fixed mode", revo3::SdkErrorCode::UnsupportedCapability);
    }
    return mode;
  }

  void set_read_mode(revo3::TouchReadMode value) {mode = value;}
  void set_value_mode(revo3::TouchValueMode value, int id)
  {
    if (value != revo3::TouchValueMode::Force) throw std::runtime_error("expected force");
    configured.push_back(id);
  }
  revo3::TouchValueMode value_mode(int id) const
  {
    if (configured.back() != id) throw std::runtime_error("wrong module");
    return revo3::TouchValueMode::Force;
  }
};
}  // namespace

int main()
{
  FakeTouch touch;
  revo3::TouchLayout layout;
  for (int id = 0; id < 11; ++id)
  {
    revo3::TouchModuleLayout module;
    module.module_id = id;
    module.layout_id = "high_density_matrix_" + std::to_string(id);
    module.signals = {revo3::TouchSignal::TouchPoint};
    module.point_count = 36;
    layout.modules.push_back(module);
  }
  revo3_driver::configure_point_output(touch, layout);
  if (touch.configured != std::vector<int>{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10}) return 1;

  touch.fixed_mode = false;
  touch.configured.clear();
  layout.modules = {layout.modules.back()};
  layout.modules.front().layout_id = "opaque-sdk-id";
  revo3_driver::configure_point_output(touch, layout);
  if (touch.mode != revo3::TouchReadMode::PointArray ||
    touch.configured != std::vector<int>{10}) return 1;

  for (auto & module : layout.modules)
  {
    module.signals.clear();
    if (revo3_driver::declares_touch_points(module)) return 1;
    module.signals = {revo3::TouchSignal::TouchPoint};
    module.point_count = 0;
  }
  try
  {
    revo3_driver::configure_point_output(touch, layout);
    return 1;
  }
  catch (const std::runtime_error &)
  {
    return 0;
  }
}
