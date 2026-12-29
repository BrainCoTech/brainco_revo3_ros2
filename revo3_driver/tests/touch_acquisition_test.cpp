// SPDX-License-Identifier: Apache-2.0
#include "../src/touch_acquisition.hpp"
#include "../src/io_schedule.hpp"
#include <cstdlib>
#include <iostream>

using namespace revo3_driver;
using namespace std::chrono_literals;

int main()
{
  Revo3Api::TouchLayout layout;
  for (const auto id : {10, 2, 0, 6})
  {
    Revo3Api::TouchModuleLayout module;
    module.module_id = id;
    module.region = id == 0 ? TouchRegion::kPalm : TouchRegion::kFingertip;
    layout.modules.push_back(module);
  }
  auto select = [&](const std::string & text) {
      return select_touch_modules(layout, parse_touch_regions(text));
    };
  if (!select("all").empty()) return 1;
  if (select("fingertip") != std::vector<uint8_t>{10, 2, 6}) return 2;
  if (select("palm, fingertip") != std::vector<uint8_t>{0, 10, 2, 6}) return 3;
  for (auto value : {"", "unknown", "all,palm", "palm,palm", "palm,", "palm,finger_pad"})
  {
    try
    {
      select(value);
      return 4;
    }
    catch (const std::invalid_argument &) {}
  }
  layout.modules.front().region = TouchRegion::kFingerPad;
  if (select("finger_pad") != std::vector<uint8_t>{10}) return 5;

  const IoSchedule::Time start{};
  IoSchedule schedule(start, 5ms, 2ms, 1s, true);
  schedule.motor.complete(start + 1ms, true);
  schedule.touch.complete(start + 1500us, true);
  if (schedule.wake_at() != start + 2ms || schedule.motor.due != start + 5ms) return 6;
  schedule.touch.complete(start + 23ms, true);
  if (schedule.touch.due != start + 23ms) return 7;
  schedule.touch.complete(start + 24ms, false);
  if (schedule.touch.due != start + 26ms) return 8;

  schedule.motor.complete(start + 1s, true);
  if (schedule.motor.due != start + 995ms) return 12;

  // Synthetic SDK durations: 3 ms motor, 7 ms touch, 1 ms health.
  for (int hz : {0, 30, 60, 90, 200})
  {
    IoSchedule io(start, 5ms, 1000000000ns / std::max(1, hz), 1s, hz != 0);
    int motors = 0, touches = 0;
    auto now = start;
    while (now < start + 10s)
    {
      now = std::max(now, io.wake_at());
      if (now >= start + 10s) break;
      if (now >= io.motor.due)
      {
        ++motors;
        now += 3ms;
        io.motor.complete(now, true);
      }
      if (now >= io.health.due)
      {
        now += 1ms;
        io.health.complete(now, true);
      }
      if (now >= io.touch.due)
      {
        ++touches;
        now += 7ms;
        io.touch.complete(now, true);
      }
    }
    std::cout << "target=" << hz << " motor=" << motors / 10.0
              << " touch=" << touches / 10.0 << std::endl;
    if (!hz && (touches || motors != 2000)) return 9;
    if (hz == 30 && motors < 1990) return 13;
    if (hz && hz <= 90 && std::abs(touches - 10 * hz) > 2) return 10;
    if (hz == 200 && (motors < 990 || touches < 990 || touches > 1001)) return 11;
  }
  return 0;
}
