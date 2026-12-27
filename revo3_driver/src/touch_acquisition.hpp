// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include "revo3_driver/revo3_hand_api.hpp"

namespace revo3_driver
{
// Empty selection is reserved for the SDK's unfiltered snapshot().
inline auto parse_touch_regions(const std::string & value) -> std::vector<TouchRegion>
{
  if (value == "all") return {};
  std::vector<TouchRegion> regions;
  std::size_t start = 0;
  while (true)
  {
    const auto end = value.find(',', start);
    auto token = value.substr(start, end - start);
    token.erase(0, token.find_first_not_of(" \t"));
    token.erase(token.find_last_not_of(" \t") + 1);
    TouchRegion region;
    if (token == "fingertip") region = TouchRegion::kFingertip;
    else if (token == "finger_pad") region = TouchRegion::kFingerPad;
    else if (token == "palm") region = TouchRegion::kPalm;
    else throw std::invalid_argument("Invalid touch_regions: " + value);
    if (std::find(regions.begin(), regions.end(), region) != regions.end())
    {
      throw std::invalid_argument("Duplicate touch region: " + token);
    }
    regions.push_back(region);
    if (end == std::string::npos) return regions;
    start = end + 1;
  }
}

// Called after the pipeline validates public IDs (unique and in 0..10).
inline auto select_touch_modules(
  const Revo3Api::TouchLayout & layout, const std::vector<TouchRegion> & regions)
  -> std::vector<uint8_t>
{
  std::vector<uint8_t> ids;
  for (const auto region : regions)
  {
    const auto before = ids.size();
    for (const auto & module : layout.modules)
    {
      if (module.region == region) ids.push_back(static_cast<uint8_t>(module.module_id));
    }
    if (before == ids.size())
    {
      throw std::invalid_argument("Missing touch region ID " + std::to_string(
        static_cast<unsigned>(region)));
    }
  }
  return ids;
}

}  // namespace revo3_driver
