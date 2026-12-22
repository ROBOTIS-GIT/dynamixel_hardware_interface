// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Woojin Wie

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__CHANNEL_TIMING_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__CHANNEL_TIMING_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace dynamixel_hardware_interface::diagnostics
{
// 4 us bins from -2048 to 2048 us. Overflow bins use the observed extremes.
struct TimingHistogram
{
  std::array<uint32_t, 1027> bins{};
  uint32_t count{};
  int64_t maximum{};

  void add(int64_t us) noexcept
  {
    maximum = count ? std::max(maximum, us) : us;
    ++count;
    const std::size_t index = us < -2048 ? 0 : us > 2048 ? bins.size() - 1 :
      1 + static_cast<std::size_t>((us + 2051) / 4);
    ++bins[index];
  }

  // Reporter thread only. Returns the upper edge of the bin.
  int64_t percentile(unsigned percent) const noexcept
  {
    uint64_t rank = (static_cast<uint64_t>(count) * percent + 99) / 100;
    for (std::size_t i = 0; i < bins.size(); ++i) {
      if (rank <= bins[i]) {
        if (!i) {return -2049;}
        if (i + 1 == bins.size()) {return maximum;}
        return std::min<int64_t>(maximum, static_cast<int64_t>(i - 1) * 4 - 2048);
      }
      rank -= bins[i];
    }
    return maximum;
  }
};

struct TimingWindow
{
  int64_t end_ns{};
  TimingHistogram arrival_offset, read_duration, tx_interval;
  uint32_t tx_gaps{};
  double gap_threshold_us{};
};
}  // namespace dynamixel_hardware_interface::diagnostics

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__CHANNEL_TIMING_HPP_
