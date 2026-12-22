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
// Authors: Wonho Yun, Woojin Wie

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__OPTIMIZED_HOLD_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__OPTIMIZED_HOLD_HPP_

#include <cstdint>
#include <string>
#include "dynamixel_hardware_interface/diagnostics/health_channel.hpp"

namespace rclcpp {class Logger;}
namespace dynamixel_hardware_interface::diagnostics
{
enum class HoldCause : uint8_t {Rx, Tx};
inline constexpr unsigned kOptimizedHoldWrites = 5;

struct HoldSnapshot
{
  uint64_t starts{}, rearms{};
  HoldCause cause{HoldCause::Rx};
  int sdk_result{};
};

class OptimizedHoldWarnings
{
public:
  // The bus thread records failed transfers that start or renew a hold.
  void record(bool new_streak, HoldCause cause, int sdk_result) noexcept
  {
    if (new_streak) {
      ++producer_.starts;
      producer_.cause = cause;
      producer_.sdk_result = sdk_result;
    } else {
      ++producer_.rearms;
    }
    mailbox_.put(producer_);
  }

  // The diagnostics worker or the ROS timer consumes events, never both.
  HoldSnapshot report(
    const rclcpp::Logger & logger, const std::string & component,
    const std::string & port, bool final = false);

private:
  LatestFrame<HoldSnapshot> mailbox_;
  HoldSnapshot producer_{}, consumer_{};
  uint64_t reported_{};
  int64_t next_warn_ns_{};
};
}  // namespace dynamixel_hardware_interface::diagnostics

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__OPTIMIZED_HOLD_HPP_
