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
// Author: Wonho Yun

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__RECOVERY_GATE_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__RECOVERY_GATE_HPP_
#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int64.hpp"

namespace dynamixel_hardware_interface
{
// The receiver updates a shared expiry time. Only the hardware thread owns the port.
class RecoveryGate
{
public:
  static std::shared_ptr<RecoveryGate> acquire(const std::string & topic);
  ~RecoveryGate();
  bool valid(int64_t now_ns) const noexcept
  {
    const auto expires = expires_ns_.load(std::memory_order_acquire);
    return now_ns < expires && expires - now_ns <= 250000000;
  }

private:
  explicit RecoveryGate(const std::string & topic);
  static_assert(std::atomic<int64_t>::is_always_lock_free);
  std::atomic<int64_t> expires_ns_{0};
  std::atomic<bool> stop_{false};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr subscription_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread worker_;
};
}  // namespace dynamixel_hardware_interface
#endif  // DYNAMIXEL_HARDWARE_INTERFACE__RECOVERY_GATE_HPP_
