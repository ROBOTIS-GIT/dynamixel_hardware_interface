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

#include "dynamixel_hardware_interface/recovery_gate.hpp"
#include <map>
#include <mutex>
#include "dynamixel_hardware_interface/diagnostics/diagnostic_reporter.hpp"

namespace dynamixel_hardware_interface
{
std::shared_ptr<RecoveryGate> RecoveryGate::acquire(const std::string & topic)
{
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<RecoveryGate>> receivers;
  std::lock_guard<std::mutex> lock(mutex);
  auto receiver = receivers[topic].lock();
  if (!receiver) {
    receiver = std::shared_ptr<RecoveryGate>(new RecoveryGate(topic));
    receivers[topic] = receiver;
  }
  return receiver;
}

RecoveryGate::RecoveryGate(const std::string & topic)
{
  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  node_ = std::make_shared<rclcpp::Node>("dhi_recovery_gate", options);
  subscription_ = node_->create_subscription<std_msgs::msg::UInt64>(
    topic, rclcpp::QoS(1).reliable().durability_volatile(),
    [this, topic](const std_msgs::msg::UInt64 & msg) {
      const auto now = static_cast<uint64_t>(diagnostics::steadyNowNs());
      const bool allowed = msg.data > now && msg.data - now <= 250000000 &&
      node_->count_publishers(topic) == 1;
      expires_ns_.store(allowed ? static_cast<int64_t>(msg.data) : 0,
        std::memory_order_release);
    });
  executor_.add_node(node_);
  worker_ = std::thread([this]() {
        while (!stop_.load() && rclcpp::ok()) {
          executor_.spin_some(std::chrono::milliseconds(5));
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });
}

RecoveryGate::~RecoveryGate()
{
  stop_ = true;
  if (worker_.joinable()) {worker_.join();}
}
}  // namespace dynamixel_hardware_interface
