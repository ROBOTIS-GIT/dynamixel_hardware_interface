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

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__DIAGNOSTIC_REPORTER_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__DIAGNOSTIC_REPORTER_HPP_

#include <condition_variable>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "dynamixel_hardware_interface/diagnostics/optimized_hold.hpp"

namespace dynamixel_hardware_interface::diagnostics
{
struct DeviceIdentity
{
  int comm_id;
  int id;
  std::string name;
  std::string joint{};
  std::string type{};
  uint8_t firmware_version{0};
};
int64_t steadyNowNs() noexcept;
struct ResponseBoundary
{
  bool valid{false};
  int last_confirmed{-1}, first_unconfirmed{-1};
  std::string kind{"unknown"}, validation{"unavailable"};
  std::vector<int> confirmed, unconfirmed;
  int integrity_fault_expected_id{-1}, integrity_fault_offset{-1};
  int wire_id_untrusted{-1}, wire_error_untrusted{-1};
  int received_crc{-1}, computed_crc{-1};
};
ResponseBoundary decodeResponseEvidence(const ResponseEvidence & evidence);

// Format and allocate ROS messages outside the control loop.
diagnostic_msgs::msg::DiagnosticArray makeDiagnostics(
  const HealthFrame & frame, const std::string & component, const std::string & port,
  const std::vector<DeviceIdentity> & devices, int64_t now_ns, int64_t stale_ns,
  const ResponseEvidence * evidence = nullptr, const ResponseEvidence * first = nullptr);

class DiagnosticReporter
{
public:
  DiagnosticReporter(
    rclcpp::Node::SharedPtr node, HealthChannel & channel, std::string component,
    std::string port, std::vector<DeviceIdentity> devices, double rate_hz, double stale_ms,
    std::shared_ptr<OptimizedHoldWarnings> holds = nullptr);
  ~DiagnosticReporter();
  DiagnosticReporter(const DiagnosticReporter &) = delete;
  DiagnosticReporter & operator=(const DiagnosticReporter &) = delete;

private:
  void publish(bool final = false);
  void saveResponseEvent(const ResponseEvidence & evidence);
  rclcpp::Node::SharedPtr node_;
  HealthChannel & channel_;
  const std::string component_;
  const std::string port_;
  std::vector<DeviceIdentity> devices_;
  const int64_t stale_ns_;
  const std::string session_;
  std::shared_ptr<OptimizedHoldWarnings> holds_;
  uint64_t publication_sequence_{0};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  ResponseEvidence latest_response_{}, first_response_{};
  std::filesystem::path response_directory_{};
  uint64_t response_journal_errors_{0};
  TimingWindow latest_timing_{};
  HealthFrame latest_{};  // consumer-owned
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stop_{false};
  std::thread worker_;
};
}  // namespace dynamixel_hardware_interface::diagnostics

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__DIAGNOSTIC_REPORTER_HPP_
