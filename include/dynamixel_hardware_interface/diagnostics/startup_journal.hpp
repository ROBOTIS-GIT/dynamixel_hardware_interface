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

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__STARTUP_JOURNAL_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__STARTUP_JOURNAL_HPP_

#include <chrono>
#include <filesystem>
#include <string>
#include <vector>

#include "dynamixel_hardware_interface/diagnostics/diagnostic_reporter.hpp"

namespace dynamixel_hardware_interface::diagnostics
{
std::filesystem::path startupRunDirectory(
  const std::string & directory,
  const std::string & run_id);
std::string startupComponentFilename(const std::string & component);

// Use a local Linux filesystem during on_init() only.
class StartupJournal
{
public:
  StartupJournal(const std::string & directory, std::string run_id, std::string component);
  void record(
    const HealthFrame & frame, const std::string & port,
    const std::vector<DeviceIdentity> & devices);
  const std::filesystem::path & path() const {return path_;}

private:
  std::filesystem::path path_;
  std::string run_id_;
  std::string component_;
  std::string attempt_id_;
};

diagnostic_msgs::msg::DiagnosticArray readStartupRecord(const std::filesystem::path & path);
// Keep startup history separate from live diagnostics.
diagnostic_msgs::msg::DiagnosticStatus replayStartupRecord(
  const diagnostic_msgs::msg::DiagnosticArray & record, const std::string & run_id,
  int64_t now_unix_ns, std::chrono::nanoseconds incomplete_timeout);
}  // namespace dynamixel_hardware_interface::diagnostics

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__STARTUP_JOURNAL_HPP_
