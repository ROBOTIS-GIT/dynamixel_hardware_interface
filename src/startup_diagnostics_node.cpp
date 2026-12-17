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

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "dynamixel_hardware_interface/diagnostics/startup_journal.hpp"

namespace diag = dynamixel_hardware_interface::diagnostics;
using Array = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;

class StartupDiagnosticsNode : public rclcpp::Node
{
public:
  StartupDiagnosticsNode()
  : Node("dhi_startup_diagnostics")
  {
    const auto directory = declare_parameter<std::string>("journal_directory", "");
    run_id_ = declare_parameter<std::string>("run_id", "");
    directory_ = diag::startupRunDirectory(directory, run_id_);
    const auto timeout_ms = declare_parameter<int64_t>("incomplete_timeout_ms", 10000);
    if (timeout_ms < 1 || timeout_ms > 3600000) {
      throw std::invalid_argument("incomplete_timeout_ms must be 1..3600000");
    }
    incomplete_timeout_ = std::chrono::milliseconds(timeout_ms);
    publisher_ = create_publisher<Array>("/diagnostics",
      rclcpp::QoS(1).reliable().transient_local());
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publishRecords();});
    RCLCPP_INFO(get_logger(), "Reading startup history from %s", directory_.c_str());
  }

private:
  void publishRecords()
  {
    Array message;
    message.header.stamp = now();
    Status observer;
    observer.name = "dhi_startup/observer";
    observer.hardware_id = directory_.string();
    observer.level = Status::OK;
    observer.message = "Startup record observer is running; no claim about runtime health";
    const auto wall_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    try {
      std::vector<std::filesystem::path> paths;
      if (std::filesystem::exists(directory_)) {
        for (const auto & entry : std::filesystem::directory_iterator(directory_)) {
          if (entry.is_regular_file() && !entry.is_symlink() &&
            entry.path().extension() == ".cdr")
          {
            if (paths.size() >= 128) {throw std::runtime_error("Too many startup record files");}
            paths.push_back(entry.path());
          }
        }
      }
      std::sort(paths.begin(), paths.end());
      for (const auto & path : paths) {
        try {
          auto status = diag::replayStartupRecord(
            diag::readStartupRecord(path), run_id_, wall_now, incomplete_timeout_);
          const auto component = status.name.substr(std::string("dhi_startup/").size());
          if (path.filename() != diag::startupComponentFilename(component)) {
            throw std::runtime_error("Startup component/filename mismatch");
          }
          message.status.push_back(std::move(status));
        } catch (const std::exception & error) {
          Status invalid;
          invalid.name = "dhi_startup/invalid/" + path.filename().string();
          invalid.hardware_id = path.string();
          invalid.level = Status::ERROR;
          invalid.message = std::string("Cannot read startup record: ") + error.what();
          message.status.push_back(std::move(invalid));
          observer.level = Status::ERROR;
          observer.message = "One or more startup records could not be read";
        }
      }
      if (paths.empty()) {
        observer.level = Status::STALE;
        observer.message = "No startup records for this run; initialization is not confirmed";
      }
    } catch (const std::exception & error) {
      observer.level = Status::ERROR;
      observer.message = std::string("Cannot inspect startup journal: ") + error.what();
    }
    message.status.push_back(std::move(observer));
    publisher_->publish(message);
  }

  std::filesystem::path directory_;
  std::string run_id_;
  std::chrono::nanoseconds incomplete_timeout_{};
  rclcpp::Publisher<Array>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<StartupDiagnosticsNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("dhi_startup_diagnostics"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
