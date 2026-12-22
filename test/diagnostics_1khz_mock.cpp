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
#include <array>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "allocation_counter.hpp"
#include "dynamixel_hardware_interface/diagnostics/diagnostic_reporter.hpp"

using dynamixel_hardware_interface::test::allocation_count;
using dynamixel_hardware_interface::test::count_allocations;

int run(int argc, char ** argv)
{
  namespace diag = dynamixel_hardware_interface::diagnostics;
  using namespace std::chrono_literals;
  const std::string mode = argc > 1 ? argv[1] : "mixed";
  if (mode != "baseline" && mode != "mixed" && mode != "stalled" && mode != "imu") {
    std::cerr << "Usage: diagnostics_1khz_mock [baseline|mixed|stalled|imu]\n";
    return 2;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("dhi_diagnostics_1khz_mock");
  std::array<double, 7> codes{};
  std::array<double, 7> hardware_errors{};
  std::array<double, 7> imu_counts{}, imu_sequences{}, imu_latched{};
  double imu_validity = 1023, imu_orientation = 9, imu_gyro_cal = 129;
  diag::HealthChannel channel(codes.size());
  std::vector<diag::DeviceIdentity> devices;
  for (std::size_t i = 0; i < codes.size(); ++i) {
    channel.bind(i, &codes[i], &hardware_errors[i]);
    if (mode == "imu") {
      channel.bindImu(i, &imu_counts[i], &imu_sequences[i], &imu_validity, &imu_latched[i],
        &imu_orientation, &imu_gyro_cal);
    }
    devices.push_back({200, static_cast<int>(21 + i), "synthetic_joint_" + std::to_string(i)});
  }
  std::unique_ptr<diag::DiagnosticReporter> reporter;
  if (mode == "mixed") {
    reporter = std::make_unique<diag::DiagnosticReporter>(
      node, channel, "mock", "NO_HARDWARE", devices, 5, 500);
  }
  // Wait for discovery so the subscriber sees the full fault interval.
  if (mode == "mixed") {
    const char * ready_file = std::getenv("DHI_DIAGNOSTICS_MOCK_READY_FILE");
    if (ready_file && *ready_file) {
      channel.phase(diag::Phase::Initializing, diag::steadyNowNs());
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (!std::filesystem::exists(ready_file)) {
        if (std::chrono::steady_clock::now() >= deadline) {
          std::cerr << "FAIL: app did not acknowledge the mock diagnostic stream\n";
          return 1;
        }
        std::this_thread::sleep_for(10ms);
      }
    }
  }
  auto * capture = mode == "baseline" ? nullptr : &channel;
  channel.phase(diag::Phase::Running, diag::steadyNowNs());
  constexpr std::size_t cycles = 5000;
  std::vector<int64_t> durations(cycles);
  std::vector<int64_t> lateness(cycles);
  auto next = std::chrono::steady_clock::now();
  std::size_t execution_overruns = 0;
  std::size_t scheduled_deadline_misses = 0;
  for (std::size_t i = 0; i < cycles; ++i) {
    std::this_thread::sleep_until(next);
    codes[3] = i >= 1000 && i < 2000 ? 4 : 0;
    const bool failed = i >= 2000 && i < 3000;
    for (std::size_t device = 0; device < imu_counts.size(); ++device) {
      if (!failed) {++imu_counts[device]; ++imu_sequences[device];}
    }
    const auto begin = std::chrono::steady_clock::now();
    lateness[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(begin - next).count();
    count_allocations = true;
    if (capture) {
      capture->read(failed ? -7 : 0, !failed, diag::steadyNowNs(), true, failed ? -3001 : 0);
      const bool write_failed = i >= 3500 && i < 4000;
      capture->write({write_failed ? -6 : 0, true, write_failed ? -1001 : 0}, diag::steadyNowNs());
    }
    count_allocations = false;
    const auto end = std::chrono::steady_clock::now();
    durations[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin).count();
    execution_overruns += durations[i] > 1000000;
    scheduled_deadline_misses += end > next + 1ms;
    next += 1ms;
  }
  reporter.reset();  // Release the consumer before reading the last frame.
  if (mode == "stalled") {
    diag::HealthFrame final;
    if (!channel.take(final) || final.devices[3].last_error_code != 4 ||
      final.devices[3].fault_changes != 1 || final.read_failures != 1000 ||
      final.devices[3].fault_occurrences != 1 || final.devices[3].fault_clearances != 1)
    {
      std::cerr << "FAIL: stalled consumer lost fault evidence\n";
      return 1;
    }
  }
  std::sort(durations.begin(), durations.end());
  std::sort(lateness.begin(), lateness.end());
  std::cout << "{\"mode\":\"" << mode << "\",\"cycles\":" << cycles <<
    ",\"devices\":7,\"frame_bytes\":" << sizeof(diag::HealthFrame) <<
    ",\"capture_p50_ns\":" << durations[cycles / 2] <<
    ",\"capture_p99_ns\":" << durations[cycles * 99 / 100] <<
    ",\"capture_p999_ns\":" << durations[cycles * 999 / 1000] <<
    ",\"capture_max_ns\":" << durations.back() <<
    ",\"capture_cpp_allocations\":" << allocation_count <<
    ",\"capture_over_1ms\":" << execution_overruns <<
    ",\"scheduled_deadline_misses\":" << scheduled_deadline_misses <<
    ",\"wake_lateness_max_ns\":" << lateness.back() << "}\n";
  rclcpp::shutdown();
  return allocation_count == 0 ? 0 : 1;
}

int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
