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
#include <new>
#include <string>
#include <thread>
#include <vector>

#include "dynamixel_hardware_interface/diagnostics/diagnostic_reporter.hpp"

namespace
{
thread_local bool count_allocations = false;
thread_local std::size_t capture_allocations = 0;
}
void * operator new(std::size_t size)
{
  if (count_allocations) {++capture_allocations;}
  if (void * memory = std::malloc(size ? size : 1)) {return memory;}
  throw std::bad_alloc();
}
void * operator new[](std::size_t size) {return ::operator new(size);}
[[gnu::noinline]] void operator delete(void * memory) noexcept {std::free(memory);}
[[gnu::noinline]] void operator delete[](void * memory) noexcept {std::free(memory);}
[[gnu::noinline]] void operator delete(void * memory, std::size_t) noexcept {std::free(memory);}
[[gnu::noinline]] void operator delete[](void * memory, std::size_t) noexcept {std::free(memory);}
void * operator new(std::size_t size, std::align_val_t alignment)
{
  if (count_allocations) {++capture_allocations;}
  void * memory = nullptr;
  if (posix_memalign(&memory, static_cast<std::size_t>(alignment), size ? size : 1) == 0) {
    return memory;
  }
  throw std::bad_alloc();
}
void * operator new[](std::size_t size, std::align_val_t alignment)
{
  return ::operator new(size, alignment);
}
[[gnu::noinline]] void operator delete(void * memory, std::align_val_t) noexcept
{
  std::free(memory);
}
[[gnu::noinline]] void operator delete[](void * memory, std::align_val_t) noexcept
{
  std::free(memory);
}
[[gnu::noinline]] void operator delete(void * memory, std::size_t, std::align_val_t) noexcept
{
  std::free(memory);
}
[[gnu::noinline]] void operator delete[](void * memory, std::size_t, std::align_val_t) noexcept
{
  std::free(memory);
}

int main(int argc, char ** argv)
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
      capture->write(write_failed ? -6 : 0, diag::steadyNowNs(), true, write_failed ? -1001 : 0);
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
    ",\"capture_cpp_allocations\":" << capture_allocations <<
    ",\"capture_over_1ms\":" << execution_overruns <<
    ",\"scheduled_deadline_misses\":" << scheduled_deadline_misses <<
    ",\"wake_lateness_max_ns\":" << lateness.back() << "}\n";
  rclcpp::shutdown();
  return capture_allocations == 0 ? 0 : 1;
}
