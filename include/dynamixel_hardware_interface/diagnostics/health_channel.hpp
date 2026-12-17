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

#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <type_traits>

#include "dynamixel_hardware_interface/diagnostics/bus_protocol.hpp"
#include "dynamixel_hardware_interface/diagnostics/channel_timing.hpp"
#include "dynamixel_hardware_interface/diagnostics/response_evidence.hpp"

namespace dynamixel_hardware_interface::diagnostics
{
constexpr std::size_t kMaxDevices = 32;

enum class Phase : uint8_t {Initializing, Ready, Activating, Running, Inactive, Failed};
enum class Stage : uint8_t
{
  Parameters, Models, Port, DeviceInit, TorqueInit, InitItems, ReadSetup, WriteSetup,
  Interfaces, Activation
};

struct DeviceHealth
{
  int64_t sample_ns{0};
  int64_t last_fault_ns{0};
  uint64_t fault_changes{0};
  uint64_t samples{0};
  uint64_t fault_occurrences{0};
  uint64_t fault_clearances{0};
  int64_t last_fault_started_ns{0};
  int64_t last_fault_cleared_ns{0};
  uint8_t fields{0};  // bit 0: Error Code, bit 1: Hardware Error Status, bit 2: E-stop
  uint8_t error_code{0};
  uint8_t hardware_error{0};
  uint8_t last_error_code{0};
  uint8_t last_hardware_error{0};
  uint8_t estop_active{0};
  uint8_t last_estop_active{0};
  bool sampled{false};
  bool invalid_value{false};
  uint8_t imu_fields{0};
  uint8_t imu_orientation_status{0}, imu_gyro_cal_status{0};
  uint32_t imu_count{0}, imu_sequence{0}, imu_validity{0}, imu_latched_faults{0};
  uint64_t imu_counter_restarts{0};
  int64_t imu_progress_ns{0};
  bool imu_progress_seen{false};
};

struct HealthFrame
{
  uint64_t response_generation{0}, response_sequence{0};
  uint64_t response_events_dropped{0};
  bool response_evidence_enabled{false}, response_evidence_supported{false},
  response_evidence_current{false};
  std::array<DeviceHealth, kMaxDevices> devices{};
  std::array<char, 160> failure_detail{};
  uint64_t sequence{0};
  uint64_t read_failures{0};
  uint64_t write_failures{0};
  uint64_t valid_group_responses{};
  int64_t last_valid_response_ns{};
  enum class Estimate : uint8_t {Wire, Learned, Configured};
  Estimate transport_source{Estimate::Wire};
  double transport_estimate_us{};
  int64_t last_sent_rdt_us{-1};
  uint64_t read_calls{0};
  uint64_t write_calls{0};
  uint64_t optimized_reads_without_transfer{0};
  uint64_t optimized_writes_without_transfer{0};
  int64_t captured_ns{0};
  int64_t last_read_ns{0};
  BusProtocol bus_protocol{};
  int baud_rate{0};
  Phase phase{Phase::Initializing};
  Stage stage{Stage::Parameters};
  int target_comm_id{-1};
  int target_id{-1};
  int stage_result{0};
  int read_result{0};  // DHI result, not the SDK communication result
  int write_result{0};
  int read_sdk_result{0};
  int write_sdk_result{0};
  int last_read_error{0};
  int last_write_error{0};
  int last_read_error_sdk{0};
  int last_write_error_sdk{0};
  bool read_sdk_valid{false};
  bool write_sdk_valid{false};
  bool last_read_error_sdk_valid{false};
  bool last_write_error_sdk_valid{false};
  bool runtime_failure{false};
  bool read_attempted{false};
  bool write_attempted{false};
  bool recovery_enabled{false};
  bool recovery_rearm_supported{false};
  bool recovery_damping_active{false};
  bool recovery_startup_active{false};
};

// One producer and one consumer exchange slots atomically. Only the latest frame is kept.
template<typename T>
class LatestFrame
{
  static_assert(std::is_trivially_copyable_v<T>);
  static_assert(std::atomic<unsigned>::is_always_lock_free);

public:
  void put(const T & value) noexcept
  {
    slots_[back_] = value;
    back_ = middle_.exchange(back_ | kDirty, std::memory_order_acq_rel) & kIndex;
  }

  bool take(T & value) noexcept
  {
    if (!(middle_.load(std::memory_order_acquire) & kDirty)) {return false;}
    front_ = middle_.exchange(front_, std::memory_order_acq_rel) & kIndex;
    value = slots_[front_];
    return true;
  }

private:
  static constexpr unsigned kDirty = 4;
  static constexpr unsigned kIndex = 3;
  alignas(64) std::array<T, 3> slots_{};
  alignas(64) std::atomic<unsigned> middle_{1};
  alignas(64) unsigned back_{2};
  alignas(64) unsigned front_{0};
};

// Serialize setup and cyclic I/O. Only the producer reads the bound values.
class HealthChannel
{
public:
  explicit HealthChannel(std::size_t count)
  : count_(count)
  {
    if (count > kMaxDevices) {
      throw std::invalid_argument("diagnostics supports at most 32 devices");
    }
    for (auto & version : firmware_versions_) {
      std::atomic_init(&version, uint8_t{0});
    }
  }

  void setFirmwareVersion(std::size_t index, uint8_t version)
  {
    firmware_versions_.at(index).store(version, std::memory_order_relaxed);
  }

  uint8_t firmwareVersion(std::size_t index) const
  {
    return firmware_versions_.at(index).load(std::memory_order_relaxed);
  }

  void bind(
    std::size_t index, const double * error_code, const double * hardware_error,
    bool in_read_group = true, const double * estop_active = nullptr)
  {
    inputs_.at(index) = {error_code, hardware_error, estop_active, in_read_group};
    state_.devices.at(index).fields =
      (error_code ? 1 : 0) | (hardware_error ? 2 : 0) | (estop_active ? 4 : 0);
    state_.devices.at(index).sampled = false;
  }

  struct StageResult
  {
    Stage stage;
    int comm_id;
    int id;
    int result;
  };

  void stage(StageResult update, int64_t now_ns) noexcept
  {
    state_.stage = update.stage;
    state_.target_comm_id = update.comm_id;
    state_.target_id = update.id;
    state_.stage_result = update.result;
    publish(now_ns);
  }

  void bindImu(
    std::size_t index, const double * count, const double * sequence,
    const double * validity, const double * latched,
    const double * orientation, const double * gyro_cal)
  {
    auto & input = inputs_.at(index);
    input.imu_count = count; input.imu_sequence = sequence;
    input.imu_validity = validity; input.imu_latched = latched;
    input.imu_orientation = orientation; input.imu_gyro_cal = gyro_cal;
    input.imu_baseline_valid = false;
    auto & device = state_.devices.at(index);
    device.imu_fields = (count ? 1 : 0) | (sequence ? 2 : 0) | (validity ? 4 : 0) |
      (latched ? 8 : 0) | (orientation ? 16 : 0) | (gyro_cal ? 32 : 0);
    device.imu_progress_seen = false;
  }

  void phase(Phase phase, int64_t now_ns) noexcept
  {
    if (phase == Phase::Failed) {
      state_.runtime_failure = state_.runtime_failure || state_.phase == Phase::Running;
    } else if (  // NOLINT(readability/braces): both branches have braces.
      phase == Phase::Initializing || phase == Phase::Ready || phase == Phase::Activating)
    {
      state_.runtime_failure = false;
    }
    state_.phase = phase;
    publish(now_ns);
  }

  uint64_t validGroupResponses() const noexcept {return state_.valid_group_responses;}

  void receivedGroup(int64_t now) noexcept
  {
    ++state_.valid_group_responses;
    state_.last_valid_response_ns = now;
  }

  void readTiming(int64_t start, int64_t end, int64_t arrival) noexcept
  {
    advanceTiming(start);
    timing_.read_duration.add((end - start) / 1000);
    if (arrival > 0 && arrival <= end) {timing_.arrival_offset.add((arrival - start) / 1000);}
  }

  struct TransportTiming
  {
    uint32_t return_delay_us;
    double estimate_us;
    HealthFrame::Estimate source;
  };

  void sentTiming(int64_t tx, TransportTiming transport, double nominal_us) noexcept
  {
    if (tx <= last_tx_ns_) {return;}
    advanceTiming(tx);
    if (last_tx_ns_) {
      const auto dt = tx - last_tx_ns_;
      timing_.tx_interval.add(dt / 1000);
      timing_.gap_threshold_us = 1.5 * nominal_us;
      if (nominal_us > 0 && static_cast<double>(dt) > timing_.gap_threshold_us * 1000) {
        ++timing_.tx_gaps;
      }
    }
    last_tx_ns_ = tx;
    state_.last_sent_rdt_us = transport.return_delay_us;
    state_.transport_estimate_us = transport.estimate_us;
    state_.transport_source = transport.source;
  }

  void resetTiming() noexcept
  {
    window_start_ns_ = last_tx_ns_ = 0;
    timing_ = {};
    timing_mailbox_.put(timing_);
    state_.last_sent_rdt_us = -1;
  }

  bool takeTiming(TimingWindow & window) noexcept {return timing_mailbox_.take(window);}

  void baudRate(int baud_rate) noexcept {state_.baud_rate = baud_rate;}
  void busProtocol(BusProtocol protocol) noexcept {state_.bus_protocol = protocol;}
  void recoveryEnabled(bool enabled) noexcept {state_.recovery_enabled = enabled;}
  void recoveryState(bool supported, bool active, bool startup_active = false) noexcept
  {
    state_.recovery_rearm_supported = supported;
    state_.recovery_damping_active = active;
    state_.recovery_startup_active = startup_active;
  }

  void failure(const char * detail, int64_t now_ns) noexcept
  {
    state_.runtime_failure = state_.runtime_failure || state_.phase == Phase::Running;
    state_.phase = Phase::Failed;
    state_.failure_detail.fill('\0');
    for (std::size_t i = 0; i + 1 < state_.failure_detail.size() && detail[i]; ++i) {
      state_.failure_detail[i] = detail[i];
    }
    publish(now_ns);
  }

  void read(
    int result, bool received, int64_t now_ns, bool sdk_valid = false,
    int sdk_result = 0) noexcept
  {
    ++state_.read_calls;
    state_.read_sdk_valid = sdk_valid;
    state_.read_sdk_result = sdk_result;
    state_.read_attempted = true;
    state_.last_read_ns = now_ns;
    // Priming can succeed without a new packet. Preserve the last error until a sample arrives.
    if (result != 0 || received) {state_.read_result = result;}
    if (result != 0) {
      ++state_.read_failures;
      state_.last_read_error = result;
      state_.last_read_error_sdk = sdk_result;
      state_.last_read_error_sdk_valid = sdk_valid;
    }
    if (result == 0 && received) {
      state_.response_evidence_current = false;
      response_episode_active_ = false;
      for (std::size_t i = 0; i < count_; ++i) {
        if (!inputs_[i].in_read_group) {continue;}
        auto & device = state_.devices[i];
        const auto old_code = device.error_code;
        const auto old_hw = device.hardware_error;
        const auto old_estop = device.estop_active;
        const auto old_invalid = device.invalid_value;
        const bool old_fault = old_code || old_hw || old_estop || old_invalid;
        device.invalid_value = false;
        device.error_code = byte(inputs_[i].error_code, device.invalid_value);
        device.hardware_error = byte(inputs_[i].hardware_error, device.invalid_value);
        device.estop_active = byte(inputs_[i].estop_active, device.invalid_value);
        device.invalid_value |= device.estop_active > 1;
        if (device.imu_fields) {
          const auto old_count = device.imu_count;
          bool invalid_imu = false;
          device.imu_count = word(inputs_[i].imu_count, invalid_imu);
          device.imu_sequence = word(inputs_[i].imu_sequence, invalid_imu);
          device.imu_validity = word(inputs_[i].imu_validity, invalid_imu);
          device.imu_latched_faults = word(inputs_[i].imu_latched, invalid_imu);
          device.imu_orientation_status = byte(inputs_[i].imu_orientation, invalid_imu);
          device.imu_gyro_cal_status = byte(inputs_[i].imu_gyro_cal, invalid_imu);
          device.invalid_value |= invalid_imu;
          if (inputs_[i].imu_count && !invalid_imu) {
            const uint32_t delta = device.imu_count - old_count;
            if (!inputs_[i].imu_baseline_valid) {
              device.imu_progress_ns = now_ns;
              device.imu_progress_seen = false;
            } else if (delta && delta < UINT32_C(0x80000000)) {
              device.imu_progress_ns = now_ns;
              device.imu_progress_seen = true;
            } else if (delta) {
              // A counter reset starts a new sampling interval.
              ++device.imu_counter_restarts;
              device.imu_progress_ns = now_ns;
              device.imu_progress_seen = false;
            }
            inputs_[i].imu_baseline_valid = true;
          } else {
            inputs_[i].imu_baseline_valid = false;
            device.imu_progress_seen = false;
          }
        }
        device.sampled = true;
        ++device.samples;
        device.sample_ns = now_ns;
        const bool fault = device.error_code || device.hardware_error || device.estop_active ||
          device.invalid_value;
        // The first sample can report a fault. Clearing one requires a previous fault.
        if (fault && (!inputs_[i].fault_baseline_valid || !old_fault)) {
          ++device.fault_occurrences;
          device.last_fault_started_ns = now_ns;
        } else if (!fault && inputs_[i].fault_baseline_valid && old_fault) {
          ++device.fault_clearances;
          device.last_fault_cleared_ns = now_ns;
        }
        inputs_[i].fault_baseline_valid = device.fields != 0;
        if (fault) {
          if (old_code != device.error_code || old_hw != device.hardware_error ||
            old_estop != device.estop_active || old_invalid != device.invalid_value)
          {
            ++device.fault_changes;
          }
          device.last_error_code = device.error_code;
          device.last_hardware_error = device.hardware_error;
          device.last_estop_active = device.estop_active;
          device.last_fault_ns = now_ns;
        }
      }
    }
    publish(now_ns);
  }

  struct WriteResult
  {
    int result;
    bool sdk_valid{false};
    int sdk_result{0};
  };

  void write(WriteResult status, int64_t now_ns) noexcept
  {
    const auto [result, sdk_valid, sdk_result] = status;
    ++state_.write_calls;
    state_.write_sdk_valid = sdk_valid;
    state_.write_sdk_result = sdk_result;
    state_.write_attempted = true;
    state_.write_result = result;
    if (result != 0) {
      ++state_.write_failures;
      state_.last_write_error = result;
      state_.last_write_error_sdk = sdk_result;
      state_.last_write_error_sdk_valid = sdk_valid;
    }
    publish(now_ns);
  }

  void readWithoutTransfer(int64_t now_ns) noexcept
  {
    ++state_.optimized_reads_without_transfer;
    state_.read_sdk_valid = false;
    publish(now_ns);
  }

  void writeWithoutTransfer(int64_t now_ns) noexcept
  {
    ++state_.optimized_writes_without_transfer;
    state_.write_sdk_valid = false;
    publish(now_ns);
  }

  void responseState(
    bool enabled, bool supported, bool current, uint64_t generation,
    uint64_t sequence) noexcept
  {
    const bool same_evidence = generation == state_.response_generation &&
      sequence != 0 && sequence == state_.response_sequence;
    // Keep unresolved RX failures across priming and lifecycle stops.
    state_.response_evidence_current = enabled && supported && sequence != 0 &&
      (current || (same_evidence && state_.response_evidence_current));
    state_.response_evidence_enabled = enabled; state_.response_evidence_supported = supported;
    state_.response_generation = generation;
    state_.response_sequence = sequence;
  }
  void response(const ResponseEvidence & evidence) noexcept
  {
    if (!evidence.sequence) {return;}
    auto copy = evidence;
    copy.incident_start = !response_episode_active_ ||
      evidence.generation != response_episode_generation_;
    if (copy.incident_start) {++response_incident_;}
    response_episode_active_ = true;
    response_episode_generation_ = evidence.generation;
    copy.incident = response_incident_;
    response_mailbox_.put(copy);
    if (!response_events_.push(copy)) {++state_.response_events_dropped;}
  }
  bool takeResponseEvent(ResponseEvidence & evidence) noexcept
  {
    return response_events_.pop(evidence);
  }
  bool takeResponse(ResponseEvidence & evidence) noexcept {return response_mailbox_.take(evidence);}
  bool take(HealthFrame & frame) noexcept {return mailbox_.take(frame);}

  // Producer only. The reporter is the sole mailbox consumer.
  HealthFrame ownerSnapshot() const noexcept {return state_;}

private:
  void advanceTiming(int64_t now) noexcept
  {
    constexpr int64_t second = 1000000000;
    if (!window_start_ns_) {window_start_ns_ = now;}
    if (now - window_start_ns_ >= second) {
      timing_.end_ns = window_start_ns_ + second;
      timing_mailbox_.put(timing_);
      timing_ = {};
      window_start_ns_ += ((now - window_start_ns_) / second) * second;
    }
  }
  LatestFrame<TimingWindow> timing_mailbox_;
  ResponseEventQueue response_events_{};
  LatestFrame<ResponseEvidence> response_mailbox_{};
  LatestFrame<HealthFrame> mailbox_;
  TimingWindow timing_{};
  int64_t window_start_ns_{}, last_tx_ns_{};

  struct Input
  {
    const double * error_code{nullptr};
    const double * hardware_error{nullptr};
    const double * estop_active{nullptr};
    bool in_read_group{false};
    bool fault_baseline_valid{false};
    const double * imu_count{nullptr}, *imu_sequence{nullptr}, *imu_validity{nullptr};
    const double * imu_latched{nullptr}, *imu_orientation{nullptr}, *imu_gyro_cal{nullptr};
    bool imu_baseline_valid{false};
  };
  static uint32_t word(const double * value, bool & invalid) noexcept
  {
    if (!value) {return 0;}
    if (!std::isfinite(*value) || *value < 0 || *value > UINT32_MAX ||
      std::trunc(*value) != *value)
    {
      invalid = true;
      return 0;
    }
    return static_cast<uint32_t>(*value);
  }
  static uint8_t byte(const double * value, bool & invalid) noexcept
  {
    if (!value) {return 0;}
    if (!std::isfinite(*value) || *value < 0 || *value > 255 || std::trunc(*value) != *value) {
      invalid = true;
      return 0;
    }
    return static_cast<uint8_t>(*value);
  }

  void publish(int64_t now_ns) noexcept
  {
    state_.captured_ns = now_ns;
    ++state_.sequence;
    mailbox_.put(state_);
  }

  const std::size_t count_;
  std::array<Input, kMaxDevices> inputs_{};
  HealthFrame state_{};  // Producer-owned.
  uint64_t response_episode_generation_{0}, response_incident_{0};
  bool response_episode_active_{false};
  // Device metadata stays outside HealthFrame, which is copied on each control cycle.
  std::array<std::atomic<uint8_t>, kMaxDevices> firmware_versions_{};
};
}  // namespace dynamixel_hardware_interface::diagnostics
