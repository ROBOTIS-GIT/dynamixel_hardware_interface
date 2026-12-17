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

#include "dynamixel_hardware_interface/diagnostics/diagnostic_reporter.hpp"

#include <chrono>
#include <cinttypes>
#include <cctype>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <random>
#include <stdexcept>
#include <utility>

namespace dynamixel_hardware_interface::diagnostics
{
namespace
{
using Status = diagnostic_msgs::msg::DiagnosticStatus;
int64_t staleNanoseconds(double stale_ms)
{
  if (!std::isfinite(stale_ms) || stale_ms < 1 || stale_ms > 60000) {
    throw std::invalid_argument("diagnostics stale timeout must be 1..60000 ms");
  }
  return static_cast<int64_t>(stale_ms * 1000000.0);
}
void value(Status & status, const std::string & key, const std::string & text)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = text;
  status.values.push_back(std::move(item));
}
template<typename T>
void number(Status & status, const std::string & key, T data)
{
  value(status, key, std::to_string(data));
}
const char * readProtocolName(GroupRead protocol)
{
  switch (protocol) {
    case GroupRead::SyncRead: return "SyncRead";
    case GroupRead::BulkRead: return "BulkRead";
    case GroupRead::FastSyncRead: return "FastSyncRead";
    case GroupRead::FastBulkRead: return "FastBulkRead";
    case GroupRead::OptimizedSyncRead: return "OptimizedSyncRead";
    case GroupRead::None: return "none";
  }
  return "unknown";
}
const char * writeProtocolName(GroupWrite protocol)
{
  switch (protocol) {
    case GroupWrite::SyncWrite: return "SyncWrite";
    case GroupWrite::BulkWrite: return "BulkWrite";
    case GroupWrite::ReadAfterWrite: return "ReadAfterWrite";
    case GroupWrite::None: return "none";
  }
  return "unknown";
}
const char * fallbackReasonName(FallbackReason reason)
{
  switch (reason) {
    case FallbackReason::SetupFailed: return "setup_failed";
    case FallbackReason::TxRetryLimit: return "tx_retry_limit";
    case FallbackReason::RxRetryLimit: return "rx_retry_limit";
    case FallbackReason::TxRxRetryLimit: return "tx_rx_retry_limit";
    case FallbackReason::None: return "none";
  }
  return "unknown";
}

const char * phaseName(Phase phase)
{
  switch (phase) {
    case Phase::Initializing: return "INITIALIZING";
    case Phase::Ready: return "READY_NO_RUNTIME_SAMPLE";
    case Phase::Activating: return "ACTIVATING";
    case Phase::Running: return "RUNNING";
    case Phase::Inactive: return "INACTIVE";
    case Phase::Failed: return "FAILED";
  }
  return "UNKNOWN";
}
const char * stageName(Stage stage)
{
  switch (stage) {
    case Stage::Parameters: return "parameters";
    case Stage::Models: return "models";
    case Stage::Port: return "port";
    case Stage::DeviceInit: return "device_init";
    case Stage::TorqueInit: return "torque_init";
    case Stage::InitItems: return "init_items";
    case Stage::ReadSetup: return "read_setup";
    case Stage::WriteSetup: return "write_setup";
    case Stage::Interfaces: return "interfaces";
    case Stage::Activation: return "activation";
  }
  return "unknown";
}

std::string newSession()
{
  std::random_device random;
  return std::to_string(steadyNowNs()) + "-" + std::to_string(random()) + "-" +
         std::to_string(random());
}

void transferValues(Status & status, const HealthFrame & frame)
{
  number(status, "read_calls", frame.read_calls);
  number(status, "write_calls", frame.write_calls);
  number(status, "optimized_reads_without_transfer", frame.optimized_reads_without_transfer);
  number(status, "optimized_writes_without_transfer", frame.optimized_writes_without_transfer);
  number(status, "read_dhi_result", frame.read_result);
  number(status, "write_dhi_result", frame.write_result);
  number(status, "read_failures", frame.read_failures);
  number(status, "write_failures", frame.write_failures);
  value(status, "read_sdk_valid", frame.read_sdk_valid ? "true" : "false");
  value(status, "write_sdk_valid", frame.write_sdk_valid ? "true" : "false");
  value(status, "read_sdk_result", frame.read_sdk_valid ?
    std::to_string(frame.read_sdk_result) : "");
  value(status, "write_sdk_result", frame.write_sdk_valid ?
    std::to_string(frame.write_sdk_result) : "");
  number(status, "last_read_error", frame.last_read_error);
  number(status, "last_write_error", frame.last_write_error);
  value(status, "last_read_error_sdk", frame.last_read_error_sdk_valid ?
    std::to_string(frame.last_read_error_sdk) : "");
  value(status, "last_write_error_sdk", frame.last_write_error_sdk_valid ?
    std::to_string(frame.last_write_error_sdk) : "");
}
std::string rawHex(const ResponseEvidence & evidence)
{
  static constexpr char digits[] = "0123456789abcdef";
  std::string result;
  const auto count = std::min<std::size_t>(evidence.stored_bytes, evidence.bytes.size());
  result.reserve(count * 2);
  for (std::size_t i = 0; i < count; ++i) {
    result += digits[evidence.bytes[i] >> 4]; result += digits[evidence.bytes[i] & 15];
  }
  return result;
}
std::string idList(const std::vector<int> & ids)
{
  std::string text;
  for (auto id : ids) {
    if (!text.empty()) {
      text += ",";
    }
    text += std::to_string(id);
  }
  return text;
}
void captureDetails(
  Status & status, const ResponseEvidence & e, const std::string & prefix,
  int64_t now)
{
  const auto b = decodeResponseEvidence(e);
  number(status, prefix + "incident", e.incident);
  number(status, prefix + "sequence", e.sequence);
  number(status, prefix + "generation", e.generation);
  number(status, prefix + "captured_steady_ns", e.captured_ns);
  number(status, prefix + "sdk_result", e.sdk_result);
  value(status, prefix + "raw_hex", rawHex(e));
  number(status, prefix + "stored_bytes", e.stored_bytes);
  value(status, prefix + "confirmed_ids", idList(b.confirmed));
  number(status, prefix + "integrity_fault_expected_id", b.integrity_fault_expected_id);
  number(status, prefix + "integrity_fault_offset", b.integrity_fault_offset);
  number(status, prefix + "wire_id_untrusted", b.wire_id_untrusted);
  number(status, prefix + "wire_error_untrusted", b.wire_error_untrusted);
  number(status, prefix + "received_crc", b.received_crc);
  number(status, prefix + "computed_crc", b.computed_crc);
  if (prefix == "response_first_") {
    value(status, prefix + "failure_kind", b.kind);
    value(status, prefix + "validation_result", b.validation);
    number(status, prefix + "received_bytes", e.received_bytes);
    number(status, prefix + "expected_group_bytes", 8 + e.id_count * (e.data_length + 4));
    number(status, prefix + "age_ms", now >= e.captured_ns ? (now - e.captured_ns) / 1000000 : -1);
  }
}
}  // namespace

int64_t steadyNowNs() noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

ResponseBoundary decodeResponseEvidence(const ResponseEvidence & e)
{
  ResponseBoundary r;
  if (!e.id_count || e.id_count > e.ids.size() || !e.data_length || !e.sequence) {
    r.validation = "invalid_metadata"; return r;
  }
  std::array<bool, 256> seen{};
  for (unsigned i = 0; i < e.id_count; ++i) {
    if (e.ids[i] > 252 || seen[e.ids[i]]) {r.validation = "invalid_metadata"; return r;}
    seen[e.ids[i]] = true; r.unconfirmed.push_back(e.ids[i]);
  }
  const unsigned step = unsigned(e.data_length) + 4;
  const unsigned expected = 8 + unsigned(e.id_count) * step;
  if (expected > 1024 || !e.skip_stuffing) {r.validation = "unsupported_layout"; return r;}
  if (e.received_bytes > e.bytes.size() || e.stored_bytes != e.received_bytes) {
    r.kind = "truncated_snapshot"; r.validation = "snapshot_truncated"; return r;
  }
  if (!e.received_bytes) {r.kind = "no_response"; r.validation = "empty_timeout"; return r;}
  r.kind = "corrupt_response";
  const auto & b = e.bytes;
  if (e.stored_bytes < 8 || b[0] != 255 || b[1] != 255 || b[2] != 253 || b[3] != 0 ||
    b[4] != 254 || b[7] != 0x55 || unsigned(b[5] | (b[6] << 8)) + 7 != expected ||
    e.received_bytes > expected) {r.validation = "invalid_header"; return r;}
  auto crc = [&b](unsigned n) {
      uint16_t value = 0;
      for (unsigned i = 0; i < n; ++i) {
        value ^= uint16_t(b[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
          value = value & 0x8000 ? (value << 1) ^ 0x8005 : value << 1;
        }
      }
      return value;
    };
  for (unsigned i = 0; i < e.id_count; ++i) {
    const unsigned end = 8 + (i + 1) * step;
    if (end > e.stored_bytes) {break;}
    if (crc(end - 2) != uint16_t(b[end - 2] | (b[end - 1] << 8))) {
      r.integrity_fault_expected_id = e.ids[i];
      r.integrity_fault_offset = static_cast<int>(8 + i * step);
      r.wire_error_untrusted = b[8 + i * step]; r.wire_id_untrusted = b[9 + i * step];
      r.received_crc = uint16_t(b[end - 2] | (b[end - 1] << 8)); r.computed_crc = crc(end - 2);
      r.validation = "prefix_crc_failed"; return r;
    }
    if (b[9 + i * step] != e.ids[i]) {r.validation = "unexpected_id_order"; return r;}
    r.confirmed.push_back(e.ids[i]);
    r.unconfirmed.erase(r.unconfirmed.begin());
  }
  if (r.confirmed.empty()) {r.validation = "no_complete_validated_response"; return r;}
  if (r.confirmed.size() == e.id_count) {r.validation = "complete_packet_not_boundary"; return r;}
  r.kind = "partial_response"; r.validation = "prefix_crc_valid"; r.valid = true;
  r.last_confirmed = r.confirmed.back(); r.first_unconfirmed = e.ids[r.confirmed.size()];
  return r;
}

diagnostic_msgs::msg::DiagnosticArray makeDiagnostics(
  const HealthFrame & frame, const std::string & component, const std::string & port,
  const std::vector<DeviceIdentity> & devices, int64_t now_ns, int64_t stale_ns,
  const ResponseEvidence * evidence, const ResponseEvidence * first)
{
  diagnostic_msgs::msg::DiagnosticArray message;
  Status bus;
  bus.name = component + "/bus";
  bus.hardware_id = port;
  bus.level = Status::STALE;
  bus.message = frame.phase == Phase::Running ?
    "STALE: read loop stopped updating" : phaseName(frame.phase);
  value(bus, "phase", phaseName(frame.phase));
  if (frame.baud_rate > 0) {
    number(bus, "baud_rate", frame.baud_rate);
  }
  value(bus, "read_protocol", readProtocolName(frame.bus_protocol.read));
  value(bus, "write_protocol", writeProtocolName(frame.bus_protocol.write));
  value(bus, "read_verified", frame.bus_protocol.read_verified ? "true" : "false");
  if (frame.bus_protocol.fallback_reason != FallbackReason::None) {
    value(bus, "read_fallback_from", readProtocolName(frame.bus_protocol.fallback_from));
    value(bus, "read_fallback_reason", fallbackReasonName(frame.bus_protocol.fallback_reason));
  }
  value(bus, "failure_origin", frame.runtime_failure ? "runtime" :
    (frame.phase == Phase::Failed ? "startup" : ""));
  value(bus, "response_evidence_enabled", frame.response_evidence_enabled ? "true" : "false");
  value(bus, "response_evidence_supported", frame.response_evidence_supported ? "true" : "false");
  // Match the frame and packet by generation and sequence.
  const bool current_evidence = evidence && frame.response_evidence_enabled &&
    frame.response_evidence_supported && frame.response_evidence_current &&
    evidence->sequence && evidence->sequence == frame.response_sequence &&
    evidence->generation == frame.response_generation;
  value(bus, "response_evidence_current", current_evidence ? "true" : "false");
  if (current_evidence) {
    captureDetails(bus, *evidence, "response_", now_ns);
    const auto boundary = decodeResponseEvidence(*evidence);
    value(bus, "response_boundary_valid", boundary.valid ? "true" : "false");
    value(bus, "response_failure_kind", boundary.kind);
    value(bus, "response_validation_result", boundary.validation);
    number(bus, "last_confirmed_response_id", boundary.last_confirmed);
    number(bus, "first_unconfirmed_response_id", boundary.first_unconfirmed);
    auto ids = [](const std::vector<int> & list) {
        std::string text; for (auto id : list) {
          if (!text.empty()) {
            text += ",";
          }
          text += std::to_string(id);
        }
        return text;
      };
    value(bus, "confirmed_response_ids", ids(boundary.confirmed));
    value(bus, "unconfirmed_response_ids", ids(boundary.unconfirmed));
    number(bus, "response_received_bytes", evidence->received_bytes);
    number(bus, "response_expected_group_bytes",
        8 + evidence->id_count * (evidence->data_length + 4));
    number(bus, "response_parser_wait_target", evidence->parser_wait_target);
    number(bus, "response_evidence_sequence", evidence->sequence);
    number(bus, "response_evidence_generation", evidence->generation);
    number(bus, "response_evidence_age_ms",
        now_ns >= evidence->captured_ns ? (now_ns - evidence->captured_ns) / 1000000 : -1);
  }
  const bool retained_first = first && first->sequence && first->incident_start && evidence &&
    first->incident == evidence->incident && first->generation == frame.response_generation;
  value(bus, "response_first_retained", retained_first ? "true" : "false");
  if (retained_first) {captureDetails(bus, *first, "response_first_", now_ns);}
  number(bus, "response_events_dropped", frame.response_events_dropped);
  value(bus, "response_capture_scope",
      "first and changed failure shapes; bounded queue; raw ID/error untrusted after CRC failure");
  value(bus, "recovery_prepare_supported", frame.recovery_enabled ? "true" : "false");
  value(bus, "recovery_rearm_supported", frame.recovery_rearm_supported ? "true" : "false");
  value(bus, "recovery_damping_active", frame.recovery_damping_active ? "true" : "false");
  value(bus, "recovery_startup_active", frame.recovery_startup_active ? "true" : "false");
  value(bus, "stage", stageName(frame.stage));
  value(bus, "failure_detail", frame.failure_detail.data());
  number(bus, "target_comm_id", frame.target_comm_id);
  number(bus, "target_id", frame.target_id);
  number(bus, "stage_result", frame.stage_result);
  number(bus, "valid_group_responses", frame.valid_group_responses);
  number(bus, "last_valid_response_age_ms", frame.last_valid_response_ns ?
    (now_ns - frame.last_valid_response_ns) / 1000000 : -1);
  if (frame.last_sent_rdt_us >= 0 && frame.bus_protocol.write == GroupWrite::ReadAfterWrite) {
    number(bus, "last_sent_rdt_us", frame.last_sent_rdt_us);
    number(bus, "transport_estimate_us", frame.transport_estimate_us);
    value(bus, "transport_estimate_source", frame.transport_source == HealthFrame::Estimate::Wire ?
      "wire" : frame.transport_source == HealthFrame::Estimate::Learned ? "learned" : "configured");
  }
  transferValues(bus, frame);
  number(bus, "sequence", frame.sequence);
  value(bus, "fault_scope", "group; runtime communication failure does not isolate an ID");
  const bool read_loop_active = frame.phase == Phase::Running && frame.read_attempted &&
    now_ns - frame.last_read_ns <= stale_ns;
  if (frame.phase == Phase::Failed) {
    bus.level = Status::ERROR;
    bus.message = frame.runtime_failure ?
      "Runtime hardware failure; see communication evidence" :
      std::string("Hardware setup/activation failed at ") + stageName(frame.stage);
  } else if (frame.read_result != 0 || frame.write_result != 0) {
    bus.level = Status::ERROR;
    bus.message = "Group communication failed; failing ID is unknown";
  } else if (frame.phase == Phase::Initializing && frame.stage_result != 0) {
    bus.level = Status::WARN;
    bus.message = "Device initialization attempt failed; retry may still be in progress";
  } else if (read_loop_active) {
    bus.level = Status::OK;
    bus.message = "Read loop is active; see per-device sample validity";
  }
  message.status.push_back(std::move(bus));

  for (std::size_t i = 0; i < devices.size(); ++i) {
    const auto & identity = devices[i];
    const auto & device = frame.devices.at(i);
    Status status;
    status.name = component + "/dxl/" + std::to_string(identity.comm_id) + "/" +
      std::to_string(identity.id);
    status.hardware_id = port + ":" + std::to_string(identity.comm_id) + ":" +
      std::to_string(identity.id);
    number(status, "id", identity.id);
    number(status, "comm_id", identity.comm_id);
    value(status, "device_name", identity.name);
    value(status, "joint", identity.joint);
    value(status, "component_type", identity.type);
    if (identity.firmware_version != 0) {
      number(status, "firmware_version", identity.firmware_version);
    }
    value(status, "component", component);
    value(status, "bus", port);
    value(status, "phase", phaseName(frame.phase));
    value(status, "observation_scope", "group_transaction");
    value(status, "command_applied", "unknown");
    transferValues(status, frame);
    number(status, "sample_count", device.samples);
    number(status, "stale_after_ms", stale_ns / 1000000);
    const bool fresh = device.sampled && frame.read_result == 0 &&
      now_ns - device.sample_ns <= stale_ns && frame.phase != Phase::Inactive &&
      frame.phase != Phase::Failed;
    value(status, "sample_received", device.sampled ? "true" : "false");
    value(status, "sample_fresh", fresh ? "true" : "false");
    const bool source_available = (device.imu_fields & 1) != 0;
    const bool source_fresh = fresh && device.imu_progress_seen &&
      now_ns - device.imu_progress_ns <= stale_ns && !device.invalid_value;
    value(status, "source_freshness", !source_available ? "unknown" :
      (source_fresh ? "fresh" : "not_fresh"));
    value(status, "imu_sample_count_available", source_available ? "true" : "false");
    value(status, "imu_validity_available", (device.imu_fields & 4) ? "true" : "false");
    value(status, "imu_latched_faults_available", (device.imu_fields & 8) ? "true" : "false");
    if (device.imu_fields) {
      number(status, "imu_sample_count", device.imu_count);
      number(status, "imu_sequence", device.imu_sequence);
      number(status, "imu_validity_flags", device.imu_validity);
      number(status, "imu_latched_fault_flags", device.imu_latched_faults);
      number(status, "imu_counter_restarts", device.imu_counter_restarts);
      number(status, "imu_progress_age_ms", device.sampled && source_available ?
        (now_ns - device.imu_progress_ns) / 1000000 : -1);
      number(status, "imu_orientation_status", device.imu_orientation_status);
      number(status, "imu_gyro_cal_status", device.imu_gyro_cal_status);
      value(status, "hardware_error_semantics", "IMU-specific, not motor error bits");
    }
    number(status, "sample_age_ms", device.sampled ? (now_ns - device.sample_ns) / 1000000 : -1);
    value(status, "error_code_available", (device.fields & 1) ? "true" : "false");
    value(status, "hardware_error_available", (device.fields & 2) ? "true" : "false");
    value(status, "estop_available", (device.fields & 4) ? "true" : "false");
    value(status, "invalid_value", device.invalid_value ? "true" : "false");
    number(status, "error_code", device.error_code);
    number(status, "hardware_error_status", device.hardware_error);
    number(status, "estop_active", device.estop_active);
    number(status, "fault_changes", device.fault_changes);
    number(status, "fault_occurrences", device.fault_occurrences);
    number(status, "fault_clearances", device.fault_clearances);
    number(status, "last_fault_started_age_ms", device.fault_occurrences ?
      (now_ns - device.last_fault_started_ns) / 1000000 : -1);
    number(status, "last_fault_cleared_age_ms", device.fault_clearances ?
      (now_ns - device.last_fault_cleared_ns) / 1000000 : -1);
    number(status, "last_error_code", device.last_error_code);
    number(status, "last_hardware_error_status", device.last_hardware_error);
    number(status, "last_estop_active", device.last_estop_active);
    number(status, "last_fault_age_ms", device.fault_changes ?
      (now_ns - device.last_fault_ns) / 1000000 : -1);
    status.level = Status::STALE;
    if (frame.phase == Phase::Failed && frame.target_comm_id == identity.comm_id &&
      frame.target_id == identity.id)
    {
      status.level = Status::ERROR;
      status.message = std::string("Device setup failed at ") + stageName(frame.stage);
    } else if (!device.sampled) {
      status.message = "NOT_CHECKED: no confirmed runtime sample";
    } else if (frame.read_result != 0) {
      status.message = "Group read failed; this ID's current state is unknown";
    } else if (!fresh) {
      status.message = "STALE: last known values only";
    } else if (device.invalid_value) {
      status.level = Status::ERROR;
      status.message = "Invalid diagnostic register value";
    } else if (device.error_code || device.hardware_error) {
      status.level = Status::ERROR;
      status.message = "Device fault: Error Code=" + std::to_string(device.error_code) +
        ", Hardware Error Status=" + std::to_string(device.hardware_error);
    } else if (device.estop_active) {
      status.level = Status::ERROR;
      status.message = "E-stop Active reported by device; recovery is not authorized";
    } else if (!(device.fields & 3)) {
      status.level = Status::WARN;
      status.message = "Data received, but no error register configured";
    } else if (source_available && !source_fresh) {
      status.level = device.imu_progress_seen ||
        now_ns - device.imu_progress_ns > stale_ns ? Status::ERROR : Status::WARN;
      status.message = status.level == Status::ERROR ?
        "IMU sample counter stopped despite successful transport reads" :
        "Waiting for IMU sample counter progress";
    } else if ((device.imu_fields & 32) && (device.imu_gyro_cal_status & 2)) {
      status.level = Status::WARN;
      status.message = "IMU gyro calibration in progress";
    } else if ((device.imu_fields & 16) && (device.imu_orientation_status & 32)) {
      status.level = Status::WARN;
      status.message = "IMU initializing or reacquiring attitude";
    } else if ((device.imu_fields & 4) && (device.imu_validity & 9) != 9) {
      status.level = Status::WARN;
      status.message = "IMU raw/attitude output not valid; initializing or recovering";
    } else {
      status.level = Status::OK;
      status.message = "No fault reported in configured error registers";
    }
    if (status.level == Status::ERROR ||
      (message.status[0].level == Status::OK && status.level != Status::OK))
    {
      message.status[0].level = status.level == Status::ERROR ? Status::ERROR : Status::WARN;
      message.status[0].message = "Device health needs attention; see per-device status";
    }
    message.status.push_back(std::move(status));
  }
  return message;
}

HoldSnapshot OptimizedHoldWarnings::report(
  const rclcpp::Logger & logger, const std::string & component, const std::string & port,
  bool final)
{
  mailbox_.take(consumer_);
  if (consumer_.starts == reported_) {return consumer_;}
  const auto now = steadyNowNs();
  if (!final && now < next_warn_ns_) {return consumer_;}
  const auto coalesced = consumer_.starts - reported_ - 1;
  RCLCPP_WARN(logger,
    "[%s] Optimized 0x32 recovery hold: port=%s cause=%s sdk=%d skip_writes=%u "
    "hold_starts=%" PRIu64 " coalesced=%" PRIu64,
    component.c_str(), port.c_str(), consumer_.cause == HoldCause::Rx ? "RX" : "TX",
    consumer_.sdk_result, kOptimizedHoldWrites, consumer_.starts,
    coalesced);
  reported_ = consumer_.starts;
  next_warn_ns_ = now + 1000000000LL;
  return consumer_;
}

DiagnosticReporter::DiagnosticReporter(
  rclcpp::Node::SharedPtr node, HealthChannel & channel, std::string component,
  std::string port, std::vector<DeviceIdentity> devices, double rate_hz, double stale_ms,
  std::shared_ptr<OptimizedHoldWarnings> holds)
: node_(std::move(node)), channel_(channel), component_(std::move(component)),
  port_(std::move(port)), devices_(std::move(devices)),
  stale_ns_(staleNanoseconds(stale_ms)), session_(newSession()), holds_(std::move(holds))
{
  if (!node_ || !std::isfinite(rate_hz) || rate_hz < 1 || rate_hz > 100 ||
    !std::isfinite(stale_ms) || stale_ms < 1 || stale_ms > 60000 ||
    devices_.size() > kMaxDevices)
  {
    throw std::invalid_argument("invalid diagnostics node/rate (1..100 Hz)/stale (1..60000 ms)");
  }
  publisher_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(1).reliable().transient_local());
  if (const auto directory = std::getenv("DHI_DIAGNOSTICS_RESPONSE_DIRECTORY")) {
    try {
      response_directory_ = directory;
      if (!response_directory_.is_absolute()) {
        throw std::invalid_argument("response directory must be absolute");
      }
      std::filesystem::create_directories(response_directory_);
    } catch (const std::exception &) {
      response_directory_.clear(); ++response_journal_errors_;
    }
  }
  const auto period = std::chrono::duration<double>(1.0 / rate_hz);
  worker_ = std::thread([this, period]() {
        std::unique_lock<std::mutex> lock(mutex_);
        while (!stop_) {
          lock.unlock();
          publish();
          lock.lock();
          wake_.wait_for(lock, period, [this]() {return stop_;});
        }
    });
}

DiagnosticReporter::~DiagnosticReporter()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_one();
  if (worker_.joinable()) {worker_.join();}
  // Only drain pending frames after the consumer thread has stopped.
  publish(true);
}

// Buffered writes can be lost on power failure.
void DiagnosticReporter::saveResponseEvent(const ResponseEvidence & e)
{
  if (response_directory_.empty()) {return;}
  try {
    std::string name;
    for (unsigned char c : component_) {
      name += std::isalnum(c) || c == '_' || c == '-' ? static_cast<char>(c) : '_';
    }
    const auto path = response_directory_ / (name + ".jsonl");
    if (std::filesystem::is_symlink(path)) {
      throw std::runtime_error("journal cannot be a symlink");
    }
    if (std::filesystem::exists(path)) {
      if (!std::filesystem::is_regular_file(path)) {
        throw std::runtime_error("journal must be a regular file");
      }
      const auto size = std::filesystem::file_size(path);
      if (size) {
        // Discard a partial final record before appending.
        const auto count = std::min<std::uintmax_t>(size, 4096);
        std::string tail(count, '\0');
        std::ifstream input(path, std::ios::binary);
        input.seekg(static_cast<std::streamoff>(size - count));
        input.read(tail.data(), static_cast<std::streamsize>(count));
        if (!input) {throw std::runtime_error("journal tail read failed");}
        if (tail.back() != '\n') {
          const auto last = tail.find_last_of('\n');
          std::filesystem::resize_file(path,
              last == std::string::npos ? 0 : size - count + last + 1);
          ++response_journal_errors_;
        }
      }
    }
    if (std::filesystem::exists(path) && std::filesystem::file_size(path) >= 4ULL * 1024 * 1024) {
      std::filesystem::remove(path.string() + ".3");
      for (int i = 2; i >= 0; --i) {
        const auto from = i ? path.string() + "." + std::to_string(i) : path.string();
        if (std::filesystem::exists(from)) {
          std::filesystem::rename(from, path.string() + "." + std::to_string(i + 1));
        }
      }
    }
    const auto b = decodeResponseEvidence(e);
    const auto before = std::filesystem::exists(path) ? std::filesystem::file_size(path) : 0;
    std::ofstream stream(path, std::ios::app);
    stream << "{\"session\":\"" << session_ << "\",\"incident\":" << e.incident
           << ",\"incident_start\":" << (e.incident_start ? "true" : "false")
           << ",\"generation\":" << e.generation << ",\"sequence\":" << e.sequence
           << ",\"captured_steady_ns\":" << e.captured_ns
           << ",\"recorded_unix_ns\":" << std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count()
           << ",\"sdk_result\":" << e.sdk_result << ",\"received_bytes\":" << e.received_bytes
           << ",\"stored_bytes\":" << e.stored_bytes << ",\"data_length\":" << e.data_length
           << ",\"skip_stuffing\":" << (e.skip_stuffing ? "true" : "false") <<
      ",\"expected_ids\":[";
    for (unsigned i = 0; i < std::min<std::size_t>(e.id_count, e.ids.size()); ++i) {
      if (i) {stream << ',';} stream << unsigned(e.ids[i]);
    }
    stream << "],\"raw_hex\":\"" << rawHex(e) << "\",\"validation\":\"" << b.validation
           << "\",\"integrity_fault_expected_id\":" << b.integrity_fault_expected_id
           << ",\"integrity_fault_offset\":" << b.integrity_fault_offset
           << ",\"received_crc\":" << b.received_crc << ",\"computed_crc\":" << b.computed_crc <<
      "}\n";
    stream.flush();
    stream.close();
    if (!stream) {
      ++response_journal_errors_;
      std::filesystem::resize_file(path, before);
    }
  } catch (const std::exception &) {
    ++response_journal_errors_;
  }
}

void DiagnosticReporter::publish(bool final)
{
  try {
    channel_.take(latest_);
    channel_.takeResponse(latest_response_);
    ResponseEvidence event;
    for (unsigned i = 0; i < ResponseEventQueue::capacity && channel_.takeResponseEvent(event);
      ++i)
    {
      if (event.incident_start) {first_response_ = event;}
      saveResponseEvent(event);
    }
    if (!rclcpp::ok(node_->get_node_base_interface()->get_context())) {return;}
    for (std::size_t i = 0; i < devices_.size(); ++i) {
      devices_[i].firmware_version = channel_.firmwareVersion(i);
    }
    auto message = makeDiagnostics(
      latest_, component_, port_, devices_, steadyNowNs(), stale_ns_, &latest_response_,
        &first_response_);
    channel_.takeTiming(latest_timing_);
    const auto & w = latest_timing_;
    if (w.end_ns) {
      auto & bus = message.status.front();
      number(bus, "timing_window_end_steady_ns", w.end_ns);
      number(bus, "read_duration_samples", w.read_duration.count);
      number(bus, "arrival_offset_samples", w.arrival_offset.count);
      number(bus, "tx_interval_samples", w.tx_interval.count);
      if (w.read_duration.count) {
        number(bus, "read_duration_p99_us", w.read_duration.percentile(99));
      }
      if (w.arrival_offset.count) {
        const auto p99 = w.arrival_offset.percentile(99);
        number(bus, "response_ready_offset_p50_us", w.arrival_offset.percentile(50));
        number(bus, "response_ready_offset_p99_us", p99);
        number(bus, "read_wait_p99_us", std::max<int64_t>(0, p99));
      }
      if (w.tx_interval.count) {
        number(bus, "tx_interval_p99_us", w.tx_interval.percentile(99));
        number(bus, "tx_interval_max_us", w.tx_interval.maximum);
        number(bus, "tx_gap_count", w.tx_gaps);
        number(bus, "tx_gap_threshold_us", w.gap_threshold_us);
      }
    }
    number(message.status[0], "response_journal_errors", response_journal_errors_);
    value(message.status[0], "response_journal_enabled",
        response_directory_.empty() ? "false" : "true");
    if (holds_) {
      const auto hold = holds_->report(node_->get_logger(), component_, port_, final);
      number(message.status.front(), "optimized_hold_starts", hold.starts);
      number(message.status.front(), "optimized_hold_rearms", hold.rearms);
    }
    ++publication_sequence_;
    for (auto & status : message.status) {
      value(status, "diagnostics_schema", "2");
      value(status, "producer_session", session_);
      number(status, "publication_sequence", publication_sequence_);
    }
    message.header.stamp = node_->now();
    publisher_->publish(message);
  } catch (const std::exception & error) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000, "Diagnostics publish failed: %s",
        error.what());
  }
}
}  // namespace dynamixel_hardware_interface::diagnostics
