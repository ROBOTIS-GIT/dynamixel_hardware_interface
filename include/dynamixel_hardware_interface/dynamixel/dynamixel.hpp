// Copyright 2024 ROBOTIS CO., LTD.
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
// Authors: Hye-Jong KIM, Sungho Woo, Woojin Wie

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__DYNAMIXEL_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__DYNAMIXEL_HPP_

#include <array>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "dynamixel_hardware_interface/diagnostics/bus_protocol.hpp"
#include "dynamixel_hardware_interface/diagnostics/response_evidence.hpp"
#include "dynamixel_hardware_interface/dynamixel/dynamixel_info.hpp"
#include "dynamixel_hardware_interface/dynamixel/optimized_port_recovery.hpp"
#include "dynamixel_hardware_interface/dynamixel/register_conversion.hpp"
#include "dynamixel_sdk/dynamixel_sdk.h"
#include "dynamixel_sdk/rx_failure_capture.h"

namespace dynamixel {class PortHandlerDynamixelHubBridge;}

namespace dynamixel_hardware_interface
{

#define DXL_CURRENT_CTRL_MODE   0
#define DXL_POSITION_CTRL_MODE  3
#define DXL_VELOCITY_CTRL_MODE  1

#define TORQUE_ON  1
#define TORQUE_OFF 0

#define SYNC 0
#define BULK 1

#define MAX_COMM_RETRIES 5

enum DxlError
{
  OK = 0,
  CANNOT_FIND_CONTROL_ITEM = -1,
  OPEN_PORT_FAIL = -2,
  INDIRECT_ADDR_FAIL = -3,
  ITEM_WRITE_FAIL = -4,
  ITEM_READ_FAIL = -5,
  SYNC_WRITE_FAIL = -6,
  SYNC_READ_FAIL  = -7,
  SET_SYNC_WRITE_FAIL = -8,
  SET_SYNC_READ_FAIL = -9,
  BULK_WRITE_FAIL = -10,
  BULK_READ_FAIL  = -11,
  SET_BULK_WRITE_FAIL = -12,
  SET_BULK_READ_FAIL = -13,
  SET_READ_ITEM_FAIL = -14,
  SET_WRITE_ITEM_FAIL = -15,
  DXL_HARDWARE_ERROR = -16,
  DXL_REBOOT_FAIL = -17,
  OPTIMIZED_NO_TRANSFER = -18  // No new 0x32 transfer to report.
};

struct HardwareErrorStatusBitInfo
{
  int bit;
  const char * label;
  const char * description;
};

static constexpr HardwareErrorStatusBitInfo HardwareErrorStatusTable[] = {
  {0, "Input Voltage Error", "Detects that input voltage exceeds the configured operating voltage"},
  {1, "Motor Hall Sensor Error", "Detects that Motor hall sensor value exceeds normal range"},
  {2, "Overheating Error",
    "Detects that internal temperature exceeds the configured operating temperature"},
  {3, "Motor Encoder Error", "Detects malfunction of the motor encoder"},
  {4,
    "Electrical Shock Error",
    "Detects electric shock on the circuit or insufficient power to operate the motor"},
  {5, "Overload Error", "Detects that persistent load exceeds maximum output"},
  {6, "Not used", "Always 0"},
  {7, "Not used", "Always 0"}
};

inline const HardwareErrorStatusBitInfo * get_hardware_error_status_bit_info(int bit)
{
  for (const auto & entry : HardwareErrorStatusTable) {
    if (entry.bit == bit) {return &entry;}
  }
  return nullptr;
}

// Error Code (153) definitions
struct ErrorCodeInfo
{
  int value;
  const char * label;
  const char * description;
};

static constexpr ErrorCodeInfo ErrorCodeTable[] = {
  {0x00, "No Error", "No error"},
  {0x01, "Over Voltage Error", "Device supply voltage exceeds the Max Voltage Limit(60)"},
  {0x02, "Low Voltage Error", "Device supply voltage exceeds the Min Voltage Limit(62)"},
  {0x03,
    "Inverter Overheating Error",
    "The inverter temperature has exceeded the Inverter Temperature Limit(56)"},
  {0x04,
    "Motor Overheating Error",
    "The motor temperature has exceeded the Motor Temperature Limit(57)"},
  {0x05, "Overload Error", "Operating current exceeding rated current for an extended duration"},
  {0x07, "Inverter Error", "An issue has occurred with the inverter"},
  {0x09, "Battery Warning", "Low Multi-turn battery voltage. Replacement recommended"},
  {0x0A, "Battery Error", "Multi-turn battery voltage is too low, causing issues"},
  {0x0B, "Magnet Error", "Multi-turn position lost. Multi-turn reset required"},
  {0x0C, "Multi-turn Error", "An issue has occurred with the Multi-turn IC"},
  {0x0D, "Encoder Error", "An issue has occurred with the Encoder IC"},
  {0x0E, "Hall Sensor Error", "An issue has occurred with the Hall Sensor"},
  {0x0F, "Calibration Error", "Cannot find calibration Data"},
  {0x11, "Following Error", "Position control error exceeds the Following Error Threshold(44)"},
  {0x12, "Bus Watchdog Error", "An issue has occurred with the Bus Watchdog"},
  {0x13, "Over Speed Error", "Rotates at a speed of 120% or more than the Velocity Limit(72)"},
  {0x14,
    "Position Limit Reached Error",
    "In position control mode, the current position has moved beyond the Max/Min Position Limit"
    " + Position Limit Threshold(38) range."}
};

inline const ErrorCodeInfo * get_error_code_info(int value)
{
  for (const auto & entry : ErrorCodeTable) {
    if (entry.value == value) {return &entry;}
  }
  return nullptr;
}

typedef struct
{
  uint16_t indirect_data_addr;
  uint16_t cnt;  // Number of control items.
  uint8_t size;  // Total size in bytes.
  std::vector<std::string> item_name;
  std::vector<uint8_t> item_size;  // Bytes per item.
} IndirectInfo;

typedef struct
{
  uint8_t comm_id;
  std::vector<uint8_t> id_arr;
  std::vector<std::string> item_name;
  std::vector<uint8_t> item_size;
  std::vector<uint16_t> item_addr;
  std::vector<std::shared_ptr<double>> item_data_ptr_vec;
  std::vector<detail::RegisterConversion> conversions;  // Bound in control item order.
} RWItemList;

// The SDK result describes the group transaction. Individual devices may still reject it.
struct SdkResult {bool valid{false}; int result{0};};

class Dynamixel
{
private:
  dynamixel::PortHandler * port_handler_ = nullptr;
  dynamixel::PacketHandler * packet_handler_ = nullptr;

  DynamixelInfo dxl_info_;
  struct ByteOutput
  {
    uint8_t id;
    uint16_t address;
    std::shared_ptr<double> command;
    int last_acknowledged = -1;
    std::chrono::steady_clock::time_point retry_after{};
  };
  std::vector<ByteOutput> byte_outputs_;
  size_t next_byte_output_{0};
  DxlError writeChangedByte();

  std::map<std::pair<uint8_t /*comm_id*/, uint8_t /*id*/>, bool> torque_state_;

  bool response_evidence_enabled_{false};
  dynamixel::RxFailureCapture rx_failure_capture_{};
  diagnostics::ResponseEvidence response_evidence_{};
  bool read_type_{SYNC};
  bool read_received_{false};
  diagnostics::BusProtocol bus_protocol_{};
  SdkResult read_sdk_result_{};
  SdkResult write_sdk_result_{};
  std::vector<RWItemList> read_data_list_;

  dynamixel::GroupSyncRead * group_sync_read_ = nullptr;
  dynamixel::GroupBulkRead * group_bulk_read_ = nullptr;
  dynamixel::GroupFastSyncRead * group_fast_sync_read_ = nullptr;
  std::unique_ptr<dynamixel::GroupOptimizedSyncRead> group_optimized_sync_read_;
  dynamixel::GroupFastBulkRead * group_fast_bulk_read_ = nullptr;

  // Keep Fast Read after its first success. Fall back after ten initial failures.
  bool use_fast_read_protocol_ = true;
  bool fast_read_permanent_ = false;
  int fast_read_fail_count_ = 0;

  // Optimized Sync Read pairs each write with the next read.
  bool use_optimized_sync_read_protocol_ = true;
  bool optimized_sync_read_permanent_ = false;
  bool optimized_sync_read_rx_pending_ = false;
  bool optimized_read_only_ = false;
  std::shared_ptr<double> sensor_dummy_byte_;
  OptimizedPortRecovery optimized_port_recovery_;
  int optimized_sync_read_fail_count_ = 0;
  int baudrate_bps_ = 0;
  size_t optimized_sync_read_id_count_ = 1;
  struct OptimizedTiming
  {
    uint32_t return_delay_usec{0};
    int32_t timeout_margin_usec{0};
    uint32_t rx_timeout_usec{500};
    uint32_t transport_usec{0};
  };
  OptimizedTiming optimized_timing_{};
  uint32_t optimized_sync_read_return_delay_usec_ = 0;
  dynamixel::PortHandlerDynamixelHubBridge * timestamp_bridge_ = nullptr;
  bool timing_diagnostics_ = false;
  int64_t request_stamp_steady_ns_ = 0;
  int64_t response_arrival_ns_ = 0;
  int64_t request_realtime_ns_ = 0;
  std::array<double, 32> transport_samples_{};
  size_t transport_count_ = 0;
  double learned_transport_usec_ = 0;
  void ObserveOptimizedTransport();
  uint32_t configured_sync_read_rx_timeout_usec_ = 0;
  double optimized_sync_read_tx_wire_usec_ = 0.0;
  double optimized_sync_read_rx_wire_usec_ = 0.0;
  double optimized_sync_read_rx_timeout_ms_ = 0.0;
  bool optimized_sync_read_rx_attempted_ = false;
  bool optimized_sync_read_rx_received_ = false;
  bool optimized_sync_read_tx_time_valid_ = false;
  bool optimized_sync_read_cycle_reference_valid_ = false;
  double optimized_sync_read_rx_to_rx_usec_ = 0.0;
  uint32_t optimized_sync_read_last_return_delay_usec_ = 0;
  std::chrono::steady_clock::time_point optimized_sync_read_last_rx_start_time_;
  std::chrono::steady_clock::time_point optimized_sync_read_last_tx_time_;

  std::map<uint8_t /*id*/, IndirectInfo> indirect_info_read_;

  bool write_type_{SYNC};
  std::vector<RWItemList> write_data_list_;

  dynamixel::GroupSyncWrite * group_sync_write_ = nullptr;
  std::map<uint8_t /*id*/, IndirectInfo> indirect_info_write_;

  dynamixel::GroupBulkWrite * group_bulk_write_ = nullptr;
  std::map<uint8_t /*id*/, IndirectInfo> direct_info_write_;

public:
  explicit Dynamixel(const char * path);
  explicit Dynamixel(const std::vector<std::string> & model_directories);
  ~Dynamixel();

  DxlError SetupPort(const std::string & port_name, const std::string & baudrate);
  DxlError SetupPort(
    const std::string & port_name, const std::string & baudrate,
    std::optional<uint8_t> dynamixel_hub_service_id);
  static constexpr int kDefaultBusyPollUs = 50;
  DxlError SetupPort(
    const std::string & port_name, const std::string & baudrate,
    std::optional<uint8_t> dynamixel_hub_service_id, int busy_poll_us);
  DxlError InitDxlComm(uint8_t comm_id, uint8_t id);
  // Preserve latched faults during recovery.
  DxlError InitDxlCommForRecovery(uint8_t comm_id, uint8_t id);
  // Capture with torque off during lifecycle transitions only.
  DxlError ReadConfiguredItemsForRecovery();
  DxlError WriteConfiguredItemsForRecovery();
  DxlError Reboot(uint8_t id);
  void RWDataReset();

  DxlError SetDxlReadItems(
    uint8_t comm_id, uint8_t id, std::vector<std::string> item_names,
    std::vector<std::shared_ptr<double>> data_vec_ptr);
  DxlError SetMultiDxlRead();

  DxlError SetDxlWriteItems(
    uint8_t comm_id, uint8_t id, std::vector<std::string> item_names,
    std::vector<std::shared_ptr<double>> data_vec_ptr);
  DxlError SetMultiDxlWrite();

  DxlError ReadMultiDxlData(double period_ms);
  bool DidReadReceive() const {return read_received_;}
  void EnableResponseEvidence(bool enabled) {response_evidence_enabled_ = enabled;}
  bool ResponseEvidenceEnabled() const {return response_evidence_enabled_;}
  bool ResponseEvidenceSupported() const
  {
    return group_optimized_sync_read_ && use_optimized_sync_read_protocol_;
  }
  bool ResponseEvidenceCurrent() const
  {
    return ResponseEvidenceSupported() && rx_failure_capture_.current_failure;
  }
  const diagnostics::ResponseEvidence & LastResponseEvidence() const {return response_evidence_;}
  SdkResult LastReadSdkResult() const {return read_sdk_result_;}
  SdkResult LastWriteSdkResult() const {return write_sdk_result_;}
  // Zero means the firmware version was unavailable during initialization.
  uint8_t GetFirmwareVersion(uint8_t comm_id, uint8_t id) const noexcept;
  diagnostics::BusProtocol GetBusProtocol() const noexcept;
  int GetBaudRate() const noexcept {return baudrate_bps_;}
  DxlError WriteMultiDxlData();

  std::shared_ptr<double> SensorDummyByte() const {return sensor_dummy_byte_;}
  void EnableSensorDummyByte() {sensor_dummy_byte_ = std::make_shared<double>(0.0);}
  void SetOptimizedReadOnly(bool enabled) {optimized_read_only_ = enabled;}
  void ObserveOptimizedHolds(const std::shared_ptr<diagnostics::OptimizedHoldWarnings> & warnings)
  {
    optimized_port_recovery_.observe(warnings);
  }
  void SetOptimizedSyncReadTiming(
    uint32_t return_delay_usec,
    int32_t timeout_margin_usec,
    uint32_t rx_timeout_usec, uint32_t transport_usec = 0);
  void SetSyncReadRxTimeout(uint32_t timeout_usec)
  {configured_sync_read_rx_timeout_usec_ = timeout_usec;}
  void UpdateOptimizedSyncReadCycleTiming(
    double rx_to_rx_usec,
    double rx_to_tx_usec);
  void SetOptimizedSyncReadCycleReference(
    double rx_to_rx_usec,
    std::chrono::steady_clock::time_point last_rx_start_time);
  double GetOptimizedSyncReadRxTimeoutMs() const {return optimized_sync_read_rx_timeout_ms_;}
  bool DidOptimizedSyncReadAttempt() const {return optimized_sync_read_rx_attempted_;}
  void enableTimingDiagnostics() {timing_diagnostics_ = true;}
  int64_t lastResponseArrivalNs() const {return response_arrival_ns_;}
  int64_t pendingTxNs() const
  {
    if (!optimized_sync_read_tx_time_valid_) {return 0;}
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      optimized_sync_read_last_tx_time_.time_since_epoch()).count();
  }
  uint32_t lastSentRdt() const {return optimized_sync_read_last_return_delay_usec_;}
  double transportEstimate() const
  {
    if (optimized_timing_.transport_usec) {return optimized_timing_.transport_usec;}
    if (learned_transport_usec_ > 0) {return learned_transport_usec_;}
    return optimized_sync_read_tx_wire_usec_ + optimized_sync_read_rx_wire_usec_;
  }
  bool transportConfigured() const {return optimized_timing_.transport_usec != 0;}
  bool transportLearned() const {return learned_transport_usec_ > 0;}
  bool DidOptimizedSyncReadReceive() const {return optimized_sync_read_rx_received_;}
  DxlError RequestOptimizedRead();
  bool CanReplayInitialCommand() const;
  bool OptimizedStartupStatusOk() const;
  bool OptimizedWriteHeld() const {return optimized_port_recovery_.waitingToRetry();}
  void ResetOptimizedSyncReadPipeline();
  void ResetCommunicationForRecovery();
  bool OptimizedSyncReadConfigured() const
  {return use_optimized_sync_read_protocol_ && group_optimized_sync_read_;}

  DxlError DynamixelEnable(const std::vector<std::pair<uint8_t, uint8_t>> & comm_id_id_arr);
  DxlError DynamixelEnable(
    const std::vector<std::pair<uint8_t, uint8_t>> & comm_id_id_arr,
    const std::function<bool()> & permit);
  bool DisableTorqueAndVerify(const std::vector<std::pair<uint8_t, uint8_t>> & devices);
  DxlError DynamixelDisable(const std::vector<std::pair<uint8_t, uint8_t>> & comm_id_id_arr);

  DxlError AddByteOutput(uint8_t id, const std::string & name, std::shared_ptr<double> command);
  void ResetByteOutputs();
  DxlError WriteItem(uint8_t comm_id, uint8_t id, std::string item_name, uint32_t data);
  DxlError WriteItem(uint8_t comm_id, uint8_t id, uint16_t addr, uint8_t size, uint32_t data);

  DxlError ReadItem(uint8_t comm_id, uint8_t id, std::string item_name, uint32_t & data);

  DynamixelInfo GetDxlInfo() {return dxl_info_;}
  std::map<std::pair<uint8_t, uint8_t>, bool> GetDxlTorqueState() {return torque_state_;}
  // Hardware thread only.
  bool AllDxlTorqueEnabled() const
  {
    for (const auto & state : torque_state_) {
      if (state.second == TORQUE_OFF) {return false;}
    }
    return true;
  }

  static std::string DxlErrorToString(DxlError error_num);

  DxlError ReadDxlModelFile(uint8_t comm_id, uint8_t id, uint16_t model_num);
  DxlError ReadDxlModelFile(
    uint8_t comm_id, uint8_t id, uint16_t model_num,
    uint8_t firmware_version);
  DxlError ReadFirmwareVersion(uint8_t comm_id, uint8_t id, uint8_t & firmware_version);

  DxlError InitTorqueStates(
    std::vector<std::pair<uint8_t, uint8_t>> comm_id_id_arr,
    bool disable_torque = false);

  void OverrideUnitInfo(
    uint8_t comm_id,
    uint8_t id,
    const std::string & data_name,
    double unit_multiplier,
    bool is_signed,
    double offset_value);

private:
  struct RegisterAddress {uint16_t address; uint8_t size;};
  DxlError writeItemWithRetry(
    DynamixelInfo::DeviceAddress device, RegisterAddress item, uint32_t data,
    const std::function<bool()> & permit);
  DxlError InitDxlCommImpl(uint8_t comm_id, uint8_t id, bool reboot_on_alert);
  bool checkReadType();
  bool checkWriteType();
  void recordReadFallback(diagnostics::GroupRead from, diagnostics::FallbackReason reason) noexcept;

  DxlError SetSyncReadItemAndHandler();
  DxlError SetSyncReadHandler(std::vector<uint8_t> id_arr);
  DxlError GetDxlValueFromSyncRead(double period_ms);
  DxlError SetFastSyncReadHandler(std::vector<uint8_t> id_arr);
  DxlError SetOptimizedSyncReadHandler(std::vector<uint8_t> id_arr);
  DxlError GetDxlValueFromOptimizedSyncRead(double period_ms);
  struct TransferSize
  {
    uint16_t read;
    uint16_t write;
  };
  void UpdateOptimizedSyncReadTiming(size_t id_count, TransferSize bytes_per_id);
  bool CanUseOptimizedSyncRead(const std::vector<uint8_t> & id_arr) const;
  void DisableOptimizedSyncRead(diagnostics::FallbackReason reason);

  DxlError SetBulkReadItemAndHandler();
  DxlError SetBulkReadHandler(std::vector<uint8_t> id_arr);
  DxlError GetDxlValueFromBulkRead(double period_ms);
  DxlError SetFastBulkReadHandler(std::vector<uint8_t> id_arr);

  // DirectRead for BulkRead
  DxlError AddDirectRead(uint8_t id, std::string item_name, uint16_t item_addr, uint8_t item_size);

  DxlError CheckIndirectReadAvailable(uint8_t id);

  void ResetIndirectRead(std::vector<uint8_t> id_arr);
  DxlError AddIndirectRead(
    uint8_t id,
    std::string item_name,
    uint16_t item_addr,
    uint8_t item_size);

  DxlError AppendGroupItems(
    std::vector<RWItemList> & groups, uint8_t comm_id, uint8_t id,
    const std::vector<std::string> & names,
    const std::vector<std::shared_ptr<double>> & values);

  void ProcessReadData(
    const RWItemList & group, std::optional<uint16_t> indirect_addr,
    const std::function<uint32_t(uint8_t, uint16_t, uint8_t)> & get_data);

  DxlError ProcessReadCommunication(
    dynamixel::PortHandler * port_handler,
    double period_ms,
    bool is_sync,
    bool is_fast);

  DxlError SetSyncWriteItemAndHandler();
  DxlError SetSyncWriteHandler(std::vector<uint8_t> id_arr);
  DxlError SetDxlValueToSyncWrite();
  DxlError SetDxlValueToOptimizedSyncReadWrite();

  DxlError SetBulkWriteItemAndHandler();
  DxlError SetBulkWriteHandler(std::vector<uint8_t> id_arr);
  DxlError SetDxlValueToBulkWrite();

  DxlError CheckIndirectWriteAvailable(uint8_t id);

  void ResetIndirectWrite(std::vector<uint8_t> id_arr);
  void ResetDirectWrite(std::vector<uint8_t> id_arr);
  DxlError AddIndirectWrite(
    uint8_t id,
    std::string item_name,
    uint16_t item_addr,
    uint8_t item_size);

  bool PackGroupWrite(
    const RWItemList & group, const IndirectInfo & layout, bool direct, uint8_t * buffer);

  void WriteValueToBuffer(uint8_t * buffer, uint8_t offset, uint32_t value, uint8_t size);
};

}  // namespace dynamixel_hardware_interface

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__DYNAMIXEL_HPP_
