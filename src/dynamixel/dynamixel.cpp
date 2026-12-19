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

#include "dynamixel_hardware_interface/dynamixel/dynamixel.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <limits>
#include <iterator>

#include <vector>
#include <string>
#include <memory>
#include <functional>
#include <thread>
#include <chrono>
#include <algorithm>

#include "dynamixel_sdk/port_handler_dynamixel_hub.h"

namespace dynamixel_hardware_interface
{

Dynamixel::Dynamixel(const char * path)
: Dynamixel(std::vector<std::string>{path})
{
}

Dynamixel::Dynamixel(const std::vector<std::string> & model_directories)
: port_handler_(nullptr),
  packet_handler_(nullptr),
  group_sync_read_(nullptr),
  group_bulk_read_(nullptr),
  group_fast_sync_read_(nullptr),
  group_fast_bulk_read_(nullptr),
  group_sync_write_(nullptr),
  group_bulk_write_(nullptr)
{
  for (const auto & directory : model_directories) {
    dxl_info_.AddDxlModelFolderPath(directory);
  }
  dxl_info_.InitDxlModelInfo();
}

Dynamixel::~Dynamixel()
{
  if (timestamp_bridge_ && learned_transport_usec_ > 0) {
    fprintf(stderr, "[%s] Learned optimized transport %.1f us\n",
      port_handler_->getPortName(), learned_transport_usec_);
  }
  fprintf(stderr, "Dynamixel destructor start\n");
  if (group_sync_read_) {
    delete group_sync_read_;
    group_sync_read_ = nullptr;
  }
  if (group_fast_sync_read_) {
    delete group_fast_sync_read_;
    group_fast_sync_read_ = nullptr;
  }
  group_optimized_sync_read_.reset();
  if (group_bulk_read_) {
    delete group_bulk_read_;
    group_bulk_read_ = nullptr;
  }
  if (group_fast_bulk_read_) {
    delete group_fast_bulk_read_;
    group_fast_bulk_read_ = nullptr;
  }
  if (group_sync_write_) {
    delete group_sync_write_;
    group_sync_write_ = nullptr;
  }
  if (group_bulk_write_) {
    delete group_bulk_write_;
    group_bulk_write_ = nullptr;
  }
  if (port_handler_) {
    port_handler_->closePort();
    delete port_handler_;
    port_handler_ = nullptr;
  }
  packet_handler_ = nullptr;
  fprintf(stderr, "Dynamixel destructor end\n");
}

DxlError Dynamixel::ReadDxlModelFile(uint8_t comm_id, uint8_t id, uint16_t model_num)
{
  try {
    dxl_info_.ReadDxlModelFile(comm_id, id, model_num);
    return DxlError::OK;
  } catch (const std::exception & e) {
    fprintf(
      stderr, "[ReadDxlModelFile][comm_id:%03d][ID:%03d] Error reading model file: %s\n",
      comm_id, id, e.what());
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }
}

DxlError Dynamixel::ReadDxlModelFile(
  uint8_t comm_id, uint8_t id, uint16_t model_num,
  uint8_t firmware_version)
{
  try {
    dxl_info_.ReadDxlModelFile(comm_id, id, model_num, firmware_version);
    return DxlError::OK;
  } catch (const std::exception & e) {
    fprintf(
      stderr, "[ReadDxlModelFile][comm_id:%03d][ID:%03d] Error reading model file: %s\n",
      comm_id, id, e.what());
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }
}

DxlError Dynamixel::ReadFirmwareVersion(uint8_t comm_id, uint8_t id, uint8_t & firmware_version)
{
  uint32_t fw_version_data;
  DxlError result = ReadItem(comm_id, id, "Firmware Version", fw_version_data);
  if (result == DxlError::OK) {
    firmware_version = static_cast<uint8_t>(fw_version_data);
  } else {
    fprintf(
      stderr,
      "[ReadFirmwareVersion][comm_id:%03d][ID:%03d] Failed to read firmware version\n", comm_id,
      id);
  }
  return result;
}

DxlError Dynamixel::InitTorqueStates(
  std::vector<std::pair<uint8_t, uint8_t>> comm_id_id_arr,
  bool disable_torque)
{
  for (auto it_pair : comm_id_id_arr) {
    uint8_t it_comm = it_pair.first;
    uint8_t it_id = it_pair.second;
    try {
      if (dxl_info_.CheckDxlControlItem(it_comm, it_id, "Torque Enable")) {
        uint32_t torque_state = 0;
        DxlError result = ReadItem(it_comm, it_id, "Torque Enable", torque_state);
        if (result != DxlError::OK) {
          fprintf(
            stderr, "[InitTorqueStates][comm_id:%03d][ID:%03d] Error reading torque state\n",
            it_comm, it_id);
          return result;
        }

        torque_state_[{it_comm, it_id}] = torque_state;

        if (torque_state_[{it_comm, it_id}] == TORQUE_ON) {
          if (disable_torque) {
            fprintf(
              stderr,
              "[InitTorqueStates][comm_id:%03d][ID:%03d] Torque is enabled, disabling torque\n",
              it_comm, it_id);
            result = WriteItem(it_comm, it_id, "Torque Enable", TORQUE_OFF);
            if (result != DxlError::OK) {
              fprintf(
                stderr, "[InitTorqueStates][comm_id:%03d][ID:%03d] Error disabling torque\n",
                it_comm, it_id);
              return result;
            }
            torque_state_[{it_comm, it_id}] = TORQUE_OFF;
          } else {
            torque_state_[{it_comm, it_id}] = TORQUE_OFF;
            fprintf(
              stderr,
              "[InitTorqueStates][comm_id:%03d][ID:%03d] Torque is enabled, cannot proceed. Set "
              "'disable_torque_at_init' parameter to 'true' to disable torque at initialization "
              "or disable torque manually.\n",
              it_comm, it_id);
            return DxlError::DXL_HARDWARE_ERROR;
          }
        }

        fprintf(
          stderr, "[InitTorqueStates][comm_id:%03d][ID:%03d] Current torque state: %s\n", it_comm,
          it_id,
          torque_state_[{it_comm, it_id}] ? "ON" : "OFF");
      }
    } catch (const std::exception & e) {
      fprintf(
        stderr, "[InitTorqueStates][comm_id:%03d][ID:%03d] Error checking control item: %s\n",
        it_comm, it_id,
        e.what());
      return DxlError::CANNOT_FIND_CONTROL_ITEM;
    }
  }
  return DxlError::OK;
}

void Dynamixel::OverrideUnitInfo(
  uint8_t comm_id,
  uint8_t id,
  const std::string & data_name,
  double unit_multiplier,
  bool is_signed,
  double offset_value)
{
  auto & model = dxl_info_.dxl_info_by_comm_[comm_id][id];
  model.unit_map[data_name] = unit_multiplier;
  model.sign_type_map[data_name] = is_signed;
  model.offset_map[data_name] = offset_value;

  // An override can arrive after binding. Update the cached unit before the next write.
  for (auto * groups : {&read_data_list_, &write_data_list_}) {
    for (auto & group : *groups) {
      if (group.comm_id != comm_id) {continue;}
      for (size_t i = 0; i < group.item_name.size(); ++i) {
        if (group.id_arr[i] == id && group.item_name[i] == data_name) {
          group.conversions[i] = detail::RegisterConversion::resolve(
            dxl_info_, comm_id, id, data_name);
        }
      }
    }
  }
}

DxlError Dynamixel::SetupPort(const std::string & port_name, const std::string & baudrate)
{
  return SetupPort(port_name, baudrate, std::nullopt);
}

DxlError Dynamixel::SetupPort(
  const std::string & port_name, const std::string & baudrate,
  std::optional<uint8_t> dynamixel_hub_service_id)
{
  return SetupPort(port_name, baudrate, dynamixel_hub_service_id, kDefaultBusyPollUs);
}

DxlError Dynamixel::SetupPort(
  const std::string & port_name, const std::string & baudrate,
  std::optional<uint8_t> dynamixel_hub_service_id, int busy_poll_us)
{
  port_handler_ = dynamixel::PortHandler::getPortHandler(port_name.c_str());
  packet_handler_ = dynamixel::PacketHandler::getPacketHandler();

  bool port_opened = false;
  for (int attempt = 0; attempt < MAX_COMM_RETRIES; ++attempt) {
    if (port_handler_->openPort()) {
      fprintf(
        stderr,
        "Succeeded to open the port [%s]! (attempt %d/%d)\n",
        port_name.c_str(),
        attempt + 1,
        MAX_COMM_RETRIES);
      port_opened = true;
      break;
    }

    fprintf(
      stderr,
      "Failed to open the port [%s]! (attempt %d/%d)\n",
      port_name.c_str(),
      attempt + 1,
      MAX_COMM_RETRIES);

    if (attempt + 1 == MAX_COMM_RETRIES) {
      return DxlError::OPEN_PORT_FAIL;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
  }

  if (!port_opened) {
    return DxlError::OPEN_PORT_FAIL;
  }

  auto * bridge = dynamic_cast<dynamixel::PortHandlerDynamixelHubBridge *>(port_handler_);
  if (bridge && port_name.rfind(dynamixel::dynamixel_hub::kUdpPrefix, 0) == 0) {
    if (bridge->setBusyPollUsec(busy_poll_us)) {
      fprintf(stderr, "[%s] SO_BUSY_POLL set to %d us\n", port_name.c_str(), busy_poll_us);
    } else {
      const int error = errno;
      fprintf(stderr, "[%s] Could not set SO_BUSY_POLL to %d us: %s; using socket default\n",
        port_name.c_str(), busy_poll_us, std::strerror(error));
    }
  }

  baudrate_bps_ = stoi(baudrate);
  if (dynamixel_hub_service_id) {
    if (!bridge || !bridge->setVerifiedBaudRate(*dynamixel_hub_service_id, baudrate_bps_)) {
      fprintf(stderr, "Cannot verify %s at %d bps via DYNAMIXEL HUB service ID %u\n",
        port_name.c_str(), baudrate_bps_, static_cast<unsigned>(*dynamixel_hub_service_id));
      return DxlError::OPEN_PORT_FAIL;
    }
    fprintf(stderr, "Verified %s at %d bps via DYNAMIXEL HUB service ID %u\n",
      port_name.c_str(), baudrate_bps_, static_cast<unsigned>(*dynamixel_hub_service_id));
  } else if (port_handler_->setBaudRate(baudrate_bps_)) {
    fprintf(stderr, "Configured local port timing at %d bps\n", baudrate_bps_);
  } else {
    fprintf(stderr, "Failed to change the baudrate [%s]!\n", baudrate.c_str());
    return DxlError::OPEN_PORT_FAIL;
  }

  read_data_list_.clear();
  write_data_list_.clear();
  bus_protocol_ = {};
  return DxlError::OK;
}

DxlError Dynamixel::InitDxlComm(uint8_t comm_id, uint8_t id)
{
  return InitDxlCommImpl(comm_id, id, true);
}

DxlError Dynamixel::InitDxlCommForRecovery(uint8_t comm_id, uint8_t id)
{
  return InitDxlCommImpl(comm_id, id, false);
}

DxlError Dynamixel::InitDxlCommImpl(uint8_t comm_id, uint8_t id, bool reboot_on_alert)
{
  uint16_t dxl_model_number;
  uint8_t dxl_error = 0;

  fprintf(stderr, "[comm_id:%03d][ID:%03d] Request ping\t", comm_id, id);
  int dxl_comm_result = packet_handler_->ping(
    port_handler_, comm_id, &dxl_model_number, &dxl_error);
  if (dxl_comm_result != COMM_SUCCESS) {
    fprintf(stderr, " - COMM_ERROR : %s\n", packet_handler_->getTxRxResult(dxl_comm_result));
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }

  try {
    dxl_info_.ReadDxlModelFile(comm_id, id, dxl_model_number);
  } catch (const std::exception & e) {
    fprintf(
      stderr, "[InitDxlComm][comm_id:%03d][ID:%03d] Error reading model file: %s\n", comm_id,
      id, e.what());
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }

  if (dxl_error != 0) {
    fprintf(stderr, " - RX_PACKET_ERROR : %s\n", packet_handler_->getRxPacketError(dxl_error));

    uint16_t hw_error_addr, error_code_addr;
    uint8_t hw_error_size, error_code_size;
    bool hw_error_exists = dxl_info_.GetDxlControlItem(
      comm_id, id, "Hardware Error Status", hw_error_addr, hw_error_size);
    bool error_code_exists = dxl_info_.GetDxlControlItem(
      comm_id, id, "Error Code", error_code_addr, error_code_size);

    if (hw_error_exists) {
      uint32_t hw_error_status = 0;
      ReadItem(comm_id, id, "Hardware Error Status", hw_error_status);

      std::string error_string = "";
      uint8_t hw_error_byte = static_cast<uint8_t>(hw_error_status);

      for (int bit = 0; bit < 8; ++bit) {
        if (hw_error_byte & (1 << bit)) {
          const HardwareErrorStatusBitInfo * bit_info = get_hardware_error_status_bit_info(bit);
          if (bit_info) {
            error_string += bit_info->label;
            error_string += " (" + std::string(bit_info->description) + ")/ ";
          } else {
            error_string += "Unknown Error Bit " + std::to_string(bit) + "/ ";
          }
        }
      }

      if (!error_string.empty()) {
        fprintf(
          stderr, "[comm_id:%03d][ID:%03d] Hardware Error Details: 0x%x (%d): %s\n",
          comm_id, id, hw_error_byte, hw_error_byte, error_string.c_str());
      }
    } else if (error_code_exists) {
      uint32_t error_code = 0;
      ReadItem(comm_id, id, "Error Code", error_code);

      uint8_t error_code_byte = static_cast<uint8_t>(error_code);
      if (error_code_byte != 0x00) {
        const ErrorCodeInfo * error_info = get_error_code_info(error_code_byte);
        if (error_info) {
          fprintf(
            stderr, "[comm_id:%03d][ID:%03d] Error Code Details: 0x%x (%s): %s\n",
            comm_id, id, error_code_byte, error_info->label, error_info->description);
        } else {
          fprintf(
            stderr, "[comm_id:%03d][ID:%03d] Error Code Details: 0x%x (Unknown Error Code)\n",
            comm_id, id, error_code_byte);
        }
      }
    } else {
      fprintf(
        stderr,
        "[comm_id:%03d][ID:%03d] Neither Hardware Error Status"
        " nor Error Code control items available.\n",
        comm_id, id
      );
    }

    if (reboot_on_alert) {
      Reboot(id);
    }
    return DxlError::DXL_HARDWARE_ERROR;
  } else {
    std::string model_name = dxl_info_.GetModelName(dxl_model_number);
    fprintf(
      stderr, " - Ping succeeded. Dynamixel model number : %d (%s)\n", dxl_model_number,
      model_name.c_str());
  }

  try {
    dxl_info_.ReadDxlModelFile(comm_id, id, dxl_model_number);
  } catch (const std::exception & e) {
    fprintf(
      stderr, "[InitDxlComm][comm_id:%03d][ID:%03d] Error reading model file: %s\n", comm_id,
      id, e.what());
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }

  uint8_t firmware_version = 0;
  DxlError fw_result = ReadFirmwareVersion(comm_id, id, firmware_version);
  if (fw_result == DxlError::OK && firmware_version > 0) {
    dxl_info_.dxl_info_by_comm_.at(comm_id).at(id).firmware_version = firmware_version;
    try {
      dxl_info_.ReadDxlModelFile(comm_id, id, dxl_model_number, firmware_version);
    } catch (const std::exception & e) {
      fprintf(
        stderr,
        "[InitDxlComm][comm_id:%03d][ID:%03d] Error reading firmware-specific model file: %s\n",
        comm_id, id, e.what());
    }
  }

  read_data_list_.clear();
  write_data_list_.clear();
  return DxlError::OK;
}

DxlError Dynamixel::ReadConfiguredItemsForRecovery()
{
  std::vector<std::vector<uint32_t>> values;
  for (const auto & group : read_data_list_) {
    std::vector<uint32_t> raw;
    for (size_t i = 0; i < group.item_name.size(); ++i) {
      uint32_t value = 0;
      const auto result = ReadItem(group.comm_id, group.id_arr[i], group.item_name[i], value);
      if (result != DxlError::OK) {
        fprintf(stderr, "[Recovery snapshot][ID:%u] %s: %s\n", group.id_arr[i],
          group.item_name[i].c_str(), DxlErrorToString(result).c_str());
        return result;
      }
      raw.push_back(value);
    }
    values.push_back(std::move(raw));
  }
  for (size_t g = 0; g < read_data_list_.size(); ++g) {
    const auto & group = read_data_list_[g];
    size_t index = 0;
    ProcessReadData(
      group, 0,
      [&values, g, &index](uint8_t, uint16_t, uint8_t) {return values[g][index++];});
  }
  return DxlError::OK;
}

DxlError Dynamixel::WriteConfiguredItemsForRecovery()
{
  // Verify the neutral command before enabling torque, even if transmission succeeded.
  for (const auto & group : write_data_list_) {
    for (size_t i = 0; i < group.item_name.size(); ++i) {
      const auto & conversion = group.conversions.at(i);
      if (!conversion.has_unit) {return DxlError::CANNOT_FIND_CONTROL_ITEM;}
      const uint32_t raw = conversion.encode(*group.item_data_ptr_vec[i], {group.item_size[i]});
      auto result = WriteItem(group.comm_id, group.id_arr[i], group.item_name[i], raw);
      if (result != DxlError::OK) {
        fprintf(stderr, "[Recovery neutral write][ID:%u] %s: %s\n", group.id_arr[i],
          group.item_name[i].c_str(), DxlErrorToString(result).c_str());
        return result;
      }
      uint32_t actual = 0;
      result = ReadItem(group.comm_id, group.id_arr[i], group.item_name[i], actual);
      if (result != DxlError::OK) {
        fprintf(stderr, "[Recovery neutral readback][ID:%u] %s: %s\n", group.id_arr[i],
          group.item_name[i].c_str(), DxlErrorToString(result).c_str());
        return result;
      }
      const uint32_t mask = group.item_size[i] == 4 ? 0xffffffffu :
        (1u << (8 * group.item_size[i])) - 1;
      if ((actual & mask) != (raw & mask)) {
        fprintf(stderr, "[Recovery neutral mismatch][ID:%u] %s expected=%u actual=%u\n",
          group.id_arr[i], group.item_name[i].c_str(), raw & mask, actual & mask);
        return DxlError::ITEM_WRITE_FAIL;
      }
    }
  }
  return DxlError::OK;
}

DxlError Dynamixel::Reboot(uint8_t id)
{
  fprintf(stderr, "[ID:%03d] Rebooting...\n", id);
  uint8_t dxl_error = 0;

  int dxl_comm_result = packet_handler_->reboot(port_handler_, id, &dxl_error);

  if (dxl_comm_result != COMM_SUCCESS) {
    fprintf(
      stderr, "[ID:%03d] COMM_ERROR : %s\n",
      id, packet_handler_->getTxRxResult(dxl_comm_result));
    return DxlError::DXL_REBOOT_FAIL;
  } else if (dxl_error != 0) {
    fprintf(
      stderr, "[ID:%03d] RX_PACKET_ERROR : %s\n",
      id, packet_handler_->getRxPacketError(dxl_error));
    return DxlError::DXL_REBOOT_FAIL;
  }

  fprintf(stderr, "[ID:%03d] Reboot Success!\n", id);

  return DxlError::OK;
}

void Dynamixel::RWDataReset()
{
  read_data_list_.clear();
  write_data_list_.clear();
  byte_outputs_.clear();
  next_byte_output_ = 0;
  bus_protocol_ = {};
}

void Dynamixel::ResetCommunicationForRecovery()
{
  ResetOptimizedSyncReadPipeline();
  RWDataReset();
  use_fast_read_protocol_ = true;
  fast_read_permanent_ = false;
  fast_read_fail_count_ = 0;
  use_optimized_sync_read_protocol_ = true;
  optimized_sync_read_permanent_ = false;
  optimized_sync_read_fail_count_ = 0;
}

DxlError Dynamixel::AppendGroupItems(
  std::vector<RWItemList> & groups, uint8_t comm_id, uint8_t id,
  const std::vector<std::string> & names,
  const std::vector<std::shared_ptr<double>> & values)
{
  std::vector<uint16_t> addresses(names.size());
  std::vector<uint8_t> sizes(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    if (!dxl_info_.GetDxlControlItem(comm_id, id, names[i], addresses[i], sizes[i])) {
      fprintf(
        stderr, "[comm_id:%03d][ID:%03d] Cannot find control item in model file : %s\n",
        comm_id, id, names[i].c_str());
      return DxlError::CANNOT_FIND_CONTROL_ITEM;
    }
  }
  auto group = std::find_if(
    groups.begin(), groups.end(), [comm_id](const auto & g) {return g.comm_id == comm_id;});
  if (group == groups.end()) {
    groups.emplace_back();
    group = std::prev(groups.end());
    group->comm_id = comm_id;
  }
  for (size_t i = 0; i < names.size(); ++i) {
    group->id_arr.push_back(id);
    group->item_name.push_back(names[i]);
    group->item_addr.push_back(addresses[i]);
    group->item_size.push_back(sizes[i]);
    group->item_data_ptr_vec.push_back(values[i]);
    group->conversions.push_back(
      detail::RegisterConversion::resolve(dxl_info_, comm_id, id, names[i]));
  }
  return DxlError::OK;
}

DxlError Dynamixel::SetDxlReadItems(
  uint8_t comm_id,
  uint8_t id,
  std::vector<std::string> item_names,
  std::vector<std::shared_ptr<double>> data_vec_ptr)
{
  if (item_names.size() == 0) {
    fprintf(stderr, "[comm_id:%03d][ID:%03d] No (Sync or Bulk) Read Item\n", comm_id, id);
    return DxlError::OK;
  }

  if (item_names.size() != data_vec_ptr.size()) {
    fprintf(
      stderr, "Incorrect Read Data Size!!![%zu] [%zu]\n",
      item_names.size(), data_vec_ptr.size());
    return DxlError::SET_READ_ITEM_FAIL;
  }

  return AppendGroupItems(read_data_list_, comm_id, id, item_names, data_vec_ptr);
}

DxlError Dynamixel::SetMultiDxlRead()
{
  bus_protocol_.read_verified = false;
  read_type_ = checkReadType();

  fprintf(stderr, "Dynamixel Read Type : %s\n", read_type_ ? "bulk read" : "sync read");
  if (read_type_ == SYNC) {
    fprintf(stderr, "ID : ");
    for (auto it_read_data_list : read_data_list_) {
      fprintf(stderr, "%d, ", it_read_data_list.comm_id);
    }
    fprintf(stderr, "\n");
    fprintf(stderr, "Read items : ");
    if (!read_data_list_.empty()) {
      for (auto it_read_data_list_item_name : read_data_list_.at(0).item_name) {
        fprintf(stderr, "\t%s", it_read_data_list_item_name.c_str());
      }
    } else {
      fprintf(stderr, "(none)");
    }
    fprintf(stderr, "\n");
  } else {
    for (auto it_read_data_list : read_data_list_) {
      fprintf(stderr, "ID : %d", it_read_data_list.comm_id);
      fprintf(stderr, "\tRead items : ");
      for (auto it_read_data_list_item_name : it_read_data_list.item_name) {
        fprintf(stderr, "\t%s", it_read_data_list_item_name.c_str());
      }
      fprintf(stderr, "\n");
    }
  }

  if (read_type_ == SYNC) {
    return SetSyncReadItemAndHandler();
  } else {
    return SetBulkReadItemAndHandler();
  }
}

DxlError Dynamixel::SetDxlWriteItems(
  uint8_t comm_id,
  uint8_t id,
  std::vector<std::string> item_names,
  std::vector<std::shared_ptr<double>> data_vec_ptr)
{
  if (item_names.size() == 0) {
    fprintf(stderr, "[comm_id:%03d][ID:%03d] No (Sync or Bulk) Write Item\n", comm_id, id);
    return DxlError::OK;
  }

  if (item_names.size() != data_vec_ptr.size()) {
    fprintf(
      stderr, "Incorrect Write Data Size!!![%zu] [%zu]\n",
      item_names.size(), data_vec_ptr.size());
    return DxlError::SET_WRITE_ITEM_FAIL;
  }

  return AppendGroupItems(write_data_list_, comm_id, id, item_names, data_vec_ptr);
}

DxlError Dynamixel::SetMultiDxlWrite()
{
  if (!byte_outputs_.empty() && (!write_data_list_.empty() || OptimizedSyncReadConfigured())) {
    fprintf(stderr, "On-change byte outputs require a separate, non-pipelined sensor port.\n");
    return DxlError::SET_WRITE_ITEM_FAIL;
  }
  write_type_ = checkWriteType();

  fprintf(stderr, "Dynamixel Write Type : %s\n", write_type_ ? "bulk write" : "sync write");
  if (write_type_ == SYNC) {
    fprintf(stderr, "ID : ");
    for (auto it_id : write_data_list_) {
      fprintf(stderr, "%d, ", it_id.comm_id);
    }
    fprintf(stderr, "\n");
    fprintf(stderr, "Write items : ");
    if (!write_data_list_.empty()) {
      for (auto it_name : write_data_list_.at(0).item_name) {
        fprintf(stderr, "\t%s", it_name.c_str());
      }
    } else {
      fprintf(stderr, "(none)");
    }
    fprintf(stderr, "\n");
  } else {
    for (auto it_id : write_data_list_) {
      fprintf(stderr, "ID : %d", it_id.comm_id);
      fprintf(stderr, "\tWrite items : ");
      for (auto it_name : it_id.item_name) {
        fprintf(stderr, "\t%s", it_name.c_str());
      }
      fprintf(stderr, "\n");
    }
  }

  if (write_type_ == SYNC) {
    return SetSyncWriteItemAndHandler();
  } else {
    return SetBulkWriteItemAndHandler();
  }
}

DxlError Dynamixel::DynamixelEnable(const std::vector<std::pair<uint8_t, uint8_t>> & comm_id_id_arr)
{
  return DynamixelEnable(comm_id_id_arr, {});
}

DxlError Dynamixel::DynamixelEnable(
  const std::vector<std::pair<uint8_t, uint8_t>> & comm_id_id_arr,
  const std::function<bool()> & permit)
{
  for (const auto & device : comm_id_id_arr) {
    const auto comm_id = device.first;
    const auto id = device.second;
    uint16_t addr = 0;
    uint8_t size = 0;
    if (!dxl_info_.GetDxlControlItem(comm_id, id, "Torque Enable", addr, size)) {
      continue;
    }
    if (torque_state_[device] == TORQUE_OFF) {
      if (writeItemWithRetry({comm_id, id}, {addr, size}, TORQUE_ON, permit) != DxlError::OK) {
        fprintf(
          stderr, "[comm_id:%03d][ID:%03d] Cannot write \"Torque On\" command!\n", comm_id,
          id);
        return DxlError::ITEM_WRITE_FAIL;
      }
      torque_state_[device] = TORQUE_ON;
      fprintf(stderr, "[comm_id:%03d][ID:%03d] Torque ON\n", comm_id, id);
    }
  }
  return DxlError::OK;
}

bool Dynamixel::DisableTorqueAndVerify(const std::vector<std::pair<uint8_t, uint8_t>> & devices)
{
  // A lost Torque ON acknowledgement can leave the cache at OFF.
  for (const auto & [comm_id, id] : devices) {
    if (dxl_info_.CheckDxlControlItem(comm_id, id, "Torque Enable")) {
      WriteItem(comm_id, id, "Torque Enable", TORQUE_OFF);
    }
  }
  bool confirmed = true;
  for (const auto & device : devices) {
    const auto & [comm_id, id] = device;
    if (!dxl_info_.CheckDxlControlItem(comm_id, id, "Torque Enable")) {continue;}
    uint32_t enabled = TORQUE_ON;
    if (ReadItem(comm_id, id, "Torque Enable", enabled) != DxlError::OK || enabled != TORQUE_OFF) {
      fprintf(stderr, "[comm_id:%03d][ID:%03d] Cannot confirm Torque OFF\n", comm_id, id);
      confirmed = false;
    } else {
      torque_state_[device] = TORQUE_OFF;
    }
  }
  return confirmed;
}

DxlError Dynamixel::DynamixelDisable(
  const std::vector<std::pair<uint8_t,
  uint8_t>> & comm_id_id_arr)
{
  DxlError result = DxlError::OK;
  for (auto p : comm_id_id_arr) {
    uint8_t comm_id = p.first;
    uint8_t id = p.second;
    if (dxl_info_.CheckDxlControlItem(comm_id, id, "Torque Enable") == false) {
      continue;
    }
    if (torque_state_[{comm_id, id}] == TORQUE_ON) {
      if (WriteItem(comm_id, id, "Torque Enable", TORQUE_OFF) < 0) {
        fprintf(
          stderr, "[comm_id:%03d][ID:%03d] Cannot write \"Torque Off\" command!\n", comm_id,
          id);
        result = DxlError::ITEM_WRITE_FAIL;
      } else {
        torque_state_[{comm_id, id}] = TORQUE_OFF;
        fprintf(stderr, "[comm_id:%03d][ID:%03d] Torque OFF\n", comm_id, id);
      }
    }
  }
  return result;
}

DxlError Dynamixel::WriteItem(uint8_t comm_id, uint8_t id, std::string item_name, uint32_t data)
{
  uint16_t ITEM_ADDR;
  uint8_t ITEM_SIZE;
  if (dxl_info_.GetDxlControlItem(comm_id, id, item_name, ITEM_ADDR, ITEM_SIZE) == false) {
    fprintf(
      stderr, "[WriteItem][comm_id:%03d][ID:%03d] Cannot find control item in model file. : %s\n",
      comm_id, id,
      item_name.c_str());
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }
  return WriteItem(comm_id, id, ITEM_ADDR, ITEM_SIZE, data);
}

DxlError Dynamixel::WriteItem(
  uint8_t comm_id, uint8_t id, uint16_t addr, uint8_t size,
  uint32_t data)
{
  return writeItemWithRetry({comm_id, id}, {addr, size}, data, {});
}

DxlError Dynamixel::writeItemWithRetry(
  DynamixelInfo::DeviceAddress device, RegisterAddress item, uint32_t data,
  const std::function<bool()> & permit)
{
  const auto [comm_id, id] = device;
  const auto [addr, size] = item;
  for (int i = 0; i < MAX_COMM_RETRIES; i++) {
    int dxl_comm_result = COMM_TX_FAIL;
    uint8_t dxl_error = 0;

    if (permit && !permit()) {
      fprintf(stderr, "[comm_id:%03d][ID:%03d] Recovery permit expired before Torque ON\n",
        comm_id, id);
      return DxlError::ITEM_WRITE_FAIL;
    }
    if (size == 1) {
      dxl_comm_result =
        packet_handler_->write1ByteTxRx(
        port_handler_, comm_id, addr, static_cast<uint8_t>(data),
        &dxl_error);
    } else if (size == 2) {
      dxl_comm_result = packet_handler_->write2ByteTxRx(
        port_handler_, comm_id, addr,
        static_cast<uint16_t>(data), &dxl_error);
    } else if (size == 4) {
      dxl_comm_result = packet_handler_->write4ByteTxRx(
        port_handler_, comm_id, addr,
        static_cast<uint32_t>(data), &dxl_error);
    }

    if (dxl_comm_result != COMM_SUCCESS) {
      fprintf(
        stderr,
        "[WriteItem][ID:%03d][comm_id:%03d] COMM_ERROR : %s (retry %d/%d)\n",
        id,
        comm_id,
        packet_handler_->getTxRxResult(dxl_comm_result),
        i + 1,
        MAX_COMM_RETRIES);
      if (i == MAX_COMM_RETRIES - 1) {
        return DxlError::ITEM_WRITE_FAIL;
      }
    } else if (dxl_error != 0) {
      fprintf(
        stderr,
        "[WriteItem][ID:%03d][comm_id:%03d] RX_PACKET_ERROR : %s\n",
        id,
        comm_id,
        packet_handler_->getRxPacketError(dxl_error));
      return DxlError::ITEM_WRITE_FAIL;
    } else {
      return DxlError::OK;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  fprintf(stderr, "MAX_COMM_RETRIES should be set to 1 or more\n");
  return DxlError::ITEM_WRITE_FAIL;
}

DxlError Dynamixel::ReadItem(uint8_t comm_id, uint8_t id, std::string item_name, uint32_t & data)
{
  uint16_t ITEM_ADDR;
  uint8_t ITEM_SIZE;
  if (dxl_info_.GetDxlControlItem(comm_id, id, item_name, ITEM_ADDR, ITEM_SIZE) == false) {
    fprintf(
      stderr, "[ReadItem][comm_id:%03d][ID:%03d] Cannot find control item in model file. : %s\n",
      comm_id, id,
      item_name.c_str());
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }

  for (int i = 0; i < MAX_COMM_RETRIES; i++) {
    int dxl_comm_result = COMM_TX_FAIL;
    uint8_t dxl_error = 0;

    if (ITEM_SIZE == 1) {
      uint8_t read_data = 0;
      dxl_comm_result = packet_handler_->read1ByteTxRx(
        port_handler_, comm_id, ITEM_ADDR,
        &read_data, &dxl_error);
      data = read_data;
    } else if (ITEM_SIZE == 2) {
      uint16_t read_data = 0;
      dxl_comm_result = packet_handler_->read2ByteTxRx(
        port_handler_, comm_id, ITEM_ADDR,
        &read_data, &dxl_error);
      data = read_data;
    } else if (ITEM_SIZE == 4) {
      uint32_t read_data = 0;
      dxl_comm_result = packet_handler_->read4ByteTxRx(
        port_handler_, comm_id, ITEM_ADDR,
        &read_data, &dxl_error);
      data = read_data;
    }

    if (dxl_comm_result != COMM_SUCCESS) {
      fprintf(
        stderr,
        "[ReadItem][ID:%03d][comm_id:%03d] COMM_ERROR : %s (retry %d/%d)\n",
        id,
        comm_id,
        packet_handler_->getTxRxResult(dxl_comm_result),
        i + 1,
        MAX_COMM_RETRIES);
      if (i == MAX_COMM_RETRIES - 1) {
        return DxlError::ITEM_READ_FAIL;
      }
    } else if (dxl_error != 0) {
      bool is_alert = dxl_error & 0x80;
      if (is_alert) {
        fprintf(
          stderr,
          "[ReadItem][ID:%03d][comm_id:%03d] RX_PACKET_ERROR : %s\n",
          id,
          comm_id,
          packet_handler_->getRxPacketError(dxl_error));
        return DxlError::OK;
      }
      fprintf(
        stderr,
        "[ReadItem][ID:%03d][comm_id:%03d] RX_PACKET_ERROR : %s (retry %d/%d)\n",
        id,
        comm_id,
        packet_handler_->getRxPacketError(dxl_error),
        i + 1,
        MAX_COMM_RETRIES);
      if (i == MAX_COMM_RETRIES - 1) {
        return DxlError::ITEM_READ_FAIL;
      }
    } else {
      return DxlError::OK;
    }
  }
  fprintf(stderr, "MAX_COMM_RETRIES should be set to 1 or more\n");
  return DxlError::ITEM_READ_FAIL;
}

std::string Dynamixel::DxlErrorToString(DxlError error_num)
{
  switch (error_num) {
    case OK:
      return "OK";
    case CANNOT_FIND_CONTROL_ITEM:
      return "CANNOT_FIND_CONTROL_ITEM";
    case OPEN_PORT_FAIL:
      return "OPEN_PORT_FAIL";
    case INDIRECT_ADDR_FAIL:
      return "INDIRECT_ADDR_FAIL";
    case ITEM_WRITE_FAIL:
      return "ITEM_WRITE_FAIL";
    case ITEM_READ_FAIL:
      return "ITEM_READ_FAIL";
    case SYNC_WRITE_FAIL:
      return "SYNC_WRITE_FAIL";
    case SYNC_READ_FAIL:
      return "SYNC_READ_FAIL";
    case SET_SYNC_WRITE_FAIL:
      return "SET_SYNC_WRITE_FAIL";
    case SET_SYNC_READ_FAIL:
      return "SET_SYNC_READ_FAIL";
    case BULK_WRITE_FAIL:
      return "BULK_WRITE_FAIL";
    case BULK_READ_FAIL:
      return "BULK_READ_FAIL";
    case SET_BULK_WRITE_FAIL:
      return "SET_BULK_WRITE_FAIL";
    case SET_BULK_READ_FAIL:
      return "SET_BULK_READ_FAIL";
    case SET_READ_ITEM_FAIL:
      return "SET_READ_ITEM_FAIL";
    case SET_WRITE_ITEM_FAIL:
      return "SET_WRITE_ITEM_FAIL";
    case DXL_HARDWARE_ERROR:
      return "DXL_HARDWARE_ERROR";
    case OPTIMIZED_NO_TRANSFER:
      return "OPTIMIZED_NO_TRANSFER";
    case DXL_REBOOT_FAIL:
      return "DXL_REBOOT_FAIL";
    default:
      return "UNKNOWN_ERROR";
  }
}

DxlError Dynamixel::ReadMultiDxlData(double period_ms)
{
  read_sdk_result_ = {};
  optimized_sync_read_rx_attempted_ = false;
  optimized_sync_read_rx_received_ = false;
  read_received_ = false;

  if (read_data_list_.empty()) {
    return DxlError::OK;
  }

  // Capture the protocol before a failed read can trigger fallback.
  const bool optimized = read_type_ == SYNC && use_optimized_sync_read_protocol_ &&
    group_optimized_sync_read_;
  const auto result = read_type_ == SYNC ?
    GetDxlValueFromSyncRead(period_ms) : GetDxlValueFromBulkRead(period_ms);
  read_received_ = result == DxlError::OK && (!optimized || optimized_sync_read_rx_received_);
  bus_protocol_.read_verified |= read_received_;
  if (optimized && !optimized_read_only_ && optimized_sync_read_rx_attempted_) {
    if (read_received_) {
      optimized_port_recovery_.success();
    } else if (read_sdk_result_.valid && read_sdk_result_.result != COMM_SUCCESS) {
      optimized_port_recovery_.failure(diagnostics::HoldCause::Rx, read_sdk_result_.result);
    }
  }
  return result;
}

DxlError Dynamixel::AddByteOutput(
  uint8_t id, const std::string & name, std::shared_ptr<double> command)
{
  uint16_t address;
  uint8_t size;
  if (!command || !dxl_info_.GetDxlControlItem(id, id, name, address, size) || size != 1 ||
    std::any_of(byte_outputs_.begin(), byte_outputs_.end(), [&](const ByteOutput & item) {
      return item.id == id && item.address == address;
    }))
  {
    return DxlError::SET_WRITE_ITEM_FAIL;
  }
  byte_outputs_.push_back({id, address, std::move(command)});
  return DxlError::OK;
}

void Dynamixel::ResetByteOutputs()
{
  for (auto & item : byte_outputs_) {
    *item.command = std::numeric_limits<double>::quiet_NaN();
    item.last_acknowledged = -1;
    item.retry_after = {};
  }
  next_byte_output_ = 0;
}

DxlError Dynamixel::writeChangedByte()
{
  const auto now = std::chrono::steady_clock::now();
  for (size_t n = 0; n < byte_outputs_.size(); ++n) {
    auto & item = byte_outputs_[next_byte_output_];
    next_byte_output_ = (next_byte_output_ + 1) % byte_outputs_.size();
    const double requested = *item.command;
    // NaN means the controller has not sent a command yet.
    if (!(requested >= 0 && requested <= 255) || std::trunc(requested) != requested ||
      requested == item.last_acknowledged || now < item.retry_after)
    {
      continue;
    }
    uint8_t error = 0;
    const auto value = static_cast<uint8_t>(requested);
    const int result = packet_handler_->write1ByteTxRx(port_handler_, item.id, item.address,
        value, &error);
    write_sdk_result_ = {true, result};
    if (result != COMM_SUCCESS || error != 0) {
      item.retry_after = now + std::chrono::milliseconds(500);
      fprintf(stderr, "[GPIO id:%u addr:%u] write failed: SDK %d, device error %u\n",
        static_cast<unsigned>(item.id), static_cast<unsigned>(item.address), result,
        static_cast<unsigned>(error));
      return DxlError::ITEM_WRITE_FAIL;
    }
    item.last_acknowledged = value;
    return DxlError::OK;  // At most one unicast transaction per sensor write cycle.
  }
  return DxlError::OK;
}

DxlError Dynamixel::WriteMultiDxlData()
{
  write_sdk_result_ = {};
  if (write_data_list_.empty()) {
    if (sensor_dummy_byte_) {
      if (!OptimizedSyncReadConfigured()) {return DxlError::SYNC_WRITE_FAIL;}
      if (optimized_sync_read_rx_pending_) {return DxlError::OPTIMIZED_NO_TRANSFER;}
      const double value = *sensor_dummy_byte_;
      if (!(value >= 0 && value <= 255) || std::trunc(value) != value) {
        return DxlError::SYNC_WRITE_FAIL;
      }
      auto byte = static_cast<uint8_t>(value);
      if (!group_optimized_sync_read_->changeParam(read_data_list_.front().comm_id, &byte)) {
        return DxlError::SYNC_WRITE_FAIL;
      }
      return SetDxlValueToOptimizedSyncReadWrite();
    }
    return byte_outputs_.empty() ? DxlError::OK : writeChangedByte();
  }

  if (write_type_ == SYNC) {
    return SetDxlValueToSyncWrite();
  } else {
    return SetDxlValueToBulkWrite();
  }
}

uint8_t Dynamixel::GetFirmwareVersion(uint8_t comm_id, uint8_t id) const noexcept
{
  const auto * device = dxl_info_.FindDevice({comm_id, id});
  return device ? device->firmware_version : 0;
}

diagnostics::BusProtocol Dynamixel::GetBusProtocol() const noexcept
{
  using diagnostics::GroupRead;
  using diagnostics::GroupWrite;
  auto protocol = bus_protocol_;
  if (!read_data_list_.empty()) {
    if (read_type_ == SYNC) {
      if (OptimizedSyncReadConfigured()) {
        protocol.read = GroupRead::OptimizedSyncRead;
      } else if (use_fast_read_protocol_ && group_fast_sync_read_) {
        protocol.read = GroupRead::FastSyncRead;
      } else if (group_sync_read_) {
        protocol.read = GroupRead::SyncRead;
      }
    } else if (use_fast_read_protocol_ && group_fast_bulk_read_) {
      protocol.read = GroupRead::FastBulkRead;
    } else if (group_bulk_read_) {
      protocol.read = GroupRead::BulkRead;
    }
  }
  if (sensor_dummy_byte_ && OptimizedSyncReadConfigured()) {
    protocol.write = GroupWrite::ReadAfterWrite;
  } else if (!write_data_list_.empty()) {
    if (write_type_ == SYNC) {
      if (OptimizedSyncReadConfigured()) {
        protocol.write = GroupWrite::ReadAfterWrite;
      } else if (group_sync_write_) {
        protocol.write = GroupWrite::SyncWrite;
      }
    } else if (group_bulk_write_) {
      protocol.write = GroupWrite::BulkWrite;
    }
  }
  return protocol;
}

void Dynamixel::recordReadFallback(
  diagnostics::GroupRead from, diagnostics::FallbackReason reason) noexcept
{
  bus_protocol_.read_verified = false;
  bus_protocol_.fallback_from = from;
  bus_protocol_.fallback_reason = reason;
}

void Dynamixel::SetOptimizedSyncReadTiming(
  uint32_t return_delay_usec,
  int32_t timeout_margin_usec,
  uint32_t rx_timeout_usec, uint32_t transport_usec)
{
  optimized_timing_ = {return_delay_usec, timeout_margin_usec, rx_timeout_usec, transport_usec};
}

bool Dynamixel::checkReadType()
{
  if (read_data_list_.size() == 1) {
    if (CheckIndirectReadAvailable(read_data_list_.at(0).comm_id) != DxlError::OK) {
      return BULK;
    }
  }

  for (size_t dxl_index = 1; dxl_index < read_data_list_.size(); dxl_index++) {
    uint16_t indirect_addr[2];  // [i-1], [i]
    uint8_t indirect_size[2];   // [i-1], [i]

    if (CheckIndirectReadAvailable(read_data_list_.at(dxl_index - 1).comm_id) != DxlError::OK) {
      return BULK;
    }

    if (!dxl_info_.GetDxlControlItem(
        read_data_list_.at(dxl_index).comm_id, read_data_list_.at(dxl_index).comm_id,
        "Indirect Data Read", indirect_addr[1], indirect_size[1]) ||
      !dxl_info_.GetDxlControlItem(
        read_data_list_.at(dxl_index - 1).comm_id, read_data_list_.at(dxl_index - 1).comm_id,
        "Indirect Data Read", indirect_addr[0], indirect_size[0]))
    {
      return BULK;
    }
    if (indirect_addr[1] != indirect_addr[0] || indirect_size[1] != indirect_size[0]) {
      return BULK;
    }

    if (read_data_list_.at(dxl_index).item_size.size() !=
      read_data_list_.at(dxl_index - 1).item_size.size())
    {
      return BULK;
    }
    for (size_t item_index = 0; item_index < read_data_list_.at(dxl_index).item_size.size();
      item_index++)
    {
      if (read_data_list_.at(dxl_index).item_size.at(item_index) !=
        read_data_list_.at(dxl_index - 1).item_size.at(item_index))
      {
        return BULK;
      }
    }
  }
  return SYNC;
}

bool Dynamixel::checkWriteType()
{
  if (write_data_list_.size() == 1) {
    if (CheckIndirectWriteAvailable(write_data_list_.at(0).comm_id) != DxlError::OK) {
      return BULK;
    }
  }

  for (size_t dxl_index = 1; dxl_index < write_data_list_.size(); dxl_index++) {
    uint16_t indirect_addr[2];  // [i-1], [i]
    uint8_t indirect_size[2];   // [i-1], [i]

    if (CheckIndirectWriteAvailable(write_data_list_.at(dxl_index - 1).comm_id) != DxlError::OK) {
      return BULK;
    }

    if (!dxl_info_.GetDxlControlItem(
        write_data_list_.at(dxl_index).comm_id, write_data_list_.at(dxl_index).comm_id,
        "Indirect Data Write", indirect_addr[1], indirect_size[1]) ||
      !dxl_info_.GetDxlControlItem(
        write_data_list_.at(dxl_index - 1).comm_id, write_data_list_.at(dxl_index - 1).comm_id,
        "Indirect Data Write", indirect_addr[0], indirect_size[0]))
    {
      return BULK;
    }
    if (indirect_addr[1] != indirect_addr[0] || indirect_size[1] != indirect_size[0]) {
      return BULK;
    }

    if (write_data_list_.at(dxl_index).item_size.size() !=
      write_data_list_.at(dxl_index - 1).item_size.size())
    {
      return BULK;
    }
    for (size_t item_index = 0; item_index < write_data_list_.at(dxl_index).item_size.size();
      item_index++)
    {
      if (write_data_list_.at(dxl_index).item_size.at(item_index) !=
        write_data_list_.at(dxl_index - 1).item_size.at(item_index))
      {
        return BULK;
      }
    }
  }
  return SYNC;
}

DxlError Dynamixel::CheckIndirectWriteAvailable(uint8_t id)
{
  uint16_t INDIRECT_ADDR;
  uint8_t INDIRECT_SIZE;
  if (dxl_info_.GetDxlControlItem(
      id, id, "Indirect Address Write",
      INDIRECT_ADDR, INDIRECT_SIZE) == false)
  {
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }
  return DxlError::OK;
}

DxlError Dynamixel::SetSyncReadItemAndHandler()
{
  std::vector<uint8_t> id_arr;
  for (auto it_read_data : read_data_list_) {
    id_arr.push_back(it_read_data.comm_id);
  }

  {
    std::vector<std::pair<uint8_t, uint8_t>> pairs;
    for (auto it_read_data : read_data_list_) {
      pairs.emplace_back(it_read_data.comm_id, it_read_data.comm_id);
    }
    DynamixelDisable(pairs);
  }
  ResetIndirectRead(id_arr);

  for (auto it_read_data : read_data_list_) {
    for (size_t item_index = 0; item_index < it_read_data.item_name.size(); item_index++) {
      auto result = AddIndirectRead(
        it_read_data.comm_id,
        it_read_data.item_name.at(item_index),
        it_read_data.item_addr.at(item_index),
        it_read_data.item_size.at(item_index));

      if (result == DxlError::OK) {
      } else {
        fprintf(
          stderr,
          "[ID:%03d] Failed to Set Indirect Address Read Item: [%s], Addr: %d, Size: %d, "
          "Error code: %d\n",
          it_read_data.comm_id,
          it_read_data.item_name.at(item_index).c_str(),
          it_read_data.item_addr.at(item_index),
          it_read_data.item_size.at(item_index),
          result);
        return DxlError::SET_SYNC_READ_FAIL;
      }
    }
  }

  if (SetSyncReadHandler(id_arr) != DxlError::OK) {
    fprintf(stderr, "Cannot set the SyncRead handler.\n");
    return DxlError::SYNC_READ_FAIL;
  }

  fprintf(stderr, "Success to set SyncRead handler using indirect address\n");
  return DxlError::OK;
}

DxlError Dynamixel::SetFastSyncReadHandler(std::vector<uint8_t> id_arr)
{
  uint16_t IN_ADDR = 0;
  uint8_t IN_SIZE = 0;

  for (auto it_id : id_arr) {
    if (dxl_info_.GetDxlControlItem(
        it_id, it_id, "Indirect Data Read", IN_ADDR,
        IN_SIZE) == false)
    {
      fprintf(
        stderr,
        "Fail to set indirect address fast sync read. "
        "the dxl unincluding indirect address in control table are being used.\n");
      return DxlError::SET_SYNC_READ_FAIL;
    }
    indirect_info_read_[it_id].indirect_data_addr = IN_ADDR;
  }
  fprintf(
    stderr,
    "set fast sync read (indirect addr) : addr %d, size %d\n",
    IN_ADDR, indirect_info_read_[id_arr.at(0)].size);

  if (group_fast_sync_read_) {
    delete group_fast_sync_read_;
    group_fast_sync_read_ = nullptr;
  }
  group_fast_sync_read_ =
    new dynamixel::GroupFastSyncRead(
    port_handler_, packet_handler_,
    IN_ADDR, indirect_info_read_[id_arr.at(0)].size);

  for (auto it_id : id_arr) {
    if (group_fast_sync_read_->addParam(it_id) != true) {
      fprintf(stderr, "[ID:%03d] groupFastSyncRead addparam failed", it_id);
      return DxlError::SET_SYNC_READ_FAIL;
    }
  }
  return DxlError::OK;
}

bool Dynamixel::CanUseOptimizedSyncRead(const std::vector<uint8_t> & id_arr) const
{
  if (optimized_read_only_ || sensor_dummy_byte_) {
    if (read_type_ != SYNC || !write_data_list_.empty() || id_arr.empty() ||
      read_data_list_.size() != id_arr.size())
    {
      return false;
    }
    const auto first = indirect_info_read_.find(id_arr.front());
    if (first == indirect_info_read_.end() || !first->second.size) {return false;}
    const auto same_layout = [&](uint8_t id) {
        const auto it = indirect_info_read_.find(id);
        return it != indirect_info_read_.end() && it->second.size == first->second.size &&
               it->second.indirect_data_addr == first->second.indirect_data_addr;
      };
    return std::all_of(id_arr.begin(), id_arr.end(), same_layout);
  }
  if (read_type_ != SYNC || write_type_ != SYNC) {
    return false;
  }
  if (read_data_list_.empty() || write_data_list_.empty() || id_arr.empty()) {
    return false;
  }
  if (read_data_list_.size() != id_arr.size() || write_data_list_.size() != id_arr.size()) {
    return false;
  }

  for (auto id : id_arr) {
    auto read_it = indirect_info_read_.find(id);
    auto write_it = indirect_info_write_.find(id);
    if (read_it == indirect_info_read_.end() || write_it == indirect_info_write_.end()) {
      return false;
    }
    if (read_it->second.size == 0 || write_it->second.size == 0) {
      return false;
    }
  }

  for (const auto & read_item : read_data_list_) {
    if (std::find(id_arr.begin(), id_arr.end(), read_item.comm_id) == id_arr.end()) {
      return false;
    }
  }
  for (const auto & write_item : write_data_list_) {
    if (std::find(id_arr.begin(), id_arr.end(), write_item.comm_id) == id_arr.end()) {
      return false;
    }
  }
  return true;
}

void Dynamixel::DisableOptimizedSyncRead(diagnostics::FallbackReason reason)
{
  recordReadFallback(diagnostics::GroupRead::OptimizedSyncRead, reason);
  use_optimized_sync_read_protocol_ = false;
  optimized_sync_read_rx_pending_ = false;
  optimized_sync_read_permanent_ = false;
  group_optimized_sync_read_.reset();
  if (port_handler_) {
    port_handler_->clearPort();
  }
}

void Dynamixel::UpdateOptimizedSyncReadTiming(size_t id_count, TransferSize bytes_per_id)
{
  const int effective_baudrate = baudrate_bps_ > 0 ? baudrate_bps_ : 57600;
  const double usec_per_byte = 10.0 * 1000000.0 / static_cast<double>(effective_baudrate);
  optimized_sync_read_id_count_ = std::max<size_t>(1, id_count);

  const size_t rx_packet_bytes = 8 + id_count * (static_cast<size_t>(bytes_per_id.read) + 4);
  const size_t tx_packet_bytes = optimized_read_only_ ? 11 : 13 + id_count * bytes_per_id.write;
  optimized_sync_read_rx_wire_usec_ = static_cast<double>(rx_packet_bytes) * usec_per_byte;
  optimized_sync_read_tx_wire_usec_ = static_cast<double>(tx_packet_bytes) * usec_per_byte;

  optimized_sync_read_return_delay_usec_ = optimized_timing_.return_delay_usec > 0 ?
    optimized_timing_.return_delay_usec : 0;
  optimized_sync_read_rx_timeout_ms_ =
    static_cast<double>(optimized_timing_.rx_timeout_usec) / 1000.0;

  fprintf(
    stderr,
    "OptimizedSyncRead timing: baud=%d bps, ids=%zu, tx=%zu bytes(%.1f us), "
    "rx=%zu bytes(%.1f us), tRD=%u us%s, rx_timeout=%.3f ms, margin=%d us, "
    "rx_timeout_fixed=%u us\n",
    effective_baudrate, id_count, tx_packet_bytes, optimized_sync_read_tx_wire_usec_,
    rx_packet_bytes, optimized_sync_read_rx_wire_usec_, optimized_sync_read_return_delay_usec_,
    optimized_timing_.return_delay_usec > 0 ? " fixed" : " dynamic bootstrap",
    optimized_sync_read_rx_timeout_ms_, optimized_timing_.timeout_margin_usec,
    optimized_timing_.rx_timeout_usec);
}

void Dynamixel::UpdateOptimizedSyncReadCycleTiming(
  double rx_to_rx_usec,
  double rx_to_tx_usec)
{
  if (optimized_timing_.return_delay_usec > 0) {
    optimized_sync_read_return_delay_usec_ = optimized_timing_.return_delay_usec;
  } else {
    // The measured transport time includes both wire times and excludes the requested delay.
    const double transport_usec = transportEstimate();
    const double target_effective_delay_usec =
      rx_to_rx_usec - rx_to_tx_usec - transport_usec +
      static_cast<double>(optimized_timing_.timeout_margin_usec);
    optimized_sync_read_return_delay_usec_ =
      static_cast<uint32_t>(std::max(0.0, target_effective_delay_usec));
  }

  // Keep the receive timeout independent of the return delay.
  optimized_sync_read_rx_timeout_ms_ =
    static_cast<double>(optimized_timing_.rx_timeout_usec) / 1000.0;
}

void Dynamixel::SetOptimizedSyncReadCycleReference(
  double rx_to_rx_usec,
  std::chrono::steady_clock::time_point last_rx_start_time)
{
  optimized_sync_read_rx_to_rx_usec_ = rx_to_rx_usec;
  optimized_sync_read_last_rx_start_time_ = last_rx_start_time;
  optimized_sync_read_cycle_reference_valid_ = rx_to_rx_usec > 0.0;
}

DxlError Dynamixel::SetOptimizedSyncReadHandler(std::vector<uint8_t> id_arr)
{
  if (!CanUseOptimizedSyncRead(id_arr)) {
    return DxlError::SET_SYNC_READ_FAIL;
  }

  uint8_t first_id = id_arr.at(0);
  uint16_t read_addr = indirect_info_read_[first_id].indirect_data_addr;
  uint16_t read_size = indirect_info_read_[first_id].size;
  uint16_t write_addr = 0;
  uint16_t write_size = 0;
  if (sensor_dummy_byte_) {
    const auto model = dxl_info_.dxl_info_by_comm_.at(first_id).at(first_id).model_num;
    if (id_arr.size() != 1 || (model != 5105 && model != 42689)) {
      return DxlError::SET_SYNC_WRITE_FAIL;
    }
    // Both sensor firmwares skip the read-only Model Number byte at address zero.
    write_size = 1;
    *sensor_dummy_byte_ = static_cast<uint8_t>(model);
  } else if (!optimized_read_only_) {
    const auto & layout = indirect_info_write_.at(first_id);
    write_addr = layout.indirect_data_addr;
    write_size = layout.size;
  }
  UpdateOptimizedSyncReadTiming(id_arr.size(), {read_size, write_size});
  auto * bridge = dynamic_cast<dynamixel::PortHandlerDynamixelHubBridge *>(port_handler_);
  timestamp_bridge_ = !optimized_read_only_ && (timing_diagnostics_ ||
    (!optimized_timing_.transport_usec && !optimized_timing_.return_delay_usec)) &&
    bridge && bridge->enableRxTimestamps() ?
    bridge : nullptr;
  transport_count_ = 0;
  learned_transport_usec_ = 0;

  group_optimized_sync_read_ = std::make_unique<dynamixel::GroupOptimizedSyncRead>(
    port_handler_, packet_handler_);

  int dxl_comm_result = group_optimized_sync_read_->configureRead(
    id_arr.data(), static_cast<uint16_t>(id_arr.size()), read_addr, read_size);
  if (dxl_comm_result != COMM_SUCCESS) {
    fprintf(
      stderr, "OptimizedSyncRead configureRead failed: %s\n",
      packet_handler_->getTxRxResult(dxl_comm_result));
    DisableOptimizedSyncRead(diagnostics::FallbackReason::SetupFailed);
    return DxlError::SET_SYNC_READ_FAIL;
  }

  if (!optimized_read_only_) {
    dxl_comm_result = group_optimized_sync_read_->configureWrite(
      id_arr.data(), static_cast<uint16_t>(id_arr.size()), write_addr, write_size);
    if (dxl_comm_result != COMM_SUCCESS) {
      fprintf(
        stderr, "OptimizedSyncRead configureWrite failed: %s\n",
        packet_handler_->getTxRxResult(dxl_comm_result));
      DisableOptimizedSyncRead(diagnostics::FallbackReason::SetupFailed);
      return DxlError::SET_SYNC_WRITE_FAIL;
    }
  }

  if (response_evidence_enabled_) {
    ++response_evidence_.generation;
    response_evidence_.sequence = 0;
    response_evidence_.id_count = id_arr.size() <= 32 ? id_arr.size() : 0;
    response_evidence_.data_length = read_size;
    if (response_evidence_.id_count) {
      std::copy(id_arr.begin(), id_arr.end(), response_evidence_.ids.begin());
    }
    rx_failure_capture_ = {};
    rx_failure_capture_.port = port_handler_;
  }
  optimized_port_recovery_.resetEpoch();
  optimized_sync_read_fail_count_ = 0;
  optimized_sync_read_rx_pending_ = false;
  optimized_sync_read_permanent_ = false;
  use_optimized_sync_read_protocol_ = true;
  bus_protocol_ = {};

  fprintf(
    stderr,
    "OptimizedSyncRead handler set up successfully. read addr %d size %d, "
    "write addr %d size %d, tRD %u us\n",
    read_addr, read_size, write_addr, write_size, optimized_sync_read_return_delay_usec_);
  return DxlError::OK;
}

DxlError Dynamixel::SetSyncReadHandler(std::vector<uint8_t> id_arr)
{
  if (id_arr.size() == 0) {
    fprintf(stderr, "No Sync Read Item, not setting sync read handler\n");
    return DxlError::OK;
  }

  if (use_fast_read_protocol_) {
    DxlError fast_result = SetFastSyncReadHandler(id_arr);
    if (fast_result == DxlError::OK) {
      if ((optimized_read_only_ || sensor_dummy_byte_) && use_optimized_sync_read_protocol_) {
        if (SetOptimizedSyncReadHandler(id_arr) == DxlError::OK) {
          fprintf(stderr, "Optimized sensor %s selected for %zu sensor(s)\n",
            sensor_dummy_byte_ ? "read-after-write" : "read-only", id_arr.size());
          return DxlError::OK;
        }
        if (sensor_dummy_byte_) {return DxlError::SET_SYNC_READ_FAIL;}
        fprintf(stderr, "Read-only Optimized setup failed; using FastSyncRead\n");
      }
      fprintf(stderr, "FastSyncRead handler set up successfully.\n");
      return DxlError::OK;
    } else {
      fprintf(stderr, "FastSyncRead handler failed, falling back to normal SyncRead.\n");
      recordReadFallback(
        diagnostics::GroupRead::FastSyncRead, diagnostics::FallbackReason::SetupFailed);
      use_fast_read_protocol_ = false;
    }
  }
  uint16_t IN_ADDR = 0;
  uint8_t IN_SIZE = 0;

  for (auto it_id : id_arr) {
    if (dxl_info_.GetDxlControlItem(
        it_id, it_id, "Indirect Data Read", IN_ADDR,
        IN_SIZE) == false)
    {
      fprintf(
        stderr,
        "Fail to set indirect address sync read. "
        "the dxl unincluding indirect address in control table are being used.\n");
      return DxlError::SET_SYNC_READ_FAIL;
    }
    indirect_info_read_[it_id].indirect_data_addr = IN_ADDR;
  }
  fprintf(
    stderr,
    "set sync read (indirect addr) : addr %d, size %d\n",
    IN_ADDR, indirect_info_read_[id_arr.at(0)].size);

  if (group_sync_read_) {
    delete group_sync_read_;
    group_sync_read_ = nullptr;
  }
  group_sync_read_ =
    new dynamixel::GroupSyncRead(
    port_handler_, packet_handler_,
    IN_ADDR, indirect_info_read_[id_arr.at(0)].size);

  for (auto it_id : id_arr) {
    if (group_sync_read_->addParam(it_id) != true) {
      fprintf(stderr, "[ID:%03d] groupSyncRead addparam failed", it_id);
      return DxlError::SET_SYNC_READ_FAIL;
    }
  }

  return DxlError::OK;
}

bool Dynamixel::CanReplayInitialCommand() const
{
  if (GetBusProtocol().write != diagnostics::GroupWrite::ReadAfterWrite) {return false;}
  if (sensor_dummy_byte_) {return write_data_list_.empty();}

  // A lost reply can hide a successful write. Retry only torque-off motor setpoints.
  for (const auto & group : write_data_list_) {
    if (group.item_name.empty()) {return false;}
    for (size_t i = 0; i < group.item_name.size(); ++i) {
      const auto torque = torque_state_.find({group.comm_id, group.id_arr.at(i)});
      if (torque == torque_state_.end() || torque->second != TORQUE_OFF) {return false;}
      const auto & name = group.item_name[i];
      if (name != "Goal Position" && name != "Goal Velocity" && name != "Goal Current" &&
        name != "Goal Torque" && name != "Current Offset" &&
        name != "MIT P Gain" && name != "MIT D Gain")
      {
        return false;
      }
    }
  }
  return !write_data_list_.empty();
}

bool Dynamixel::OptimizedStartupStatusOk() const
{
  if (!group_optimized_sync_read_ || !optimized_sync_read_rx_received_) {return false;}
  // A valid group reply can contain individual device errors.
  for (const auto & group : read_data_list_) {
    uint8_t error = 0;
    if (!group_optimized_sync_read_->getError(group.comm_id, &error) || error != 0) {
      fprintf(stderr, "Invalid optimized startup status [ID:%u] [error:0x%02x]\n",
        static_cast<unsigned>(group.comm_id), static_cast<unsigned>(error));
      return false;
    }
  }
  return true;
}

void Dynamixel::ResetOptimizedSyncReadPipeline()
{
  optimized_port_recovery_.resetEpoch();
  if (group_optimized_sync_read_ && optimized_sync_read_rx_pending_) {
    const double rx_timeout_ms = optimized_sync_read_rx_timeout_ms_ > 0.0 ?
      optimized_sync_read_rx_timeout_ms_ : 1.0;
    port_handler_->setPacketTimeout(rx_timeout_ms);
    group_optimized_sync_read_->rxPacket();
  }

  optimized_sync_read_rx_pending_ = false;
  optimized_sync_read_rx_attempted_ = false;
  optimized_sync_read_rx_received_ = false;
  optimized_sync_read_tx_time_valid_ = false;
  optimized_sync_read_cycle_reference_valid_ = false;

  if (port_handler_) {
    port_handler_->clearPort();
    port_handler_->is_using_ = false;
  }
}

void Dynamixel::ObserveOptimizedTransport()
{
  const int64_t arrival_ns = timestamp_bridge_->lastReadTimestampNs();
  const double elapsed_us = static_cast<double>(arrival_ns - request_realtime_ns_) / 1000.0;
  const double request_age_us = std::chrono::duration<double, std::micro>(
    std::chrono::steady_clock::now() - optimized_sync_read_last_tx_time_).count();
  if (timing_diagnostics_ && elapsed_us >= 0 && elapsed_us <= request_age_us) {
    response_arrival_ns_ = request_stamp_steady_ns_ + (arrival_ns - request_realtime_ns_);
  }
  if (optimized_timing_.transport_usec || optimized_timing_.return_delay_usec) {
    return;
  }
  const double sample = elapsed_us - optimized_sync_read_last_return_delay_usec_;
  if (sample <= 0 || elapsed_us > request_age_us) {return;}

  transport_samples_[transport_count_++] = sample;
  if (transport_count_ == transport_samples_.size()) {
    // Use the 29th of 32 samples to limit the effect of delay spikes.
    auto p90 = transport_samples_.begin() + 28;
    std::nth_element(transport_samples_.begin(), p90, transport_samples_.end());
    learned_transport_usec_ = learned_transport_usec_ > 0 ?
      learned_transport_usec_ + 0.25 * (*p90 - learned_transport_usec_) : *p90;
    transport_count_ = 0;
  }
}

DxlError Dynamixel::GetDxlValueFromOptimizedSyncRead(double period_ms)
{
  if (!group_optimized_sync_read_ || !optimized_sync_read_rx_pending_) {
    return DxlError::SYNC_READ_FAIL;
  }

  const double rx_timeout_ms = optimized_sync_read_rx_timeout_ms_ > 0.0 ?
    optimized_sync_read_rx_timeout_ms_ : period_ms;
  port_handler_->setPacketTimeout(rx_timeout_ms);

  optimized_sync_read_rx_attempted_ = true;
  optimized_sync_read_rx_received_ = false;
  int dxl_comm_result;
  if (response_evidence_enabled_) {
    dynamixel::ScopedRxFailureCapture scope(&rx_failure_capture_);
    dxl_comm_result = group_optimized_sync_read_->rxPacket();
    const auto & snapshot = rx_failure_capture_.snapshot;
    if (snapshot.sequence != response_evidence_.sequence) {
      response_evidence_.sequence = snapshot.sequence;
      response_evidence_.sdk_result = snapshot.result;
      response_evidence_.received_bytes = snapshot.received_bytes;
      response_evidence_.parser_wait_target = snapshot.parser_wait_target;
      response_evidence_.stored_bytes = snapshot.stored_bytes;
      response_evidence_.skip_stuffing = snapshot.skip_stuffing;
      std::copy_n(snapshot.bytes, snapshot.stored_bytes, response_evidence_.bytes.begin());
    }
  } else {
    dxl_comm_result = group_optimized_sync_read_->rxPacket();
  }
  read_sdk_result_ = {true, dxl_comm_result};
  response_arrival_ns_ = 0;
  if (timestamp_bridge_ && optimized_sync_read_tx_time_valid_ && dxl_comm_result == COMM_SUCCESS) {
    ObserveOptimizedTransport();
  }
  optimized_sync_read_rx_pending_ = false;
  optimized_sync_read_tx_time_valid_ = false;
  if (dxl_comm_result != COMM_SUCCESS) {
    if (port_handler_) {
      port_handler_->clearPort();
      port_handler_->is_using_ = false;
    }
    fprintf(
      stderr,
      "OptimizedSyncRead Rx Fail [Dxl Size : %ld] [Error code : %d] "
      "[timeout %.3f ms] [opt_return_delay %u us] [sample skipped]\n",
      read_data_list_.size(), dxl_comm_result, rx_timeout_ms,
      optimized_sync_read_last_return_delay_usec_);
    return DxlError::SYNC_READ_FAIL;
  }

  optimized_sync_read_rx_received_ = true;
  return DxlError::OK;
}

DxlError Dynamixel::RequestOptimizedRead()
{
  if (!OptimizedSyncReadConfigured() || optimized_sync_read_rx_pending_ ||
    read_data_list_.empty())
  {
    return DxlError::SYNC_READ_FAIL;
  }
  const auto size = indirect_info_read_.at(read_data_list_.front().comm_id).size;
  const int result = packet_handler_->optimizedSyncReadTx(port_handler_, size,
      read_data_list_.size());
  if (result != COMM_SUCCESS) {
    read_sdk_result_ = {true, result};
    return DxlError::SYNC_READ_FAIL;
  }
  optimized_sync_read_rx_pending_ = true;
  return DxlError::OK;
}

DxlError Dynamixel::GetDxlValueFromSyncRead(double period_ms)
{
  if (optimized_read_only_ && use_optimized_sync_read_protocol_ && group_optimized_sync_read_) {
    const auto result = RequestOptimizedRead();
    if (result != DxlError::OK) {return result;}
  }
  if (use_optimized_sync_read_protocol_ && group_optimized_sync_read_ &&
    optimized_sync_read_rx_pending_ &&
    (optimized_sync_read_permanent_ || optimized_sync_read_fail_count_ < 10))
  {
    DxlError comm_result = GetDxlValueFromOptimizedSyncRead(period_ms);
    if (comm_result == DxlError::OK && optimized_sync_read_rx_received_) {
      for (const auto & it_read_data : read_data_list_) {
        uint8_t id = it_read_data.comm_id;
        uint16_t indirect_addr = indirect_info_read_[id].indirect_data_addr;
        ProcessReadData(
          it_read_data, indirect_addr,
          [this](uint8_t lambda_id, uint16_t addr, uint8_t size) {
            return group_optimized_sync_read_->getData(lambda_id, addr, size);
          });
      }
      optimized_sync_read_permanent_ = true;
      optimized_sync_read_fail_count_ = 0;
      return DxlError::OK;
    } else if (comm_result == DxlError::OK) {
      return DxlError::OK;
    } else if (!optimized_sync_read_permanent_) {
      ++optimized_sync_read_fail_count_;
      fprintf(
        stderr,
        "OptimizedSyncRead Rx failed (attempt %d/10). Skipping fallback read in this "
        "cycle to keep the control period bounded.\n",
        optimized_sync_read_fail_count_);
      if (optimized_sync_read_fail_count_ >= 10) {
        fprintf(
          stderr,
          "OptimizedSyncRead failed 10 times, switching to FastSyncRead/SyncRead path.\n");
        DisableOptimizedSyncRead(diagnostics::FallbackReason::RxRetryLimit);
      }
      return DxlError::SYNC_READ_FAIL;
    } else {
      return comm_result;
    }
  }

  if (use_optimized_sync_read_protocol_ && group_optimized_sync_read_) {
    // The next write starts the read. No pending reply means no new sample.
    if (!optimized_read_only_ && (optimized_port_recovery_.awaitingRecovery() ||
      optimized_port_recovery_.waitingToRetry()))
    {
      return DxlError::OPTIMIZED_NO_TRANSFER;
    }
    return DxlError::OK;
  }

  if (use_fast_read_protocol_ && group_fast_sync_read_ &&
    (fast_read_permanent_ || fast_read_fail_count_ < 10))
  {
    DxlError comm_result = ProcessReadCommunication(port_handler_, period_ms, true, true);
    if (comm_result == DxlError::OK) {
      for (const auto & it_read_data : read_data_list_) {
        uint8_t id = it_read_data.comm_id;
        uint16_t indirect_addr = indirect_info_read_[id].indirect_data_addr;
        ProcessReadData(
          it_read_data, indirect_addr,
          [this](uint8_t lambda_id, uint16_t addr, uint8_t size) {
            return group_fast_sync_read_->getData(lambda_id, addr, size);
          });
      }
      fast_read_permanent_ = true;
      return DxlError::OK;
    } else if (!fast_read_permanent_) {
      ++fast_read_fail_count_;
      fprintf(stderr, "FastSyncRead TxRx failed (attempt %d/10)\n", fast_read_fail_count_);
      if (fast_read_fail_count_ >= 10) {
        fprintf(
          stderr, "FastSyncRead failed 10 times, switching to normal SyncRead "
          "permanently.\n");
        recordReadFallback(
          diagnostics::GroupRead::FastSyncRead, diagnostics::FallbackReason::TxRxRetryLimit);
        use_fast_read_protocol_ = false;
        std::vector<uint8_t> id_arr;
        for (const auto & it_read_data : read_data_list_) {
          id_arr.push_back(it_read_data.comm_id);
        }
        SetSyncReadHandler(id_arr);
      }
      return DxlError::SYNC_READ_FAIL;
    } else {
      return comm_result;
    }
  }
  DxlError comm_result = ProcessReadCommunication(port_handler_, period_ms, true, false);
  if (comm_result != DxlError::OK) {
    return comm_result;
  }
  for (const auto & it_read_data : read_data_list_) {
    uint8_t id = it_read_data.comm_id;
    uint16_t indirect_addr = indirect_info_read_[id].indirect_data_addr;
    ProcessReadData(
      it_read_data, indirect_addr,
      [this](uint8_t lambda_id, uint16_t addr, uint8_t size) {
        return group_sync_read_->getData(lambda_id, addr, size);
      });
  }
  return DxlError::OK;
}

DxlError Dynamixel::SetBulkReadItemAndHandler()
{
  if (group_fast_bulk_read_) {
    delete group_fast_bulk_read_;
    group_fast_bulk_read_ = nullptr;
  }
  group_fast_bulk_read_ = new dynamixel::GroupFastBulkRead(port_handler_, packet_handler_);

  if (group_bulk_read_) {
    delete group_bulk_read_;
    group_bulk_read_ = nullptr;
  }
  group_bulk_read_ = new dynamixel::GroupBulkRead(port_handler_, packet_handler_);

  std::vector<uint8_t> indirect_id_arr;
  std::vector<uint8_t> direct_id_arr;

  std::vector<RWItemList> indirect_read_data_list;
  std::vector<RWItemList> direct_read_data_list;

  for (auto it_read_data : read_data_list_) {
    if (CheckIndirectReadAvailable(it_read_data.comm_id) == DxlError::OK) {
      indirect_id_arr.push_back(it_read_data.comm_id);
      indirect_read_data_list.push_back(it_read_data);
    } else {
      direct_id_arr.push_back(it_read_data.comm_id);
      direct_read_data_list.push_back(it_read_data);
    }
  }

  for (auto it_read_data : direct_read_data_list) {
    if (it_read_data.item_addr.empty() || it_read_data.item_size.empty()) {
      continue;
    }
    uint16_t min_addr = it_read_data.item_addr[0];
    uint16_t max_end_addr = it_read_data.item_addr[0] + it_read_data.item_size[0];
    for (size_t item_index = 1; item_index < it_read_data.item_addr.size(); ++item_index) {
      uint16_t addr = it_read_data.item_addr[item_index];
      uint16_t size = it_read_data.item_size[item_index];
      if (addr < min_addr) {min_addr = addr;}
      if (addr + size > max_end_addr) {max_end_addr = addr + size;}
    }
    uint8_t total_size = static_cast<uint8_t>(max_end_addr - min_addr);
    std::string group_item_names;
    for (size_t i = 0; i < it_read_data.item_name.size(); ++i) {
      group_item_names += it_read_data.item_name[i];
      if (i + 1 < it_read_data.item_name.size()) {group_item_names += " + ";}
    }
    if (AddDirectRead(
        it_read_data.comm_id,
        group_item_names,
        min_addr,
        total_size) != DxlError::OK)
    {
      fprintf(stderr, "Cannot set the BulkRead handler.\n");
      return DxlError::BULK_READ_FAIL;
    }
    fprintf(
      stderr,
      "set bulk read (direct addr) : addr %d, size %d\n",
      min_addr, total_size);
  }

  {
    std::vector<std::pair<uint8_t, uint8_t>> pairs;
    for (auto cid : indirect_id_arr) {
      pairs.emplace_back(cid, cid);
    }
    DynamixelDisable(pairs);
  }
  ResetIndirectRead(indirect_id_arr);

  for (auto it_read_data : indirect_read_data_list) {
    for (size_t item_index = 0; item_index < it_read_data.item_name.size();
      item_index++)
    {
      auto result = AddIndirectRead(
        it_read_data.comm_id,
        it_read_data.item_name.at(item_index),
        it_read_data.item_addr.at(item_index),
        it_read_data.item_size.at(item_index));

      if (result == DxlError::OK) {
        fprintf(
          stderr, "[ID:%03d] Add Indirect Address Read Item : [%s]\n",
          it_read_data.comm_id,
          it_read_data.item_name.at(item_index).c_str());
      } else if (result == DxlError::INDIRECT_ADDR_FAIL) {
        fprintf(
          stderr,
          "[ID:%03d] Failed to Set Indirect Address Read Item : [%s], Addr: %d, Size: %d, "
          "Error code: %d\n",
          it_read_data.comm_id,
          it_read_data.item_name.at(item_index).c_str(),
          it_read_data.item_addr.at(item_index),
          it_read_data.item_size.at(item_index),
          result);
        return DxlError::INDIRECT_ADDR_FAIL;
      } else if (result == DxlError::CANNOT_FIND_CONTROL_ITEM) {
        fprintf(
          stderr, "[ID:%03d] 'Indirect Address Read' is not defined in control table, "
          "Cannot set Indirect Address Read for : [%s]\n",
          it_read_data.comm_id,
          it_read_data.item_name.at(item_index).c_str());
        return DxlError::CANNOT_FIND_CONTROL_ITEM;
      }
    }
  }

  if (SetBulkReadHandler(indirect_id_arr) != DxlError::OK) {
    fprintf(stderr, "Cannot set the BulkRead handler.\n");
    return DxlError::BULK_READ_FAIL;
  }

  fprintf(stderr, "Success to set BulkRead handler using indirect address\n");
  return DxlError::OK;
}

DxlError Dynamixel::SetFastBulkReadHandler(std::vector<uint8_t> id_arr)
{
  uint16_t IN_ADDR = 0;
  uint8_t IN_SIZE = 0;

  for (auto it_id : id_arr) {
    if (dxl_info_.GetDxlControlItem(
        it_id, it_id, "Indirect Data Read", IN_ADDR,
        IN_SIZE) == false)
    {
      fprintf(
        stderr,
        "Fail to set indirect address fast bulk read. "
        "the dxl unincluding indirect address in control table are being used.\n");
      return DxlError::SET_BULK_READ_FAIL;
    }
    indirect_info_read_[it_id].indirect_data_addr = IN_ADDR;

    fprintf(
      stderr,
      "set fast bulk read (indirect addr) : addr %d, size %d\n",
      IN_ADDR, indirect_info_read_[it_id].size);
  }

  for (auto it_id : id_arr) {
    uint8_t ID = it_id;
    uint16_t ADDR = indirect_info_read_[ID].indirect_data_addr;
    uint8_t SIZE = indirect_info_read_[ID].size;
    auto addParamResult = group_fast_bulk_read_->addParam(ID, ADDR, SIZE);
    if (addParamResult) {
      fprintf(
        stderr, "[ID:%03d] Add BulkRead item : [Indirect Item Data][%d][%d]\n", ID, ADDR, SIZE);
    } else {
      fprintf(
        stderr, "[ID:%03d] Failed to BulkRead item : [Indirect Item Data]]\n", ID);
      return DxlError::SET_BULK_READ_FAIL;
    }
  }
  return DxlError::OK;
}

DxlError Dynamixel::SetBulkReadHandler(std::vector<uint8_t> id_arr)
{
  if (use_fast_read_protocol_) {
    DxlError fast_result = SetFastBulkReadHandler(id_arr);
    if (fast_result == DxlError::OK) {
      fprintf(stderr, "FastBulkRead handler set up successfully.\n");
      return DxlError::OK;
    } else {
      fprintf(stderr, "FastBulkRead handler failed, falling back to normal BulkRead.\n");
      recordReadFallback(
        diagnostics::GroupRead::FastBulkRead, diagnostics::FallbackReason::SetupFailed);
      use_fast_read_protocol_ = false;
    }
  }

  uint16_t IN_ADDR = 0;
  uint8_t IN_SIZE = 0;

  for (auto it_id : id_arr) {
    if (dxl_info_.GetDxlControlItem(
        it_id, it_id, "Indirect Data Read", IN_ADDR,
        IN_SIZE) == false)
    {
      fprintf(
        stderr,
        "Fail to set indirect address bulk read. "
        "the dxl unincluding indirect address in control table are being used.\n");
      return DxlError::SET_BULK_READ_FAIL;
    }
    indirect_info_read_[it_id].indirect_data_addr = IN_ADDR;

    fprintf(
      stderr,
      "set bulk read (indirect addr) : addr %d, size %d\n",
      IN_ADDR, indirect_info_read_[it_id].size);
  }

  for (auto it_id : id_arr) {
    uint8_t ID = it_id;
    uint16_t ADDR = indirect_info_read_[ID].indirect_data_addr;
    uint8_t SIZE = indirect_info_read_[ID].size;
    auto addParamResult = group_bulk_read_->addParam(ID, ADDR, SIZE);
    if (addParamResult) {
      fprintf(
        stderr, "[ID:%03d] Add BulkRead item : [Indirect Item Data][%d][%d]\n", ID, ADDR, SIZE);
    } else {
      fprintf(
        stderr, "[ID:%03d] Failed to BulkRead item : [Indirect Item Data]]\n", ID);
      return DxlError::SET_BULK_READ_FAIL;
    }
  }
  return DxlError::OK;
}

DxlError Dynamixel::AddDirectRead(
  uint8_t id, std::string item_name, uint16_t item_addr, uint8_t item_size)
{
  if (group_bulk_read_->addParam(id, item_addr, item_size) == true) {
    fprintf(
      stderr, "[ID:%03d] Add BulkRead item : [%s][%d][%d]\n",
      id, item_name.c_str(), item_addr, item_size);
  } else {
    fprintf(
      stderr, "[ID:%03d] Failed to BulkRead item : [%s][%d][%d]\n",
      id, item_name.c_str(), item_addr, item_size);
    return DxlError::SET_BULK_READ_FAIL;
  }

  if (group_fast_bulk_read_->addParam(id, item_addr, item_size) == true) {
    fprintf(
      stderr, "[ID:%03d] Add FastBulkRead item : [%s][%d][%d]\n",
      id, item_name.c_str(), item_addr, item_size);
  } else {
    fprintf(
      stderr, "[ID:%03d] Failed to FastBulkRead item : [%s][%d][%d]\n",
      id, item_name.c_str(), item_addr, item_size);
    return DxlError::SET_BULK_READ_FAIL;
  }
  return DxlError::OK;
}

DxlError Dynamixel::GetDxlValueFromBulkRead(double period_ms)
{
  if (use_fast_read_protocol_ && group_fast_bulk_read_ &&
    (fast_read_permanent_ || fast_read_fail_count_ < 10))
  {
    DxlError comm_result = ProcessReadCommunication(port_handler_, period_ms, false, true);
    if (comm_result == DxlError::OK) {
      if (group_bulk_read_) {
        delete group_bulk_read_;
        group_bulk_read_ = nullptr;
      }

      for (const auto & it_read_data : read_data_list_) {
        uint8_t id = it_read_data.comm_id;
        uint16_t indirect_addr = indirect_info_read_[id].indirect_data_addr;
        if (CheckIndirectReadAvailable(id) != DxlError::OK) {
          ProcessReadData(
            it_read_data, std::nullopt,
            [this](uint8_t lambda_id, uint16_t addr, uint8_t size) {
              return group_fast_bulk_read_->getData(lambda_id, addr, size);
            });
        } else {
          ProcessReadData(
            it_read_data, indirect_addr,
            [this](uint8_t lambda_id, uint16_t addr, uint8_t size) {
              return group_fast_bulk_read_->getData(lambda_id, addr, size);
            });
        }
      }
      fast_read_permanent_ = true;
      return DxlError::OK;
    } else if (!fast_read_permanent_) {
      ++fast_read_fail_count_;
      fprintf(stderr, "FastBulkRead TxRx failed (attempt %d/10)\n", fast_read_fail_count_);
      if (fast_read_fail_count_ >= 10) {
        if (group_fast_bulk_read_) {
          delete group_fast_bulk_read_;
          group_fast_bulk_read_ = nullptr;
        }
        fprintf(
          stderr,
          "FastBulkRead failed 10 times, switching to normal BulkRead permanently.\n");
        recordReadFallback(
          diagnostics::GroupRead::FastBulkRead, diagnostics::FallbackReason::TxRxRetryLimit);
        use_fast_read_protocol_ = false;
        std::vector<uint8_t> indirect_id_arr;

        for (const auto & it_read_data : read_data_list_) {
          if (CheckIndirectReadAvailable(it_read_data.comm_id) == DxlError::OK) {
            indirect_id_arr.push_back(it_read_data.comm_id);
          }
        }

        SetBulkReadHandler(indirect_id_arr);
      }
      return DxlError::BULK_READ_FAIL;
    } else {
      return comm_result;
    }
  }
  DxlError comm_result = ProcessReadCommunication(port_handler_, period_ms, false, false);
  if (comm_result != DxlError::OK) {
    return comm_result;
  }

  for (const auto & it_read_data : read_data_list_) {
    uint8_t id = it_read_data.comm_id;
    uint16_t indirect_addr = indirect_info_read_[id].indirect_data_addr;
    if (CheckIndirectReadAvailable(id) != DxlError::OK) {
      ProcessReadData(
        it_read_data, std::nullopt,
        [this](uint8_t lambda_id, uint16_t addr, uint8_t size) {
          return group_bulk_read_->getData(lambda_id, addr, size);
        });
    } else {
      ProcessReadData(
        it_read_data, indirect_addr,
        [this](uint8_t lambda_id, uint16_t addr, uint8_t size) {
          return group_bulk_read_->getData(lambda_id, addr, size);
        });
    }
  }
  return DxlError::OK;
}

DxlError Dynamixel::ProcessReadCommunication(
  dynamixel::PortHandler * port_handler,
  double period_ms,
  bool is_sync,
  bool is_fast)
{
  int dxl_comm_result;

  if (is_sync) {
    if (is_fast && group_fast_sync_read_) {
      dxl_comm_result = group_fast_sync_read_->txPacket();
    } else if (group_sync_read_) {
      dxl_comm_result = group_sync_read_->txPacket();
    } else {
      return DxlError::SYNC_READ_FAIL;
    }
    read_sdk_result_ = {true, dxl_comm_result};
    if (dxl_comm_result != COMM_SUCCESS) {
      fprintf(
        stderr, "%s Tx Fail [Dxl Size : %ld] [Error code : %d]\n",
        is_fast ? "FastSyncRead" : "SyncRead",
        read_data_list_.size(), dxl_comm_result);
      return DxlError::SYNC_READ_FAIL;
    }
  } else {
    if (is_fast && group_fast_bulk_read_) {
      dxl_comm_result = group_fast_bulk_read_->txPacket();
    } else if (group_bulk_read_) {
      dxl_comm_result = group_bulk_read_->txPacket();
    } else {
      return DxlError::BULK_READ_FAIL;
    }
    read_sdk_result_ = {true, dxl_comm_result};
    if (dxl_comm_result != COMM_SUCCESS) {
      fprintf(
        stderr, "%s Tx Fail [Dxl Size : %ld] [Error code : %d]\n",
        is_fast ? "FastBulkRead" : "BulkRead",
        read_data_list_.size(), dxl_comm_result);
      return DxlError::BULK_READ_FAIL;
    }
  }

  // A low-rate sensor can require a longer timeout than the controller period.
  if (is_sync && configured_sync_read_rx_timeout_usec_ > 0) {
    port_handler->setPacketTimeout(
      static_cast<double>(configured_sync_read_rx_timeout_usec_) / 1000.0);
  } else if (period_ms > 0) {
    port_handler->setPacketTimeout(period_ms);
  }

  if (is_sync) {
    if (is_fast && group_fast_sync_read_) {
      dxl_comm_result = group_fast_sync_read_->rxPacket();
    } else if (group_sync_read_) {
      dxl_comm_result = group_sync_read_->rxPacket();
    } else {
      return DxlError::SYNC_READ_FAIL;
    }
    read_sdk_result_ = {true, dxl_comm_result};
    if (dxl_comm_result != COMM_SUCCESS) {
      fprintf(
        stderr, "%s Rx Fail [Dxl Size : %ld] [Error code : %d]\n",
        is_fast ? "FastSyncRead" : "SyncRead",
        read_data_list_.size(), dxl_comm_result);
      return DxlError::SYNC_READ_FAIL;
    }
  } else {
    if (is_fast && group_fast_bulk_read_) {
      dxl_comm_result = group_fast_bulk_read_->rxPacket();
    } else if (group_bulk_read_) {
      dxl_comm_result = group_bulk_read_->rxPacket();
    } else {
      return DxlError::BULK_READ_FAIL;
    }
    read_sdk_result_ = {true, dxl_comm_result};
    if (dxl_comm_result != COMM_SUCCESS) {
      fprintf(
        stderr, "%s Rx Fail [Dxl Size : %ld] [Error code : %d]\n",
        is_fast ? "FastBulkRead" : "BulkRead",
        read_data_list_.size(), dxl_comm_result);
      return DxlError::BULK_READ_FAIL;
    }
  }

  return DxlError::OK;
}

void Dynamixel::ProcessReadData(
  const RWItemList & group, std::optional<uint16_t> indirect_addr,
  const std::function<uint32_t(uint8_t, uint16_t, uint8_t)> & get_data)
{
  uint16_t cursor = indirect_addr.value_or(0);
  for (size_t i = 0; i < group.item_name.size(); ++i) {
    const auto size = group.item_size[i];
    const auto address = indirect_addr ? cursor : group.item_addr[i];
    const auto raw = get_data(group.comm_id, address, size);
    cursor += size;
    const auto id = indirect_addr ? group.id_arr[i] : group.comm_id;
    const auto & name = group.item_name[i];
    const auto conversion = id == group.id_arr[i] ? group.conversions[i] :
      detail::RegisterConversion::resolve(dxl_info_, group.comm_id, id, name);
    auto & value = *group.item_data_ptr_vec[i];
    if (conversion.has_unit) {
      value = conversion.decode(raw, {size});
    } else if (name == "Present Position") {
      value = dxl_info_.ConvertValueToRadian(group.comm_id, id, static_cast<int32_t>(raw));
    } else {
      value = static_cast<double>(raw);
    }
  }
}

void Dynamixel::ResetIndirectRead(std::vector<uint8_t> id_arr)
{
  IndirectInfo temp;
  temp.indirect_data_addr = 0;
  temp.size = 0;
  temp.cnt = 0;
  temp.item_name.clear();
  temp.item_size.clear();
  for (auto it_id : id_arr) {
    indirect_info_read_[it_id] = temp;
  }
}

DxlError Dynamixel::CheckIndirectReadAvailable(uint8_t id)
{
  uint16_t INDIRECT_ADDR;
  uint8_t INDIRECT_SIZE;
  if (dxl_info_.GetDxlControlItem(
      id, id, "Indirect Address Read",
      INDIRECT_ADDR, INDIRECT_SIZE) == false)
  {
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }
  return DxlError::OK;
}

DxlError Dynamixel::AddIndirectRead(
  uint8_t id,
  std::string item_name,
  uint16_t item_addr,
  uint8_t item_size)
{
  uint16_t INDIRECT_ADDR;
  uint8_t INDIRECT_SIZE;
  if (dxl_info_.GetDxlControlItem(
      id, id, "Indirect Address Read",
      INDIRECT_ADDR, INDIRECT_SIZE) == true)
  {
    uint8_t using_size = indirect_info_read_[id].size;

    for (uint16_t i = 0; i < item_size; i++) {
      DxlError write_result = DxlError::INDIRECT_ADDR_FAIL;
      uint16_t addr = static_cast<uint16_t>(INDIRECT_ADDR + (using_size * 2));
      uint16_t item_addr_i = item_addr + i;

      write_result = WriteItem(id, id, addr, 2, item_addr_i);

      if (write_result != DxlError::OK) {
        fprintf(stderr, "[AddIndirectRead][ID:%03d] WriteItem failed\n", id);
        return DxlError::INDIRECT_ADDR_FAIL;
      }
      using_size++;
    }
    indirect_info_read_[id].size = using_size;
    indirect_info_read_[id].cnt += 1;
    indirect_info_read_[id].item_name.push_back(item_name);
    indirect_info_read_[id].item_size.push_back(item_size);

    return DxlError::OK;
  } else {
    return DxlError::CANNOT_FIND_CONTROL_ITEM;
  }
}

DxlError Dynamixel::SetSyncWriteItemAndHandler()
{
  std::vector<uint8_t> id_arr;
  for (auto it_write_data : write_data_list_) {
    id_arr.push_back(it_write_data.comm_id);
  }

  {
    std::vector<std::pair<uint8_t, uint8_t>> pairs;
    for (auto cid : id_arr) {
      pairs.emplace_back(cid, cid);
    }
    DynamixelDisable(pairs);
  }
  ResetIndirectWrite(id_arr);

  for (auto it_write_data : write_data_list_) {
    for (size_t item_index = 0; item_index < it_write_data.item_name.size();
      item_index++)
    {
      if (AddIndirectWrite(
          it_write_data.comm_id,
          it_write_data.item_name.at(item_index),
          it_write_data.item_addr.at(item_index),
          it_write_data.item_size.at(item_index)) != DxlError::OK)
      {
        fprintf(stderr, "Cannot set the SyncWrite handler.\n");
        return DxlError::SYNC_WRITE_FAIL;
      }
    }
  }

  if (SetSyncWriteHandler(id_arr) < 0) {
    fprintf(stderr, "Cannot set the SyncWrite handler.\n");
    return DxlError::SYNC_WRITE_FAIL;
  }

  fprintf(stderr, "Success to set SyncWrite handler using indirect address\n");
  return DxlError::OK;
}

DxlError Dynamixel::SetSyncWriteHandler(std::vector<uint8_t> id_arr)
{
  if (id_arr.size() == 0) {
    fprintf(stderr, "No Sync Write Item, not setting sync write handler\n");
    return DxlError::OK;
  }

  uint16_t INDIRECT_ADDR = 0;
  uint8_t INDIRECT_SIZE;

  for (auto it_id : id_arr) {
    if (dxl_info_.GetDxlControlItem(
        it_id, it_id, "Indirect Data Write", INDIRECT_ADDR,
        INDIRECT_SIZE) == false)
    {
      fprintf(
        stderr,
        "Fail to set indirect address sync write. "
        "the dxl unincluding indirect address in control table are being used.\n");
      return DxlError::SET_SYNC_WRITE_FAIL;
    }
    indirect_info_write_[it_id].indirect_data_addr = INDIRECT_ADDR;
  }
  fprintf(
    stderr,
    "set sync write (indirect addr) : addr %d, size %d\n",
    INDIRECT_ADDR, indirect_info_write_[id_arr.at(0)].size);

  delete group_sync_write_;
  group_sync_write_ = nullptr;
  group_sync_write_ =
    new dynamixel::GroupSyncWrite(
    port_handler_, packet_handler_,
    INDIRECT_ADDR, indirect_info_write_[id_arr.at(0)].size);

  if (use_optimized_sync_read_protocol_) {
    DxlError optimized_result = SetOptimizedSyncReadHandler(id_arr);
    if (optimized_result != DxlError::OK) {
      fprintf(
        stderr,
        "OptimizedSyncRead handler failed, keeping FastSyncRead/SyncRead path.\n");
    }
  }

  return DxlError::OK;
}

DxlError Dynamixel::SetDxlValueToOptimizedSyncReadWrite()
{
  if (!group_optimized_sync_read_) {
    return DxlError::SYNC_WRITE_FAIL;
  }

  std::array<uint8_t, UINT8_MAX> buffer{};
  for (const auto & group : write_data_list_) {
    const auto layout = indirect_info_write_.find(group.comm_id);
    if (layout == indirect_info_write_.end() ||
      !PackGroupWrite(group, layout->second, false, buffer.data()) ||
      !group_optimized_sync_read_->changeParam(group.comm_id, buffer.data()))
    {
      fprintf(stderr, "[ID:%03d] OptimizedSyncRead changeParam failed\n", group.comm_id);
      optimized_sync_read_rx_pending_ = false;
      return DxlError::SYNC_WRITE_FAIL;
    }
  }

  // A busy port does not consume a retry. Repack the latest command when it becomes available.
  if (optimized_port_recovery_.withholdWrite(port_handler_->is_using_)) {
    return DxlError::OPTIMIZED_NO_TRANSFER;
  }

  const auto tx_start_time = std::chrono::steady_clock::now();
  if (optimized_sync_read_cycle_reference_valid_) {
    const double rx_to_tx_usec = std::chrono::duration<double, std::micro>(
      tx_start_time - optimized_sync_read_last_rx_start_time_).count();
    if (rx_to_tx_usec >= 0.0) {
      UpdateOptimizedSyncReadCycleTiming(optimized_sync_read_rx_to_rx_usec_, rx_to_tx_usec);
    }
  }
  const uint32_t sent_return_delay_usec = optimized_sync_read_return_delay_usec_;
  if (timestamp_bridge_) {
    if (timing_diagnostics_) {
      // Sample both clocks together to convert socket timestamps to steady time.
      request_stamp_steady_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    request_realtime_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  }
  int dxl_comm_result = group_optimized_sync_read_->txReadAfterWrite(sent_return_delay_usec);
  write_sdk_result_ = {true, dxl_comm_result};
  if (dxl_comm_result != COMM_SUCCESS) {
    fprintf(stderr, "%s\n", packet_handler_->getTxRxResult(dxl_comm_result));
    optimized_sync_read_rx_pending_ = false;
    optimized_sync_read_tx_time_valid_ = false;
    return DxlError::SYNC_WRITE_FAIL;
  }

  optimized_sync_read_last_tx_time_ = tx_start_time;
  optimized_sync_read_last_return_delay_usec_ = sent_return_delay_usec;
  optimized_sync_read_tx_time_valid_ = true;
  optimized_sync_read_rx_pending_ = true;
  return DxlError::OK;
}

DxlError Dynamixel::SetDxlValueToSyncWrite()
{
  if (use_optimized_sync_read_protocol_ && group_optimized_sync_read_) {
    // Leave the pending reply for read() before sending another write.
    if (optimized_sync_read_rx_pending_) {
      return DxlError::OPTIMIZED_NO_TRANSFER;
    }
    DxlError optimized_result = SetDxlValueToOptimizedSyncReadWrite();
    if (optimized_result == DxlError::OK || optimized_result == DxlError::OPTIMIZED_NO_TRANSFER ||
      optimized_port_recovery_.waitingToRetry())
    {
      return optimized_result;
    }

    // Packing errors do not count as a second bus failure during recovery.
    const bool permanent = optimized_sync_read_permanent_;
    const bool second_failure = write_sdk_result_.valid &&
      optimized_port_recovery_.awaitingRecovery();
    if (!permanent) {
      ++optimized_sync_read_fail_count_;
      fprintf(
        stderr,
        "OptimizedSyncRead Tx failed (attempt %d/10).\n",
        optimized_sync_read_fail_count_);
      if (optimized_sync_read_fail_count_ >= 10) {
        fprintf(
          stderr,
          "OptimizedSyncRead Tx failed 10 times, switching to FastSyncRead/SyncRead path.\n");
        DisableOptimizedSyncRead(diagnostics::FallbackReason::TxRetryLimit);
      }
    }
    if (write_sdk_result_.valid && write_sdk_result_.result == COMM_TX_FAIL) {
      optimized_port_recovery_.failure(diagnostics::HoldCause::Tx, write_sdk_result_.result);
    }
    if (permanent || second_failure) {return optimized_result;}
  }

  std::array<uint8_t, UINT8_MAX> buffer{};
  for (const auto & group : write_data_list_) {
    const auto & layout = indirect_info_write_.at(group.comm_id);
    if (!PackGroupWrite(group, layout, false, buffer.data()) ||
      !group_sync_write_->addParam(group.comm_id, buffer.data()))
    {
      group_sync_write_->clearParam();
      fprintf(stderr, "[ID:%03d] groupSyncWrite addparam failed\n", group.comm_id);
      return DxlError::SYNC_WRITE_FAIL;
    }
  }

  int dxl_comm_result = group_sync_write_->txPacket();
  write_sdk_result_ = {true, dxl_comm_result};
  group_sync_write_->clearParam();

  if (dxl_comm_result != COMM_SUCCESS) {
    fprintf(stderr, "%s\n", packet_handler_->getTxRxResult(dxl_comm_result));
    return DxlError::SYNC_WRITE_FAIL;
  } else {
    return DxlError::OK;
  }
}

DxlError Dynamixel::SetBulkWriteItemAndHandler()
{
  std::vector<uint8_t> id_arr;
  for (auto it_write_data : write_data_list_) {
    id_arr.push_back(it_write_data.comm_id);
  }

  delete group_bulk_write_;
  group_bulk_write_ = nullptr;
  group_bulk_write_ = new dynamixel::GroupBulkWrite(port_handler_, packet_handler_);

  std::vector<uint8_t> indirect_id_arr;
  std::vector<uint8_t> direct_id_arr;

  std::vector<RWItemList> indirect_write_data_list;
  std::vector<RWItemList> direct_write_data_list;

  for (auto it_write_data : write_data_list_) {
    if (CheckIndirectWriteAvailable(it_write_data.comm_id) == DxlError::OK) {
      indirect_id_arr.push_back(it_write_data.comm_id);
      indirect_write_data_list.push_back(it_write_data);
    } else {
      direct_id_arr.push_back(it_write_data.comm_id);
      direct_write_data_list.push_back(it_write_data);
    }
  }

  ResetDirectWrite(direct_id_arr);

  for (auto it_write_data : direct_write_data_list) {
    if (it_write_data.item_addr.empty() || it_write_data.item_size.empty()) {
      continue;
    }
    uint16_t min_addr = it_write_data.item_addr[0];
    uint16_t max_end_addr = it_write_data.item_addr[0] + it_write_data.item_size[0];
    for (size_t item_index = 1; item_index < it_write_data.item_addr.size(); ++item_index) {
      uint16_t addr = it_write_data.item_addr[item_index];
      uint16_t size = it_write_data.item_size[item_index];
      if (addr < min_addr) {min_addr = addr;}
      if (addr + size > max_end_addr) {max_end_addr = addr + size;}
    }
    uint8_t total_size = static_cast<uint8_t>(max_end_addr - min_addr);

    std::vector<std::pair<uint16_t, uint16_t>> addr_ranges;
    for (size_t item_index = 0; item_index < it_write_data.item_addr.size(); ++item_index) {
      addr_ranges.push_back(
        {
          it_write_data.item_addr[item_index],
          it_write_data.item_addr[item_index] + it_write_data.item_size[item_index]
        });
    }
    std::sort(addr_ranges.begin(), addr_ranges.end());

    for (size_t i = 0; i < addr_ranges.size() - 1; ++i) {
      if (addr_ranges[i].second != addr_ranges[i + 1].first) {
        fprintf(
          stderr, "[ID:%03d] Error: Gap detected between items at addresses %d and %d\n",
          it_write_data.comm_id, addr_ranges[i].second, addr_ranges[i + 1].first);
        return DxlError::BULK_WRITE_FAIL;
      }
    }

    direct_info_write_[it_write_data.comm_id].indirect_data_addr = min_addr;
    direct_info_write_[it_write_data.comm_id].size = total_size;
    direct_info_write_[it_write_data.comm_id].cnt =
      static_cast<uint16_t>(it_write_data.item_name.size());
    direct_info_write_[it_write_data.comm_id].item_name = it_write_data.item_name;
    direct_info_write_[it_write_data.comm_id].item_size = it_write_data.item_size;

    fprintf(
      stderr,
      "set bulk write (direct addr) : addr %d, size %d\n",
      min_addr, total_size);
  }

  {
    std::vector<std::pair<uint8_t, uint8_t>> pairs;
    for (auto cid : indirect_id_arr) {
      pairs.emplace_back(cid, cid);
    }
    DynamixelDisable(pairs);
  }
  ResetIndirectWrite(indirect_id_arr);

  for (auto it_write_data : indirect_write_data_list) {
    for (size_t item_index = 0; item_index < it_write_data.item_name.size();
      item_index++)
    {
      if (AddIndirectWrite(
          it_write_data.comm_id,
          it_write_data.item_name.at(item_index),
          it_write_data.item_addr.at(item_index),
          it_write_data.item_size.at(item_index)) != DxlError::OK)
      {
        fprintf(stderr, "Cannot set the BulkWrite handler.\n");
        return DxlError::BULK_WRITE_FAIL;
      }

      fprintf(
        stderr, "[ID:%03d] Add Indirect Address Write Item : [%s]\n",
        it_write_data.comm_id,
        it_write_data.item_name.at(item_index).c_str());
    }
  }

  if (SetBulkWriteHandler(indirect_id_arr) < 0) {
    fprintf(stderr, "Cannot set the BulkWrite handler.\n");
    return DxlError::BULK_WRITE_FAIL;
  }

  fprintf(stderr, "Success to set BulkWrite handler using indirect address\n");
  return DxlError::OK;
}

DxlError Dynamixel::SetBulkWriteHandler(std::vector<uint8_t> id_arr)
{
  uint16_t IN_ADDR = 0;
  uint8_t IN_SIZE = 0;

  for (auto it_id : id_arr) {
    if (dxl_info_.GetDxlControlItem(
        it_id, it_id, "Indirect Data Write", IN_ADDR,
        IN_SIZE) == false)
    {
      fprintf(
        stderr,
        "Fail to set indirect address bulk write. "
        "the dxl unincluding indirect address in control table are being used.\n");
      return DxlError::SET_BULK_WRITE_FAIL;
    }
    indirect_info_write_[it_id].indirect_data_addr = IN_ADDR;

    fprintf(
      stderr,
      "set bulk write (indirect addr) : addr %d, size %d\n",
      IN_ADDR, indirect_info_write_[it_id].size);
  }

  return DxlError::OK;
}

DxlError Dynamixel::SetDxlValueToBulkWrite()
{
  std::array<uint8_t, UINT8_MAX> buffer{};
  for (const auto & group : write_data_list_) {
    const auto it = direct_info_write_.find(group.comm_id);
    const bool direct = it != direct_info_write_.end();
    const auto & layout = direct ? it->second : indirect_info_write_.at(group.comm_id);
    if (!PackGroupWrite(group, layout, direct, buffer.data()) ||
      !group_bulk_write_->addParam(
        group.comm_id, layout.indirect_data_addr, layout.size, buffer.data()))
    {
      group_bulk_write_->clearParam();
      fprintf(stderr, "[ID:%03d] groupBulkWrite addparam failed\n", group.comm_id);
      return DxlError::BULK_WRITE_FAIL;
    }
  }

  int dxl_comm_result = group_bulk_write_->txPacket();
  write_sdk_result_ = {true, dxl_comm_result};
  group_bulk_write_->clearParam();

  if (dxl_comm_result != COMM_SUCCESS) {
    fprintf(stderr, "%s\n", packet_handler_->getTxRxResult(dxl_comm_result));
    return DxlError::BULK_WRITE_FAIL;
  } else {
    return DxlError::OK;
  }
}

void Dynamixel::ResetIndirectWrite(std::vector<uint8_t> id_arr)
{
  IndirectInfo temp;
  temp.indirect_data_addr = 0;
  temp.size = 0;
  temp.cnt = 0;
  temp.item_name.clear();
  temp.item_size.clear();
  for (auto it_id : id_arr) {
    indirect_info_write_[it_id] = temp;
  }
}

DxlError Dynamixel::AddIndirectWrite(
  uint8_t id,
  std::string item_name,
  uint16_t item_addr,
  uint8_t item_size)
{
  uint16_t INDIRECT_ADDR;
  uint8_t INDIRECT_SIZE;
  dxl_info_.GetDxlControlItem(id, id, "Indirect Address Write", INDIRECT_ADDR, INDIRECT_SIZE);

  uint8_t using_size = indirect_info_write_[id].size;

  for (uint16_t i = 0; i < item_size; i++) {
    if (WriteItem(
        id, id, static_cast<uint16_t>(INDIRECT_ADDR + (using_size * 2)), 2,
        item_addr + i) != DxlError::OK)
    {
      return DxlError::SET_BULK_WRITE_FAIL;
    }
    using_size++;
  }
  indirect_info_write_[id].size = using_size;
  indirect_info_write_[id].cnt += 1;
  indirect_info_write_[id].item_name.push_back(item_name);
  indirect_info_write_[id].item_size.push_back(item_size);

  return DxlError::OK;
}

void Dynamixel::ResetDirectWrite(std::vector<uint8_t> id_arr)
{
  IndirectInfo temp;
  temp.indirect_data_addr = 0;
  temp.size = 0;
  temp.cnt = 0;
  temp.item_name.clear();
  temp.item_size.clear();
  for (auto it_id : id_arr) {
    direct_info_write_[it_id] = temp;
  }
}

// The SDK copies each group payload, so the buffer can be reused for the next device.
bool Dynamixel::PackGroupWrite(
  const RWItemList & group, const IndirectInfo & layout, bool direct, uint8_t * buffer)
{
  if (layout.cnt != group.item_name.size()) {return false;}
  size_t offset = 0;
  for (size_t i = 0; i < layout.cnt; ++i) {
    const auto size = group.item_size[i];
    if ((size != 1 && size != 2 && size != 4) || offset + size > layout.size) {
      return false;
    }
    const auto id = direct ? group.comm_id : group.id_arr[i];
    const auto & name = group.item_name[i];
    const auto conversion = id == group.id_arr[i] ? group.conversions[i] :
      detail::RegisterConversion::resolve(dxl_info_, group.comm_id, id, name);
    const double value = *group.item_data_ptr_vec[i];
    uint32_t raw;
    if (conversion.has_unit) {
      raw = conversion.encode(value, {size});
    } else if (name == "Goal Position") {
      raw = static_cast<uint32_t>(dxl_info_.ConvertRadianToValue(group.comm_id, id, value));
    } else {
      raw = static_cast<uint32_t>(value);
    }
    WriteValueToBuffer(buffer, static_cast<uint8_t>(offset), raw, size);
    offset += size;
  }
  return offset == layout.size;
}

void Dynamixel::WriteValueToBuffer(uint8_t * buffer, uint8_t offset, uint32_t value, uint8_t size)
{
  if (size == 1) {
    buffer[offset] = static_cast<uint8_t>(value);
  } else if (size == 2) {
    uint16_t value_16 = static_cast<uint16_t>(value);
    buffer[offset + 0] = DXL_LOBYTE(value_16);
    buffer[offset + 1] = DXL_HIBYTE(value_16);
  } else if (size == 4) {
    buffer[offset + 0] = DXL_LOBYTE(DXL_LOWORD(value));
    buffer[offset + 1] = DXL_HIBYTE(DXL_LOWORD(value));
    buffer[offset + 2] = DXL_LOBYTE(DXL_HIWORD(value));
    buffer[offset + 3] = DXL_HIBYTE(DXL_HIWORD(value));
  }
}
}  // namespace dynamixel_hardware_interface
