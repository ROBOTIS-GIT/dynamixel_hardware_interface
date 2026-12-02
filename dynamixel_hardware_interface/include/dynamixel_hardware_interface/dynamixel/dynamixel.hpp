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

#include "cyclo_core/dynamixel/dynamixel.hpp"
#include "dynamixel_hardware_interface/dynamixel/dynamixel_info.hpp"

namespace dynamixel_hardware_interface
{
using cyclo_core::Dynamixel;
using cyclo_core::IndirectInfo;
using cyclo_core::RWItemBufInfo;
using cyclo_core::RWItemList;

using cyclo_core::DxlError;
using cyclo_core::OK;
using cyclo_core::CANNOT_FIND_CONTROL_ITEM;
using cyclo_core::OPEN_PORT_FAIL;
using cyclo_core::INDIRECT_ADDR_FAIL;
using cyclo_core::ITEM_WRITE_FAIL;
using cyclo_core::ITEM_READ_FAIL;
using cyclo_core::SYNC_WRITE_FAIL;
using cyclo_core::SYNC_READ_FAIL;
using cyclo_core::SET_SYNC_WRITE_FAIL;
using cyclo_core::SET_SYNC_READ_FAIL;
using cyclo_core::BULK_WRITE_FAIL;
using cyclo_core::BULK_READ_FAIL;
using cyclo_core::SET_BULK_WRITE_FAIL;
using cyclo_core::SET_BULK_READ_FAIL;
using cyclo_core::SET_READ_ITEM_FAIL;
using cyclo_core::SET_WRITE_ITEM_FAIL;
using cyclo_core::DXL_HARDWARE_ERROR;
using cyclo_core::DXL_REBOOT_FAIL;

using cyclo_core::HardwareErrorStatusBitInfo;
using cyclo_core::HardwareErrorStatusTable;
using cyclo_core::get_hardware_error_status_bit_info;
using cyclo_core::ErrorCodeInfo;
using cyclo_core::ErrorCodeTable;
using cyclo_core::get_error_code_info;
}  // namespace dynamixel_hardware_interface

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__DYNAMIXEL_HPP_
