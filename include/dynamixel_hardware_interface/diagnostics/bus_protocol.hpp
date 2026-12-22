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

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__BUS_PROTOCOL_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__BUS_PROTOCOL_HPP_

#include <cstdint>

namespace dynamixel_hardware_interface::diagnostics
{
enum class GroupRead : uint8_t
{
  None, SyncRead, BulkRead, FastSyncRead, FastBulkRead, OptimizedSyncRead
};
enum class GroupWrite : uint8_t {None, SyncWrite, BulkWrite, ReadAfterWrite};
enum class FallbackReason : uint8_t {None, SetupFailed, TxRetryLimit, RxRetryLimit, TxRxRetryLimit};

struct BusProtocol
{
  GroupRead read{GroupRead::None};
  GroupWrite write{GroupWrite::None};
  bool read_verified{false};
  GroupRead fallback_from{GroupRead::None};
  FallbackReason fallback_reason{FallbackReason::None};
};
}  // namespace dynamixel_hardware_interface::diagnostics

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__BUS_PROTOCOL_HPP_
