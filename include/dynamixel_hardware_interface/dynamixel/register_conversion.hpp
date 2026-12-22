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
// Author: Woojin Wie

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__REGISTER_CONVERSION_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__REGISTER_CONVERSION_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>

#include "dynamixel_hardware_interface/dynamixel/dynamixel_info.hpp"

namespace dynamixel_hardware_interface
{
namespace detail
{

// Keep the division. Rounding a reciprocal can change the raw command.
struct RegisterConversion
{
  double unit{1.0};
  double offset{0.0};
  bool is_signed{false};
  bool has_offset{false};
  bool has_unit{false};

  static RegisterConversion resolve(
    DynamixelInfo & model, uint8_t comm_id, uint8_t id, const std::string & item)
  {
    RegisterConversion result;
    result.has_unit = model.GetDxlUnitAndSign(comm_id, id, item, result.unit, result.is_signed);
    if (result.has_unit) {
      result.has_offset = model.GetDxlOffsetValue(comm_id, id, item, result.offset);
    }
    return result;
  }

  struct Width {uint8_t bytes;};

  double decode(uint32_t raw, Width width) const
  {
    double value;
    switch (width.bytes) {
      case 1:
        value = is_signed ? static_cast<int8_t>(raw) : static_cast<uint8_t>(raw);
        break;
      case 2:
        value = is_signed ? static_cast<int16_t>(raw) : static_cast<uint16_t>(raw);
        break;
      case 4:
        value = is_signed ? static_cast<double>(static_cast<int32_t>(raw)) :
          static_cast<double>(raw);
        break;
      default:
        throw std::runtime_error("Unsupported register width " + std::to_string(width.bytes));
    }
    value *= unit;
    return has_offset ? value + offset : value;
  }

  uint32_t encode(double value, Width width) const
  {
    if (has_offset) {value -= offset;}
    value /= unit;
    switch (width.bytes) {
      case 1:
        if (is_signed) {return static_cast<uint32_t>(static_cast<int8_t>(value));}
        return static_cast<uint8_t>(value);
      case 2:
        if (is_signed) {return static_cast<uint32_t>(static_cast<int16_t>(value));}
        return static_cast<uint16_t>(value);
      case 4:
        if (is_signed) {return static_cast<uint32_t>(static_cast<int32_t>(value));}
        return static_cast<uint32_t>(value);
      default:
        throw std::runtime_error("Unsupported register width " + std::to_string(width.bytes));
    }
  }
};

}  // namespace detail
}  // namespace dynamixel_hardware_interface

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__REGISTER_CONVERSION_HPP_
