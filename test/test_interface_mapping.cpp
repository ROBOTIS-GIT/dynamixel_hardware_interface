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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "dynamixel_hardware_interface/interface_mapping.hpp"

namespace
{
using dynamixel_hardware_interface::HandlerVarType;
using dynamixel_hardware_interface::detail::TransmissionMapping;
using dynamixel_hardware_interface::detail::bindSensors;

HandlerVarType channel(
  const std::string & name, const std::vector<std::string> & interfaces,
  const std::vector<double> & values)
{
  HandlerVarType result{};
  result.name = name;
  result.interface_name_vec = interfaces;
  for (auto value : values) {
    result.value_ptr_vec.push_back(std::make_shared<double>(value));
  }
  return result;
}

TEST(InterfaceMapping, ResolvesFirstAliasPerInputAndAppliesConversionAfterSum)
{
  const auto a = channel("a", {"load", "current"}, {5, 4});
  const auto b = channel("b", {"load"}, {3});
  const auto out = channel("joint", {"effort", "skip", "empty"}, {12, 13, 14});
  const auto other = channel("other", {"effort"}, {-1});
  TransmissionMapping plan;
  plan.bind(
    {out, other}, {a, b}, {{2, -1}, {0.5, 0.5}},
    {{"effort", {"current", "load"}}, {"empty", {"missing"}}}, "joint", "effort");
  int conversions = 0;
  auto convert = [&](double x) {++conversions; return x * x;};
  plan.apply(convert);
  EXPECT_DOUBLE_EQ(*out.value_ptr_vec[0], 25);
  EXPECT_DOUBLE_EQ(*out.value_ptr_vec[1], 13);
  EXPECT_DOUBLE_EQ(*out.value_ptr_vec[2], 0);
  EXPECT_DOUBLE_EQ(*other.value_ptr_vec[0], 3.5);
  EXPECT_EQ(conversions, 1);
  *b.value_ptr_vec[0] = 1;
  plan.apply(convert);
  EXPECT_DOUBLE_EQ(*out.value_ptr_vec[0], 49);
  EXPECT_EQ(conversions, 2);
}

TEST(InterfaceMapping, PreservesZeroTermsAndRebindsCommands)
{
  const auto a = channel("a", {"position"}, {2});
  const auto b = channel("b", {"position"}, {std::numeric_limits<double>::quiet_NaN()});
  const auto out = channel("motor", {"Goal Position", "Goal Torque"}, {9, 17});
  TransmissionMapping plan;
  const auto plain = [](double x) {return x;};
  plan.bind({out}, {a, b}, {{1, 0}}, {{"Goal Position", {"position"}}}, "", "");
  plan.apply(plain);
  EXPECT_TRUE(std::isnan(*out.value_ptr_vec.front()));
  EXPECT_DOUBLE_EQ(*out.value_ptr_vec[1], 17);
  plan.bind({out}, {a}, {{-2}}, {{"Goal Position", {"position"}}}, "", "");
  plan.apply(plain);
  EXPECT_DOUBLE_EQ(*out.value_ptr_vec.front(), -4);
  plan.bind({}, {}, {}, {}, "", "");
  *a.value_ptr_vec[0] = 4;
  plan.apply(plain);
  EXPECT_DOUBLE_EQ(*out.value_ptr_vec.front(), -4);
}

TEST(InterfaceMapping, BindsSensorFieldsByComponentAndName)
{
  auto sensor = channel("imu", {"y", "missing", "x"}, {2, 3, 4});
  auto gpio = channel("imu", {"x", "y"}, {5, 6});
  auto other = channel("other", {"x"}, {7});
  const auto bindings = bindSensors({sensor}, {gpio, other});
  ASSERT_EQ(bindings.size(), 2u);
  *gpio.value_ptr_vec[0] = 8;
  for (const auto & binding : bindings) {
    *binding.output = *binding.input;
  }
  EXPECT_DOUBLE_EQ(*sensor.value_ptr_vec[0], 6);
  EXPECT_DOUBLE_EQ(*sensor.value_ptr_vec[1], 3);
  EXPECT_DOUBLE_EQ(*sensor.value_ptr_vec[2], 8);
}
}  // namespace
