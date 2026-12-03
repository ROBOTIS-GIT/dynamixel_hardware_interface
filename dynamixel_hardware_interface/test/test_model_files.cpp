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

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>

#include "dhi_contract.hpp"
#include "dynamixel_hardware_interface/dynamixel/dynamixel.hpp"
#include "dynamixel_hardware_interface/dynamixel/dynamixel_info.hpp"

namespace dhi_test
{
using dynamixel_hardware_interface::DxlError;
using dynamixel_hardware_interface::Dynamixel;
using dynamixel_hardware_interface::DynamixelInfo;

namespace
{
constexpr char type_info[] =
  "[type info]\n"
  "value_of_zero_radian_position\t100\n"
  "value_of_min_radian_position\t60\n"
  "value_of_max_radian_position\t220\n"
  "min_radian\t-2\n"
  "max_radian\t3\n";

constexpr char table_header[] = "[control table]\nAddress\tSize\tData Name\n";

class ModelFiles : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string pattern = (std::filesystem::temp_directory_path() / "dhi-model-XXXXXX").string();
    ASSERT_NE(mkdtemp(pattern.data()), nullptr);
    folder = pattern;
    store("dynamixel.model", "Number\tName\n1\tsample.model\n");
    model.SetDxlModelFolderPath(folder.c_str());
    model.InitDxlModelInfo();
    ASSERT_EQ(model.GetModelName(1), "sample.model");
  }

  void TearDown() override
  {
    if (!folder.empty()) {
      std::error_code error;
      std::filesystem::remove_all(folder, error);
      EXPECT_FALSE(error) << error.message();
    }
  }

  void store(const std::string & filename, const std::string & contents)
  {
    std::ofstream stream;
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream.open(folder / filename, std::ios::binary);
    stream << contents;
    stream.close();
  }

  // Supply all five legacy conversion fields whenever a model is successfully loaded.
  std::filesystem::path folder;
  DynamixelInfo model;
};

TEST_F(ModelFiles, CrLfSectionHeaderCausesTheParserToReportAMissingControlTable)
{
  store("sample.model", "[control table]\r\nAddress\tSize\tData Name\r\n100\t1\tA\r\n");
  EXPECT_THROW(model.ReadDxlModelFile(1, 1, 1), std::runtime_error);
}

TEST_F(ModelFiles, CrLfControlRowKeepsTheCarriageReturnInTheRegisteredItemName)
{
  store("sample.model", std::string(type_info) + table_header + "100\t1\tA\r\n");
  ASSERT_NO_THROW(model.ReadDxlModelFile(1, 1, 1));
  EXPECT_FALSE(model.CheckDxlControlItem(1, 1, "A"));
  EXPECT_TRUE(model.CheckDxlControlItem(1, 1, "A\r"));
}

TEST_F(ModelFiles, TypeInfoWithoutAControlTableThrowsAndLeavesNoRegisteredItem)
{
  store("sample.model", type_info);
  EXPECT_THROW(model.ReadDxlModelFile(1, 1, 1), std::runtime_error);
  EXPECT_FALSE(model.CheckDxlControlItem(1, 1, "A"));
}

TEST_F(ModelFiles, AddressAliasesResolveAndADuplicateNameSelectsTheFirstDeclaration)
{
  store(
    "sample.model", std::string(type_info) + table_header +
    "100\t2\tReading\n100\t2\tAlias\n300\t4\tReading\n");
  ASSERT_NO_THROW(model.ReadDxlModelFile(1, 1, 1));
  for (const auto * name : {"Reading", "Alias"}) {
    SCOPED_TRACE(name);
    uint16_t address = 0;
    uint8_t size = 0;
    ASSERT_TRUE(model.GetDxlControlItem(1, 1, name, address, size));
    EXPECT_EQ(address, 100u);
    EXPECT_EQ(size, 2u);
  }
}

TEST_F(ModelFiles, LegacyPositionUsesSeparatePositiveAndNegativeSlopesCenteredOnTheZeroCount)
{
  store("sample.model", std::string(type_info) + table_header + "100\t4\tPresent Position\n");
  ASSERT_NO_THROW(model.ReadDxlModelFile(1, 1, 1));
  struct Sample {int32_t count; double radians;};
  for (const auto & sample : {Sample{60, -2}, {80, -1}, {100, 0}, {140, 1}, {220, 3}}) {
    SCOPED_TRACE(sample.count);
    EXPECT_DOUBLE_EQ(model.ConvertValueToRadian(1, 1, sample.count), sample.radians);
    EXPECT_EQ(model.ConvertRadianToValue(1, 1, sample.radians), sample.count);
  }
  // Fractional count displacements truncate toward zero before adding the center count.
  EXPECT_EQ(model.ConvertRadianToValue(1, 1, -0.03125), 100);
  EXPECT_EQ(model.ConvertRadianToValue(1, 1, 0.03125), 101);
}

class MalformedNumber : public ModelFiles, public ::testing::WithParamInterface<std::string> {};

TEST_P(MalformedNumber, ReadingTheSameFileThrowsInTheParserAndReturnsAnErrorFromTheWrapper)
{
  store("sample.model", GetParam());
  EXPECT_THROW(model.ReadDxlModelFile(1, 1, 1), std::runtime_error);
  Dynamixel wrapper(folder.c_str());
  EXPECT_EQ(wrapper.ReadDxlModelFile(1, 1, 1), DxlError::CANNOT_FIND_CONTROL_ITEM);
}

INSTANTIATE_TEST_SUITE_P(
  ModelSections, MalformedNumber,
  ::testing::Values(
    "[type info]\nmax_radian\tinvalid\n[control table]\nAddress\tSize\tData Name\n100\t1\tA\n",
    "[unit info]\nData Name\tvalue\tunit\tSign Type\tOffset\nA\tinvalid\traw\tsigned\t0\n"
    "[control table]\nAddress\tSize\tData Name\n100\t1\tA\n",
    std::string(type_info) + table_header + "invalid\t1\tA\n",
    std::string(type_info) + table_header + "100\tinvalid\tA\n"));
}  // namespace

TEST_F(DhiContract, ModelFolderWithoutLeadingSlashIsAppendedVerbatimAndModelListOpenExits)
{
  info.hardware_parameters["dynamixel_model_folder"] = "param/dxl_model";
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  EXPECT_EXIT(
    initialize_in_exit_test(), ::testing::ExitedWithCode(255),
    "dynamixel_hardware_interfaceparam/dxl_model/dynamixel[.]model");
}
}  // namespace dhi_test
