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

#include <unistd.h>
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include "dynamixel_hardware_interface/dynamixel/dynamixel_info.hpp"
#include "dynamixel_hardware_interface/dynamixel/register_conversion.hpp"

namespace fs = std::filesystem;
using dynamixel_hardware_interface::DynamixelInfo;

class ModelSources : public ::testing::Test
{
protected:
  fs::path root;
  void SetUp() override
  {
    char pattern[] = "/tmp/dhi-model-sources-XXXXXX";
    const auto directory = mkdtemp(pattern);
    ASSERT_NE(directory, nullptr);
    root = directory;
    fs::create_directories(root / "core");
    fs::create_directories(root / "project");
    write("core/dynamixel.model", "Number\tName\n1 shared.model\n");
    write("project/dynamixel.model", "Number\tName\n2 shared.model\n");
    model("core/shared.model", 10);
    model("project/shared.model", 20);
    model("project/shared_fw42.model", 42);
  }
  void TearDown() override {fs::remove_all(root);}
  void write(const std::string & path, const std::string & content)
  {
    std::ofstream(root / path) << content;
  }
  void model(const std::string & path, unsigned address)
  {
    write(path, "[control table]\nAddress\tSize\tName\n" +
      std::to_string(address) + "\t2\tPresent Position\n");
  }
  void sources(DynamixelInfo & info)
  {
    info.SetDxlModelFolderPath((root / "core").c_str());
    info.AddDxlModelFolderPath((root / "project").string());
  }
  struct Model
  {
    uint16_t number{0};
    uint8_t firmware{0};
  };

  void expectAddress(DynamixelInfo & info, Model model, uint16_t expected)
  {
    info.ReadDxlModelFile(1, 1, model.number, model.firmware);
    uint16_t address = 0;
    uint8_t size = 0;
    ASSERT_TRUE(info.GetDxlControlItem(1, 1, "Present Position", address, size));
    EXPECT_EQ(address, expected);
    EXPECT_EQ(size, 2);
  }
};

TEST_F(ModelSources, KeepsDirectoryWithEachModelAndFirmwareVariant)
{
  DynamixelInfo info;
  sources(info);
  info.AddDxlModelFolderPath((root / "project" / ".").string());
  info.InitDxlModelInfo();
  expectAddress(info, {1}, 10);
  expectAddress(info, {2}, 20);
  expectAddress(info, {2, 42}, 42);
  expectAddress(info, {2, 43}, 20);
}

TEST_F(ModelSources, ExactFirmwareTakesPrecedenceOnlyForThatVersion)
{
  model("project/shared_exact_fw45.model", 95);
  DynamixelInfo info;
  sources(info);
  info.InitDxlModelInfo();
  expectAddress(info, {2, 45}, 95);
  expectAddress(info, {2, 42}, 42);
  expectAddress(info, {2, 46}, 20);
  expectAddress(info, {2, 0}, 20);
  expectAddress(info, {1, 45}, 10);
}

TEST_F(ModelSources, KeepsAliasesThatShareAnAddress)
{
  write(
    "project/shared.model",
    "[control table]\nAddress\tSize\tName\n"
    "20\t2\tPresent Position\n20\t2\tposition\n");
  DynamixelInfo info;
  sources(info);
  info.InitDxlModelInfo();
  expectAddress(info, {2}, 20);
  uint16_t address = 0;
  uint8_t size = 0;
  ASSERT_TRUE(info.GetDxlControlItem(1, 1, "position", address, size));
  EXPECT_EQ(address, 20);
  EXPECT_EQ(size, 2);
}

TEST_F(ModelSources, CollisionRejectsWholeReloadAndPreservesPreviousIndex)
{
  DynamixelInfo info;
  sources(info);
  info.InitDxlModelInfo();
  write("project/dynamixel.model", "Number Name\n1 shared.model\n");
  EXPECT_THROW(info.InitDxlModelInfo(), std::runtime_error);
  expectAddress(info, {2}, 20);
}

TEST_F(ModelSources, AcceptsLegacyProjectHeader)
{
  DynamixelInfo info;
  sources(info);
  write("project/dynamixel.model", "Model Number\tModel File\n2 shared.model\n");
  info.InitDxlModelInfo();
  expectAddress(info, {1}, 10);
  expectAddress(info, {2}, 20);
  expectAddress(info, {2, 42}, 42);
}

TEST_F(ModelSources, RejectsUnrecognizedHeader)
{
  DynamixelInfo info;
  sources(info);
  for (const auto * heading : {"Number Invalid", "Model Number Invalid File"}) {
    write("project/dynamixel.model", std::string(heading) + "\n2 shared.model\n");
    EXPECT_THROW(info.InitDxlModelInfo(), std::runtime_error) << heading;
  }
}

TEST_F(ModelSources, RejectsMissingMalformedAndUnsafeEntries)
{
  DynamixelInfo info;
  sources(info);
  for (const auto * entry : {"2 missing.model", "65536 shared.model", "2a shared.model",
      "2 ../shared.model", "2 /shared.model", "2 shared.model unexpected"})
  {
    write("project/dynamixel.model", std::string("Number Name\n") + entry + "\n");
    EXPECT_THROW(info.InitDxlModelInfo(), std::exception) << entry;
  }
}

TEST_F(ModelSources, ResetRemovesPreviousProjectAndAcceptsFinalLineWithoutNewline)
{
  DynamixelInfo info;
  sources(info);
  info.InitDxlModelInfo();
  write("core/dynamixel.model", "Number Name\n\n# Core model\n1 shared.model");
  info.SetDxlModelFolderPath((root / "core").c_str());
  info.InitDxlModelInfo();
  expectAddress(info, {1}, 10);
  EXPECT_EQ(info.GetModelName(2), "unknown");
}

TEST(RegisterConversion, PreservesWidthSignAndOffset)
{
  using dynamixel_hardware_interface::detail::RegisterConversion;
  DynamixelInfo info;
  const std::string name = "position";
  auto & device = info.dxl_info_by_comm_[1][2];
  device.unit_map[name] = 0.25;
  EXPECT_FALSE(RegisterConversion::resolve(info, 1, 2, name).has_unit);
  device.sign_type_map[name] = true;
  EXPECT_FALSE(RegisterConversion::resolve(info, 1, 2, name).has_offset);
  device.offset_map[name] = 0.5;
  const auto signed_field = RegisterConversion::resolve(info, 1, 2, name);
  ASSERT_TRUE(signed_field.has_unit);
  EXPECT_FALSE(RegisterConversion::resolve(info, 1, 1, name).has_unit);
  device.sign_type_map[name] = false;
  const auto unsigned_field = RegisterConversion::resolve(info, 1, 2, name);
  for (uint8_t width : {1, 2, 4}) {
    const uint32_t sign = uint32_t{1} << (8 * width - 1);
    const uint32_t mask = (sign - 1) | sign;
    EXPECT_DOUBLE_EQ(signed_field.decode(sign, {width}), -0.25 * sign + 0.5);
    EXPECT_DOUBLE_EQ(signed_field.decode(mask, {width}), 0.25);
    EXPECT_EQ(signed_field.encode(0.25, {width}), UINT32_MAX);
    EXPECT_DOUBLE_EQ(unsigned_field.decode(mask, {width}), mask * 0.25 + 0.5);
    EXPECT_EQ(unsigned_field.encode(mask * 0.25 + 0.5, {width}), mask);
  }
  EXPECT_THROW(signed_field.decode(0, {3}), std::runtime_error);
  EXPECT_THROW(unsigned_field.encode(0, {8}), std::runtime_error);
}

TEST(RegisterConversion, RebindsPerModelAndPreservesTruncation)
{
  using dynamixel_hardware_interface::detail::RegisterConversion;
  DynamixelInfo info;
  auto & device = info.dxl_info_by_comm_[1][1];
  device.unit_map["current"] = 0.1;
  device.sign_type_map["current"] = true;
  const auto field = RegisterConversion::resolve(info, 1, 1, "current");
  for (double value : {-0.3, 0.3, 0.499, -0.499, -0.001, 0.0}) {
    const auto raw = info.ConvertUnitToValue<int16_t>(1, 1, "current", value);
    EXPECT_EQ(field.encode(value, {2}), static_cast<uint32_t>(raw));
    EXPECT_DOUBLE_EQ(field.decode(static_cast<uint32_t>(raw), {2}),
      info.ConvertValueToUnit<int16_t>(1, 1, "current", raw));
  }
  device.unit_map["current"] = 0.5;
  EXPECT_EQ(RegisterConversion::resolve(info, 1, 1, "current").encode(1.0, {2}), 2u);
}
