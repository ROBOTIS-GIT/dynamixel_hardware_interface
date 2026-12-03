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

#include <cstdint>
#include <string>
#include <vector>

#include "dhi_contract.hpp"

namespace dhi_test
{
namespace
{
constexpr uint16_t kXm430 = 1020;
constexpr uint16_t kXl330 = 1190;
constexpr uint16_t kPh54 = 2020;

uint8_t low_byte(uint16_t word) {return static_cast<uint8_t>(word);}
uint8_t high_byte(uint16_t word) {return static_cast<uint8_t>(word >> 8);}

// Each indirect-address register stores the address of one byte of the item.
void map_register(
  std::vector<Exchange> & script, uint8_t id, uint16_t slot, uint16_t address, uint8_t width)
{
  for (uint8_t i = 0; i < width; ++i) {
    script.push_back({id,
        {3, low_byte(slot), high_byte(slot), low_byte(address), high_byte(address)}, {0x55, 0}});
    slot += 2;
    ++address;
  }
}

class ModelProtocol : public DhiContract
{
protected:
  void SetUp() override
  {
    DhiContract::SetUp();
    info.hardware_parameters["dynamixel_model_folder"] = "/param/dxl_model";
  }

  // Controllers expose their register interfaces directly to ros2_control.
  void add_controller(uint8_t id, uint16_t model, ComponentInfo registers)
  {
    registers.parameters = {{"type", "controller"}, {"ID", std::to_string(id)}};
    info.gpios.push_back(registers);
    setup.push_back({id, {1}, {0x55, 0, low_byte(model), high_byte(model), 1}});
    setup.push_back({id, {2, 6, 0, 1, 0}, {0x55, 0, 1}});
  }

  void initialize_from_script()
  {
    bus.run(setup, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  }

  std::vector<Exchange> setup;
};

TEST_F(ModelProtocol, VirtualXl330SkipsFirmwareDiscoveryAndReadsFromTheBaseModelWindow)
{
  info.gpios = {device(component("sensor", {"Present Temperature"}), "virtual_sensor", 4, 4,
      kXl330)};
  info.sensors = {component("sensor", {"Present Temperature"})};
  // A virtual device programs its mapping without a ping or firmware read.
  map_register(setup, 4, 180, 146, 1);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  // Base indirect data starts at 230, the firmware-52 variant starts at 214.
  bus.run({{254, {0x8a, 230, 0, 1, 0, 4}, {0x55, 0, 4, 31}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("sensor/Present Temperature"), 31);
}

TEST_F(ModelProtocol, Xm430CenterCountReadsAsZeroRadiansAndZeroRadiansWritesTheCenterCount)
{
  add_controller(1, kXm430, component("axis", {"Present Position"}, {"Goal Position"}));
  map_register(setup, 1, 578, 132, 4);
  map_register(setup, 1, 168, 116, 4);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  bus.run({{254, {0x8a, 122, 2, 4, 0, 1}, {0x55, 0, 1, 0, 12, 0, 0}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_NEAR(state("axis/Present Position"), 1.57079632679, 1e-10);
  bus.run({{254, {0x8a, 122, 2, 4, 0, 1}, {0x55, 0, 1, 0, 8, 0, 0}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_NEAR(state("axis/Present Position"), 0.0, 1e-10);
  command("axis/Goal Position", 0.0);
  bus.run({{254, {0x83, 224, 0, 4, 0, 1, 0, 8, 0, 0}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

TEST_F(ModelProtocol, SignedXm430CurrentBecomesJointEffortAndTenthsOfAVoltBecomeVolts)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["number_of_joints"] = "1";
  info.joints = {component("joint", {"effort"})};
  auto axis = component("axis", {"Present Current", "Present Input Voltage"});
  axis.parameters = {{"type", "dxl"}, {"ID", "1"}};
  info.gpios = {axis};
  setup = {{1, {1}, {0x55, 0, low_byte(kXm430), high_byte(kXm430), 1}},
    {1, {2, 6, 0, 1, 0}, {0x55, 0, 1}}, {1, {2, 64, 0, 1, 0}, {0x55, 0, 0}}};
  map_register(setup, 1, 578, 126, 2);
  map_register(setup, 1, 582, 144, 2);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  bus.run({{254, {0x8a, 122, 2, 4, 0, 1}, {0x55, 0, 1, 0xff, 0xff, 120, 0}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("axis/Present Current"), -1.0);
  EXPECT_EQ(state("joint/effort"), -1.0);
  EXPECT_EQ(state("axis/Present Input Voltage"), 12.0);
}

TEST_F(ModelProtocol, UnitOverrideAppliesScaleAndOffsetOnReadAndInvertsBothOnWrite)
{
  add_controller(1, kXm430, component("axis", {"Present Position"}, {"Goal Position"}));
  info.gpios.front().parameters["[unit info]"] =
    "Present Position,0.5,rad,signed,-2;Goal Position,0.5,rad,signed,-2";
  map_register(setup, 1, 578, 132, 4);
  map_register(setup, 1, 168, 116, 4);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  bus.run({{254, {0x8a, 122, 2, 4, 0, 1}, {0x55, 0, 1, 11, 0, 0, 0}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("axis/Present Position"), 3.5);
  command("axis/Goal Position", 7.0);
  bus.run({{254, {0x83, 224, 0, 4, 0, 1, 18, 0, 0, 0}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

TEST_F(ModelProtocol, FourByteCyclicRegisterIsReadAndWrittenLeastSignificantByteFirst)
{
  add_controller(1, kXm430, component("axis", {"Profile Velocity"}, {"Profile Velocity"}));
  map_register(setup, 1, 578, 112, 4);
  map_register(setup, 1, 168, 112, 4);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  bus.run({{254, {0x8a, 122, 2, 4, 0, 1}, {0x55, 0, 1, 0x78, 0x56, 0x34, 0x12}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("axis/Profile Velocity"), 0x12345678);
  command("axis/Profile Velocity", 0x12345678);
  bus.run({{254, {0x83, 224, 0, 4, 0, 1, 0x78, 0x56, 0x34, 0x12}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

TEST_F(ModelProtocol, SameVirtualIdOnTwoParentsMapsEachCommandToItsOwnSyncTableAddress)
{
  info.hardware_parameters["number_of_transmissions"] = "2";
  info.hardware_parameters["number_of_joints"] = "2";
  for (uint8_t id : {1, 2}) {
    auto name = "finger" + std::to_string(id);
    info.gpios.push_back(device(component("hand" + std::to_string(id), {}),
      "virtual_sensor", id, id, 260));  // HX5-D20-RR
    info.gpios.push_back(device(component(name, {}, {"Goal Current"}),
      "virtual_dxl", 7, id, id == 1 ? 6001 : 6006));
    info.joints.push_back(component(name + "_joint", {}, {"effort"}));
  }
  // Both hands use indirect register 452. Their child models put Goal Current
  // in SyncTable 1 at 1150 and SyncTable 2 at 1348, respectively.
  map_register(setup, 1, 452, 1150, 2);
  map_register(setup, 2, 452, 1348, 2);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  command("finger1_joint/effort", 23.0);
  command("finger2_joint/effort", 46.0);
  bus.run({{254, {0x83, 31, 3, 2, 0, 1, 23, 0, 2, 46, 0}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

class PairedReadWrite : public ModelProtocol, public ::testing::WithParamInterface<uint16_t> {};

TEST_P(PairedReadWrite, MatchingIndirectWindowsUseSyncAndDifferentWindowsUseBulk)
{
  const bool same_model = GetParam() == kXm430;
  add_controller(1, kXm430, component("first", {"Present Temperature"}, {"LED"}));
  add_controller(2, GetParam(), component("second", {"Present Temperature"}, {"LED"}));
  map_register(setup, 1, 578, 146, 1);
  map_register(setup, 2, same_model ? 578 : 180, 146, 1);
  map_register(setup, 1, 168, 65, 1);
  map_register(setup, 2, 168, 65, 1);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  const Bytes query = same_model ? Bytes{0x8a, 122, 2, 1, 0, 1, 2} :
    Bytes{0x9a, 1, 122, 2, 1, 0, 2, 230, 0, 1, 0};
  bus.run({{254, query, fast_status({{1, 23}, {2, 41}})}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("first/Present Temperature"), 23);
  EXPECT_EQ(state("second/Present Temperature"), 41);
  command("first/LED", 0);
  command("second/LED", 1);
  bus.run({{254, {0x83, 224, 0, 1, 0, 1, 0, 2, 1}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

INSTANTIATE_TEST_SUITE_P(
  ModelPair, PairedReadWrite, ::testing::Values(kXm430, kXl330),
  [](const auto & p) {return p.param == kXm430 ? "XmAndXm" : "XmAndXl";});

TEST_F(ModelProtocol, DifferentIndirectWriteAddressesUseBulkWriteEvenForEqualWidthCommands)
{
  add_controller(1, kXm430, component("first", {}, {"LED"}));
  add_controller(2, kPh54, component("second", {}, {"LED Red"}));
  map_register(setup, 1, 168, 65, 1);
  map_register(setup, 2, 168, 513, 1);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  command("first/LED", 1);
  command("second/LED Red", 27);
  bus.run({{254, {0x93, 1, 224, 0, 1, 0, 1, 2, 122, 2, 1, 0, 27}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

TEST_F(ModelProtocol, DifferentItemWidthsUseBulkReadEvenWithTheSameIndirectDataAddress)
{
  add_controller(1, kXm430, component("first", {"Present Temperature"}));
  add_controller(2, kXm430, component("second", {"Present Input Voltage"}));
  map_register(setup, 1, 578, 146, 1);
  map_register(setup, 2, 578, 144, 2);
  ASSERT_NO_FATAL_FAILURE(initialize_from_script());
  // The first device's CRC covers the final length and the first device's byte.
  auto first_crc = crc16({0xff, 0xff, 0xfd, 0, 254, 12, 0, 0x55, 0, 1, 29});
  bus.run({{254, {0x9a, 1, 122, 2, 1, 0, 2, 122, 2, 2, 0},
      {0x55, 0, 1, 29, low_byte(first_crc), high_byte(first_crc), 0, 2, 120, 0}}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("first/Present Temperature"), 29);
  EXPECT_EQ(state("second/Present Input Voltage"), 12);
}

TEST_F(DhiContract, NoncontiguousDirectWriteRegistersCauseInitializationToFail)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  // A occupies address 100 and Goal Position occupies 103.
  info.gpios = {device(component("axis", {}, {"A", "Goal Position"}), "virtual_dxl", 1, 1, 1)};
  EXPECT_EQ(initialize(), CallbackReturn::ERROR);
}

TEST_F(DhiContract, SameVirtualGoalUsesParentUnitsOnDirectWriteAndChildUnitsOnIndirectWrite)
{
  info.hardware_parameters["number_of_transmissions"] = "2";
  info.hardware_parameters["number_of_joints"] = "2";
  for (int parent : {1, 2}) {
    const auto suffix = std::to_string(parent);
    info.gpios.push_back(device(component("parent" + suffix, {}), "virtual_sensor",
      parent, parent, parent));
    info.gpios.push_back(device(component("child" + suffix, {}, {"Goal Position"}),
      "virtual_dxl", 7, parent, 3));
    info.joints.push_back(component("joint" + suffix, {}, {"position"}));
  }
  // Only the indirect parent maps its data window (80) to Goal Position (103).
  bus.run({{2, {3, 70, 0, 103, 0}, {0x55, 0}}}, [&] {
      ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
    });
  command("joint1/position", 60);
  command("joint2/position", 60);
  // Both parents specify 2 radians/count, both children specify 10 radians/count.
  bus.run({{254, {0x93, 1, 103, 0, 1, 0, 30, 2, 80, 0, 1, 0, 6}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

TEST_F(DhiContract, MixedGpiosReadControllersThenAxesThenSensorsAndWriteAxesBeforeControllers)
{
  info.hardware_parameters["number_of_transmissions"] = "2";
  info.gpios = {
    device(component("probe", {"B"}), "virtual_sensor", 3, 3, 1),
    device(component("sensor", {"A"}), "sensor", 1, 1, 1),
    device(component("virtual_axis", {"B"}, {"A"}), "virtual_dxl", 4, 4, 1),
    device(component("controller", {"A"}, {"B"}), "controller", 5, 5, 1),
    device(component("axis", {"A"}, {"B"}), "dxl", 2, 2, 1)};
  info.sensors = {component("probe", {"B"}), component("sensor", {"A"})};
  std::vector<Exchange> setup;
  for (uint8_t id : {1, 5, 2}) {
    setup.push_back({id, {1}, {0x55, 0, 1, 0, 1}});
    setup.push_back({id, {2, 6, 0, 1, 0}, {0x55, 0, 1}});
  }
  bus.run(setup, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  // Declarations are interleaved. Within each role the bus retains declaration order.
  bus.run({{254, {0x9a, 5, 100, 0, 1, 0, 4, 101, 0, 1, 0, 2, 100, 0, 1, 0,
        3, 101, 0, 1, 0, 1, 100, 0, 1, 0},
      fast_status({{5, 55}, {4, 44}, {2, 22}, {3, 33}, {1, 11}})}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("controller/A"), 55);
  EXPECT_EQ(state("virtual_axis/B"), 44);
  EXPECT_EQ(state("axis/A"), 22);
  EXPECT_EQ(state("probe/B"), 33);
  EXPECT_EQ(state("sensor/A"), 11);
  command("virtual_axis/A", 14);
  command("axis/B", 12);
  command("controller/B", 15);
  bus.run({{254, {0x93, 4, 100, 0, 1, 0, 14, 2, 101, 0, 1, 0, 12, 5, 101, 0, 1, 0, 15}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

class FastReadStartup : public DhiContract, public ::testing::WithParamInterface<bool>
{
protected:
  void SetUp() override
  {
    DhiContract::SetUp();
    const bool indirect = GetParam();
    info.hardware_parameters["error_timeout_ms"] = "5000";
    info.gpios = {device(component("sensor", {"A"}), "virtual_sensor", 1, 1, indirect ? 2 : 1)};
    info.sensors = {component("sensor", {"A"})};
    std::vector<Exchange> setup;
    if (indirect) {
      map_register(setup, 1, 40, 100, 1);
      fast = {0x8a, 60, 0, 1, 0, 1};
      normal = {0x82, 60, 0, 1, 0, 1};
    } else {
      fast = {0x9a, 1, 100, 0, 1, 0};
      normal = {0x92, 1, 100, 0, 1, 0};
    }
    bus.run(setup, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  }

  void fail_ten_fast_reads()
  {
    auto invalid_crc = packet(254, {0x55, 0, 1, 99});
    invalid_crc.back() ^= 1;
    size_t attempts = 0;
    bus.serve([&](const Bytes & frame) {
        EXPECT_EQ(frame, packet(254, fast));
        ++attempts;
        return invalid_crc;
      }, [&] {
        for (int i = 0; i < 10; ++i) {
          EXPECT_EQ(read(), return_type::OK);
        }
      });
    EXPECT_EQ(attempts, 10u);
  }

  Bytes fast;
  Bytes normal;
};

TEST_P(FastReadStartup, TenFailuresBeforeAnySuccessSwitchTheNextRequestToNormalRead)
{
  fail_ten_fast_reads();
  size_t requests = 0;
  // A normal group read returns a separate status frame addressed from device 1.
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, packet(254, normal));
      ++requests;
      return packet(1, {0x55, 0, 37});
    }, [&] {EXPECT_EQ(read(), return_type::OK);});
  EXPECT_EQ(requests, 1u);
  EXPECT_EQ(state("sensor/A"), 37);
}

TEST_P(FastReadStartup, OneSuccessKeepsFastReadAfterTenFailedRequests)
{
  bus.run({{254, fast, {0x55, 0, 1, 15}}}, [&] {EXPECT_EQ(read(), return_type::OK);});
  EXPECT_EQ(state("sensor/A"), 15);
  fail_ten_fast_reads();
  EXPECT_EQ(state("sensor/A"), 15);
  bus.run({{254, fast, {0x55, 0, 1, 37}}}, [&] {EXPECT_EQ(read(), return_type::OK);});
  EXPECT_EQ(state("sensor/A"), 37);
}

TEST_F(DhiContract, OneSuccessBeforeRebootKeepsFastReadsThroughTenFailuresDuringRestart)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["error_timeout_ms"] = "5000";
  info.gpios = {device(component("axis", {"A"}), "dxl", 1, 1, 1)};
  bus.run({{1, {1}, {0x55, 0, 1, 0, 1}}, {1, {2, 6, 0, 1, 0}, {0x55, 0, 1}}},
    [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  const Bytes fast{0x9a, 1, 100, 0, 1, 0};
  bus.run({{254, fast, {0x55, 0, 1, 15}}}, [&] {ASSERT_EQ(read(), return_type::OK);});
  EXPECT_EQ(state("axis/A"), 15);

  auto rejected = packet(254, {0x55, 0, 1, 99});
  rejected.back() ^= 1;
  bool rebooted = false;
  size_t failures = 0;
  size_t successes = 0;
  bus.serve([&](const Bytes & frame) {
      if (frame == packet(1, {8})) {
        EXPECT_FALSE(rebooted);
        rebooted = true;
        return packet(1, {0x55, 0});
      }
      EXPECT_EQ(frame, packet(254, fast));
      if (!rebooted) {return packet(254, {0x55, 0, 1, 15});}
      // Fail the first ten reads inside start(), before any post-reboot
      // success could independently lock the newly built handler to fast read.
      if (failures < 10) {
        ++failures;
        return rejected;
      }
      ++successes;
      // Let an unexpected normal read finish promptly after the opcode assertion.
      if (frame == packet(254, {0x92, 1, 100, 0, 1, 0})) {
        return packet(1, {0x55, 0, 37});
      }
      return packet(254, {0x55, 0, 1, 37});
    }, [&] {
      EXPECT_TRUE(request<Reboot>("dynamixel_hardware_interface/reboot_dxl",
        std::make_shared<Reboot::Request>())->result);
    });
  EXPECT_TRUE(rebooted);
  EXPECT_EQ(failures, 10u);
  EXPECT_GE(successes, 1u);
  bus.run({{254, fast, {0x55, 0, 1, 43}}}, [&] {EXPECT_EQ(read(), return_type::OK);});
  EXPECT_EQ(state("axis/A"), 43);
}

INSTANTIATE_TEST_SUITE_P(
  ReadInstruction, FastReadStartup, ::testing::Bool(),
  [](const ::testing::TestParamInfo<bool> & p) {return p.param ? "Sync" : "Bulk";});

}  // namespace
}  // namespace dhi_test
