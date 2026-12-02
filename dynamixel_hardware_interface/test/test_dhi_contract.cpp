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

#include "dhi_contract.hpp"

namespace dhi_test
{
TEST_F(DhiContract, ReversingSensorInterfacesPublishesGpioValuesByIndex)
{
  info.gpios = {device(component("sensor", {"A", "B"}), "virtual_sensor", 1, 1, 1)};
  info.sensors = {component("sensor", {"B", "A"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 100, 0, 2, 0}, {0x55, 0, 1, 11, 22}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("sensor/B"), 11);
  EXPECT_EQ(state("sensor/A"), 22);
}

TEST_F(DhiContract, MatchingSensorBeyondGpioWidthThrowsOnRead)
{
  info.gpios = {device(component("sensor", {"A"}), "virtual_sensor", 1, 1, 1)};
  info.sensors = {component("sensor", {"B", "A"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 100, 0, 1, 0}, {0x55, 0, 1, 11}}}, [&] {
      EXPECT_THROW(read(), std::out_of_range);
    });
}

TEST_F(DhiContract, DescendingAdjacentAddressesSendDeclarationOrderFromLowestAddress)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.gpios = {device(component("axis", {}, {"B", "A"}), "virtual_dxl", 1, 1, 1)};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  command("axis/A", 0x11);
  command("axis/B", 0x22);
  bus.run({{254, {0x93, 1, 100, 0, 2, 0, 0x22, 0x11}, {}}}, [&] {
      EXPECT_EQ(write(), return_type::OK);
    });
}

TEST_F(DhiContract, DirectVirtualReadUsesParentScale)
{
  info.gpios = {device(component("parent", {}), "virtual_sensor", 1, 1, 1),
    device(component("child", {"Present Position"}), "virtual_sensor", 7, 1, 3)};
  info.sensors = {component("child", {"Present Position"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 102, 0, 1, 0}, {0x55, 0, 1, 7}}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("child/Present Position"), 14);
}

TEST_F(DhiContract, IndirectVirtualReadUsesChildScale)
{
  info.gpios = {device(component("parent", {}), "virtual_sensor", 1, 1, 2),
    device(component("child", {"Present Position"}), "virtual_sensor", 7, 1, 3)};
  info.sensors = {component("child", {"Present Position"})};
  bus.run({{1, {3, 40, 0, 102, 0}, {0x55, 0}}}, [&] {
      ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
    });
  bus.run({{254, {0x8a, 60, 0, 1, 0, 1}, {0x55, 0, 1, 7}}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("child/Present Position"), 70);
}

TEST_F(DhiContract, OmittingVirtualTransmissionCommIdThrowsDuringInitialization)
{
  auto axis = device(component("axis", {}), "virtual_dxl", 7, 1, 3);
  axis.parameters.erase("comm_id");
  info.gpios = {axis};
  info.hardware_parameters["number_of_transmissions"] = "1";
  EXPECT_THROW(initialize(), std::out_of_range);
}

TEST_F(DhiContract, MissingModelCatalogExitsWithCode255)
{
  info.hardware_parameters["dynamixel_model_folder"] += "/missing";
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  EXPECT_EXIT(
    initialize_in_exit_test(), ::testing::ExitedWithCode(255), "CANNOT FIND DXL MODEL LIST");
}

TEST_F(DhiContract, SecondQueuedWriteFailureReplaysFirstWriteOnNextCycle)
{
  info.gpios = {device(component("parent", {}), "virtual_sensor", 1, 1, 1)};
  info.hardware_parameters["set_dynamixel_data_srv_name"] = "custom_write";
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  auto msg = std::make_shared<SetData::Request>();
  msg->id = 1;
  msg->item_name = "A";
  msg->item_data = 11;
  ASSERT_TRUE(request<SetData>("custom_write", msg)->result);
  msg->item_name = "B";
  msg->item_data = 22;
  ASSERT_TRUE(request<SetData>("custom_write", msg)->result);
  const Exchange a{1, {3, 100, 0, 11}, {0x55, 0}};
  const Exchange b{1, {3, 101, 0, 22}, {0x55, 0}};
  bus.run({a, {b.id, b.request, {0x55, 1}}}, [&] {EXPECT_EQ(write(), return_type::OK);});
  bus.run({a, b}, [&] {EXPECT_EQ(write(), return_type::OK);});
}

TEST_F(DhiContract, MissingFinalNewlineOmitsOnlyTheLastControlItem)
{
  info.gpios = {device(component("sensor", {}), "virtual_sensor", 1, 1, 4)};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  auto msg = std::make_shared<SetData::Request>();
  msg->id = 1;
  msg->item_name = "A";
  EXPECT_TRUE(request<SetData>("dynamixel_hardware_interface/set_dxl_data", msg)->result);
  msg->item_name = "B";
  EXPECT_FALSE(request<SetData>("dynamixel_hardware_interface/set_dxl_data", msg)->result);
}

TEST_F(DhiContract, DuplicateVirtualIdsPublishLastErrorForBothParentsOnConfiguredTopic)
{
  info.hardware_parameters["number_of_transmissions"] = "2";
  info.hardware_parameters["dynamixel_state_pub_msg_name"] = "custom_states";
  for (int parent : {1, 2}) {
    auto name = std::to_string(parent);
    info.gpios.push_back(device(component("parent" + name, {}), "virtual_sensor", parent, parent,
        1));
    info.gpios.push_back(device(component("axis" + name, {"Hardware Error Status"}),
      "virtual_dxl", 7, parent, 3));
  }
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  State::SharedPtr received;
  auto subscription = observer->create_subscription<State>(
    "custom_states", rclcpp::SystemDefaultsQoS(), [&](State::SharedPtr msg) {received = msg;});
  // Fast Bulk status body: error, id, data, intermediate CRC, then the second device.
  const Bytes query = dhi_test::packet(254, {0x9a, 1, 38, 0, 1, 0, 2, 38, 0, 1, 0});
  Bytes status = dhi_test::packet(254, dhi_test::fast_status({{1, 4}, {2, 32}}));
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, query);
      return status;
    }, [&] {
      auto deadline = std::chrono::steady_clock::now() + 3s;
      while (!received && std::chrono::steady_clock::now() < deadline) {
        ASSERT_EQ(read(), return_type::OK);
        rclcpp::spin_some(observer);
      }
    });
  ASSERT_NE(received, nullptr);
  EXPECT_EQ(received->id, (std::vector<int32_t>{7, 7}));
  EXPECT_EQ(received->dxl_hw_state, (std::vector<int32_t>{32, 32}));
  EXPECT_EQ(received->comm_state, State::COMM_STATE_DXL_HARDWARE_ERROR);
  EXPECT_EQ(state("axis1/Hardware Error Status"), 4);
  EXPECT_EQ(state("axis2/Hardware Error Status"), 32);
}

TEST_F(DhiContract, FallingBackToNormalReadsPersistsAcrossReboot)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["error_timeout_ms"] = "5000";
  auto axis = component("axis", {"A"});
  axis.parameters = {{"type", "dxl"}, {"ID", "1"}};
  info.gpios = {axis};
  bus.run({
      {1, {1}, {0x55, 0, 1, 0, 1}},  // Ping returns model number 1.
      {1, {2, 6, 0, 1, 0}, {0x55, 0, 0}}
    }, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  const Bytes fast = {0x9a, 1, 100, 0, 1, 0};
  const Bytes normal = {0x92, 1, 100, 0, 1, 0};
  // An intentionally corrupt status CRC makes all ten failed attempts observable immediately.
  Bytes rejected = dhi_test::packet(254, {0x55, 0, 1, 42});
  rejected.back() ^= 1;
  size_t failures = 0;
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, dhi_test::packet(254, fast));
      ++failures;
      return rejected;
    }, [&] {
      for (int i = 0; i < 10; ++i) {
        ASSERT_EQ(read(), return_type::OK);
      }
    });
  ASSERT_EQ(failures, 10u);
  bool reboot_seen = false;
  size_t reads_after_reboot = 0;
  auto serve_normal = [&](const Bytes & frame) {
      if (frame == dhi_test::packet(1, {8})) {
        EXPECT_FALSE(reboot_seen);
        reboot_seen = true;
        return dhi_test::packet(1, {0x55, 0});
      }
      EXPECT_EQ(frame, dhi_test::packet(254, normal));
      if (reboot_seen) {++reads_after_reboot;}
      return dhi_test::packet(1, {0x55, 0, 42});
    };
  bus.serve(serve_normal, [&] {
      EXPECT_TRUE(request<Reboot>("dynamixel_hardware_interface/reboot_dxl",
        std::make_shared<Reboot::Request>())->result);
    });
  ASSERT_TRUE(reboot_seen);
  EXPECT_GE(reads_after_reboot, 1u);
  size_t before = reads_after_reboot;
  bus.serve(serve_normal, [&] {EXPECT_EQ(read(), return_type::OK);});
  EXPECT_EQ(reads_after_reboot, before + 1);
  EXPECT_EQ(state("axis/A"), 42);
}

TEST_F(DhiContract, SelectingOnePrismaticJointCalibratesOnlyThatJointInBothDirections)
{
  info.hardware_parameters.insert({
      {"use_revolute_to_prismatic_gripper", "1"}, {"revolute_to_prismatic_joint", "slide"},
      {"revolute_to_prismatic_dxl", "axis1"}, {"revolute_min", "10"}, {"revolute_max", "30"},
      {"prismatic_min", "100"}, {"prismatic_max", "160"}});
  info.hardware_parameters["number_of_transmissions"] = "2";
  info.hardware_parameters["number_of_joints"] = "2";
  for (int id : {1, 2}) {
    info.gpios.push_back(device(component("axis" + std::to_string(id),
      {"Present Position"}, {"Goal Position"}), "virtual_dxl", id, id, 1));
  }
  info.joints = {component("slide", {"position"}, {"position"}),
    component("hinge", {"position"}, {"position"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  // Direct model has two radians per count; second axis stays at raw 9 (18 radians).
  struct Sample {uint8_t raw; double displacement;};
  for (const auto & sample : std::vector<Sample>{{5, 100}, {7, 112}, {15, 160}}) {
    bus.run({{254, {0x9a, 1, 102, 0, 1, 0, 2, 102, 0, 1, 0},
        dhi_test::fast_status({{1, sample.raw}, {2, 9}})}}, [&] {
        ASSERT_EQ(read(), return_type::OK);
      });
    EXPECT_EQ(state("slide/position"), sample.displacement);
    EXPECT_EQ(state("hinge/position"), 18);
    command("slide/position", sample.displacement);
    command("hinge/position", 18);
    bus.run({{254, {0x93, 1, 103, 0, 1, 0, sample.raw, 2, 103, 0, 1, 0, 9}, {}}}, [&] {
        EXPECT_EQ(write(), return_type::OK);
      });
  }
}

TEST_F(Xm430Activation, FirstGoalTransmitFailureStillEnablesTorqueAndReturnsSuccess)
{
  {
    dhi_test::TxFailure failure(bus.path(), dhi_test::packet(goal.id, goal.request));
    bus.run({position, enable}, [&] {
        EXPECT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);
      });
    EXPECT_TRUE(failure.triggered());
  }
  bus.run({disable}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous_state), CallbackReturn::SUCCESS);
    });
}

TEST_F(Xm430Activation, TenTorqueEnableFailuresAfterFirstPositionWriteStillReturnSuccess)
{
  std::vector<Exchange> script{position, goal};
  script.insert(script.end(), 10, {enable.id, enable.request, {0x55, 1}});
  bus.run(script, [&] {EXPECT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);});
}

TEST_F(Xm430Activation, UnansweredTorqueEnableWritesSendFiftyRequestsAndActivationSucceeds)
{
  std::vector<Exchange> script{position, goal};
  script.insert(script.end(), 50, {enable.id, enable.request, {}});
  bus.run(script, [&] {EXPECT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);});
}

TEST_F(DhiContract, SettingVelocityAndEffortWritesTheVelocityCommandToGoalVelocity)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["number_of_joints"] = "1";
  info.gpios = {device(component("axis", {}, {"Goal Velocity"}), "virtual_dxl", 1, 1, 1)};
  info.joints = {component("joint", {}, {"velocity", "effort"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  command("joint/velocity", 7);
  command("joint/effort", 21);
  bus.run({{254, {0x93, 1, 106, 0, 1, 0, 7}, {}}}, [&] {EXPECT_EQ(write(), return_type::OK);});
}

class CommunicationTimeout : public DhiContract, public ::testing::WithParamInterface<int> {};

TEST_P(CommunicationTimeout, ReachingCommunicationTimeoutReturnsErrorForReadsAndSuppressedWrites)
{
  const auto period = std::chrono::milliseconds(GetParam());
  info.hardware_parameters["error_timeout_ms"] = std::to_string(3 * GetParam());
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.gpios = {device(component("axis", {"A"}, {"B"}), "virtual_dxl", 1, 1, 1)};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  command("axis/B", 77);
  const Bytes fast_read = {0x9a, 1, 100, 0, 1, 0};
  auto good_read = [&](uint8_t value) {
      bus.run({{254, fast_read, {0x55, 0, 1, value}}}, [&] {
          EXPECT_EQ(read(period), return_type::OK);
        });
      EXPECT_EQ(state("axis/A"), value);
      bus.run({{254, {0x93, 1, 101, 0, 1, 0, 77}, {}}}, [&] {
          EXPECT_EQ(write(period), return_type::OK);
        });
    };
  auto failed_cycle = [&](return_type expected) {
      size_t packets = 0;
      bus.serve([&](const Bytes & frame) {
          EXPECT_EQ(frame, dhi_test::packet(254, fast_read));
          ++packets;
          auto bad_crc = dhi_test::packet(254, {0x55, 0, 1, 99});
          bad_crc.back() ^= 1;
          return bad_crc;
        }, [&] {
          EXPECT_EQ(read(period), expected);
          EXPECT_EQ(write(period), expected);
        });
      EXPECT_EQ(packets, 1u);
    };
  good_read(11);
  failed_cycle(return_type::OK);
  failed_cycle(return_type::OK);
  EXPECT_EQ(state("axis/A"), 11);
  good_read(22);
  failed_cycle(return_type::OK);
  failed_cycle(return_type::OK);
  failed_cycle(return_type::ERROR);
  EXPECT_EQ(state("axis/A"), 22);
}

INSTANTIATE_TEST_SUITE_P(CycleInMilliseconds, CommunicationTimeout, ::testing::Values(10, 100));

class Xl330Firmware : public DhiContract, public ::testing::WithParamInterface<int> {};

TEST_P(Xl330Firmware, ReportedFirmwareSelectsMatchingIndirectTemperatureReadAddress)
{
  info.hardware_parameters["dynamixel_model_folder"] = "/param/dxl_model";
  auto thermometer = component("sensor", {"Present Temperature"});
  thermometer.parameters = {{"type", "sensor"}, {"ID", "1"}};
  info.gpios = {thermometer};
  info.sensors = {component("sensor", {"Present Temperature"})};
  const auto firmware = static_cast<uint8_t>(GetParam());
  bus.run({
      {1, {1}, {0x55, 0, 0xa6, 4, firmware}},  // XL330-M077, model 1190
      {1, {2, 6, 0, 1, 0}, {0x55, 0, firmware}},
      {1, {3, 180, 0, 146, 0}, {0x55, 0}}
    }, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  const uint8_t address = firmware == 52 ? 214 : 230;
  bus.run({{254, {0x8a, address, 0, 1, 0, 1}, {0x55, 0, 1, 27}}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("sensor/Present Temperature"), 27);
}

INSTANTIATE_TEST_SUITE_P(PhysicalDevice, Xl330Firmware, ::testing::Values(0, 51, 52, 53));

TEST_F(DhiContract, ThreeTransmissionsAndTwoJointsUseIndependentReadAndWriteMatrices)
{
  info.hardware_parameters["number_of_transmissions"] = "3";
  info.hardware_parameters["number_of_joints"] = "2";
  info.hardware_parameters["transmission_to_joint_matrix"] = "1,2,-1,0,-1,3";
  info.hardware_parameters["joint_to_transmission_matrix"] = "1,0,0,2,-1,1";
  for (int id : {1, 2, 3}) {
    auto axis = device(component("axis" + std::to_string(id), {"Present Position"},
        {"Goal Position"}), "virtual_dxl", id, id, 1);
    axis.parameters["[unit info]"] =
      "Present Position,1,rad,unsigned,0;Goal Position,1,rad,unsigned,0";
    info.gpios.push_back(axis);
  }
  info.joints = {component("first", {"position"}, {"position"}),
    component("second", {"position"}, {"position"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 102, 0, 1, 0, 2, 102, 0, 1, 0, 3, 102, 0, 1, 0},
      dhi_test::fast_status({{1, 2}, {2, 3}, {3, 4}})}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("first/position"), 4);
  EXPECT_EQ(state("second/position"), 9);
  command("first/position", 2);
  command("second/position", 3);
  bus.run({{254, {0x93, 1, 103, 0, 1, 0, 2, 2, 103, 0, 1, 0, 6, 3, 103, 0, 1, 0, 1}, {}}},
    [&] {EXPECT_EQ(write(), return_type::OK);});
}

}  // namespace dhi_test
