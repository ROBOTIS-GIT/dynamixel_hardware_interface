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
namespace
{
// Physical XM430 and a virtual RH-P12 share a bus destination. The two torque
// registers are distinct, so the peer can observe exactly which axis was changed.
class PhysicalAndVirtualTorque : public DhiContract
{
protected:
  void initialize_pair(bool enable_virtual = true)
  {
    info.hardware_parameters["dynamixel_model_folder"] = "/param/dxl_model";
    info.hardware_parameters["number_of_transmissions"] = "2";
    auto physical = component("physical", {});
    physical.parameters = {{"type", "dxl"}, {"ID", "1"}};
    auto child = device(component("child", {}), "virtual_dxl", 7, 1, 231);
    if (!enable_virtual) {
      child.parameters["Torque Enable"] = "0";
    }
    info.gpios = {physical, child};
    bus.run({
          {1, {1}, {0x55, 0, 0xfc, 3, 1}},
          {1, {2, 6, 0, 1, 0}, {0x55, 0, 0}},
          {1, {2, 64, 0, 1, 0}, {0x55, 0, 0}},
          {1, {2, 200, 0, 1, 0}, {0x55, 0, 0}}
      }, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  }

  const rclcpp_lifecycle::State previous{};
  const Exchange physical_on{1, {3, 64, 0, 1}, {0x55, 0}};
  const Exchange physical_off{1, {3, 64, 0, 0}, {0x55, 0}};
  const Exchange virtual_on{1, {3, 200, 0, 1}, {0x55, 0}};
  const Exchange virtual_off{1, {3, 200, 0, 0}, {0x55, 0}};
};

TEST_F(PhysicalAndVirtualTorque, ExcludingVirtualAxisEnablesOnlyPhysicalTorque)
{
  initialize_pair(false);
  bus.run({physical_on}, [&] {EXPECT_EQ(plugin->on_activate(previous), CallbackReturn::SUCCESS);});
  bus.run({physical_off}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous), CallbackReturn::SUCCESS);
    });
}

TEST_F(PhysicalAndVirtualTorque, DeactivationDisablesBothPhysicalAndVirtualTorque)
{
  initialize_pair();
  bus.run({physical_on, virtual_on}, [&] {
      EXPECT_EQ(plugin->on_activate(previous), CallbackReturn::SUCCESS);
    });
  bus.run({physical_off, virtual_off}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous), CallbackReturn::SUCCESS);
    });
}

TEST_F(PhysicalAndVirtualTorque, FailedTorqueDisableStillReturnsSuccessAndRetriesOnDestruction)
{
  initialize_pair();
  bus.run({physical_on, virtual_on}, [&] {
      ASSERT_EQ(plugin->on_activate(previous), CallbackReturn::SUCCESS);
    });
  bus.run({{1, physical_off.request, {0x55, 1}}, virtual_off}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous), CallbackReturn::SUCCESS);
    });
  bus.run({physical_off}, [&] {plugin.reset();});
}

TEST_F(PhysicalAndVirtualTorque, DestroyingActivePluginDisablesBothAxes)
{
  initialize_pair();
  bus.run({physical_on, virtual_on}, [&] {
      ASSERT_EQ(plugin->on_activate(previous), CallbackReturn::SUCCESS);
    });
  bus.run({physical_off, virtual_off}, [&] {plugin.reset();});
}
}  // namespace

TEST_F(DhiContract, ActivationReadTimeoutReturnsErrorWithoutSendingAGoalOrEnablingTorque)
{
  info.hardware_parameters["error_timeout_ms"] = "1";
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["dynamixel_model_folder"] = "/param/dxl_model";
  info.gpios = {device(component("axis", {"Present Position"}, {"Goal Position"}),
      "virtual_dxl", 1, 1, 1020)};
  std::vector<Exchange> setup{{1, {2, 64, 0, 1, 0}, {0x55, 0, 0}}};
  for (uint8_t i = 0; i < 4; ++i) {
    setup.push_back({1, {3, static_cast<uint8_t>(66 + 2 * i), 2, static_cast<uint8_t>(132 + i), 0},
        {0x55, 0}});
  }
  for (uint8_t i = 0; i < 4; ++i) {
    setup.push_back({1, {3, static_cast<uint8_t>(168 + 2 * i), 0, static_cast<uint8_t>(116 + i), 0},
        {0x55, 0}});
  }
  bus.run(setup, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  const rclcpp_lifecycle::State previous{};
  bus.run({{254, {0x8a, 122, 2, 4, 0, 1}, {}}}, [&] {
      EXPECT_EQ(plugin->on_activate(previous), CallbackReturn::ERROR);
    });
}

TEST_F(Xm430Activation, FailedReadBelowTimeoutPreservesTheLastPublishedJointPosition)
{
  bus.run({position}, [&] {ASSERT_EQ(read(10ms), return_type::OK);});
  const double last_position = state("joint/position");
  ASSERT_GT(last_position, 0.0);
  bus.run({{position.id, position.request, {}}}, [&] {
      EXPECT_EQ(read(10ms), return_type::OK);
    });
  EXPECT_DOUBLE_EQ(state("joint/position"), last_position);
}

TEST_F(Xm430Activation, FailedCyclicTransmissionInHealthyStateStillReturnsOk)
{
  command("joint/position", 0.0);
  const auto zero_goal = packet(254, {0x83, 224, 0, 4, 0, 1, 0, 8, 0, 0});
  TxFailure fault(bus.path(), zero_goal);
  bus.run({}, [&] {EXPECT_EQ(write(), return_type::OK);});
  EXPECT_TRUE(fault.triggered());
}

TEST_F(DhiContract, RepeatedHardwareErrorsUpdateStateAndContinueWritesPastTimeout)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["number_of_joints"] = "1";
  info.hardware_parameters["error_timeout_ms"] = "30";
  info.gpios = {device(component("axis", {"Hardware Error Status"}, {"B"}),
      "virtual_dxl", 1, 1, 1)};
  info.joints = {component("joint", {"hardware_state"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  command("axis/B", 17);
  for (uint8_t error : {4, 32, 4, 32}) {
    bus.run({{254, {0x9a, 1, 38, 0, 1, 0}, {0x55, 0, 1, error}},
        {254, {0x93, 1, 101, 0, 1, 0, 17}, {}}}, [&] {
        EXPECT_EQ(read(10ms), return_type::OK);
        EXPECT_EQ(state("axis/Hardware Error Status"), error);
        EXPECT_EQ(state("joint/hardware_state"), State::COMM_STATE_DXL_HARDWARE_ERROR);
        EXPECT_EQ(write(10ms), return_type::OK);
      });
  }
}
}  // namespace dhi_test
