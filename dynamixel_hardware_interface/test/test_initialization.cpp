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

#include <sys/inotify.h>
#include <poll.h>
#include <unistd.h>

#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "dhi_contract.hpp"

namespace dhi_test
{

TEST_F(DhiContract, PublishedPluginWithNoDevicesInitializesAndCyclesWithoutBusTraffic)
{
  ASSERT_TRUE(plugin);
  bus.run({}, [&] {
      ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
      EXPECT_TRUE(plugin->export_state_interfaces().empty());
      EXPECT_TRUE(plugin->export_command_interfaces().empty());
      const rclcpp_lifecycle::State previous_state{};
      ASSERT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);
      EXPECT_EQ(read(), return_type::OK);
      EXPECT_EQ(write(), return_type::OK);
      EXPECT_EQ(plugin->on_deactivate(previous_state), CallbackReturn::SUCCESS);
    });
}

class MissingHardwareParameter : public DhiContract,
  public ::testing::WithParamInterface<const char *> {};

TEST_P(MissingHardwareParameter, OmittingOneRequiredParameterReturnsError)
{
  ASSERT_EQ(info.hardware_parameters.erase(GetParam()), 1u);
  EXPECT_EQ(initialize(), CallbackReturn::ERROR);
}

INSTANTIATE_TEST_SUITE_P(
  HardwareConfiguration, MissingHardwareParameter,
  ::testing::Values(
    "number_of_joints", "number_of_transmissions", "port_name", "baud_rate",
    "dynamixel_model_folder"));

class InvalidCount : public DhiContract, public ::testing::WithParamInterface<const char *> {};

TEST_P(InvalidCount, NonNumericCountPropagatesInvalidArgument)
{
  info.hardware_parameters[GetParam()] = "many";
  EXPECT_THROW(initialize(), std::invalid_argument);
}

INSTANTIATE_TEST_SUITE_P(
  HardwareConfiguration, InvalidCount,
  ::testing::Values("number_of_joints", "number_of_transmissions"));

class InvalidMatrix : public DhiContract,
  public ::testing::WithParamInterface<std::tuple<const char *, const char *>> {};

TEST_P(InvalidMatrix, WrongElementCountOrNonNumericValueReturnsErrorBeforeOpeningPort)
{
  info.hardware_parameters["number_of_joints"] = "1";
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.joints = {component("joint", {"position"})};
  info.gpios = {device(component("axis", {}), "virtual_dxl", 1, 1, 1)};
  info.hardware_parameters[std::get<0>(GetParam())] = std::get<1>(GetParam());

  // An idle wire alone cannot distinguish an unopened port from a port opened without a ping.
  const int monitor = inotify_init1(IN_CLOEXEC);
  ASSERT_GE(monitor, 0);
  EXPECT_GE(inotify_add_watch(monitor, bus.path().c_str(), IN_OPEN), 0);
  EXPECT_EQ(initialize(), CallbackReturn::ERROR);
  pollfd event{monitor, POLLIN, 0};
  EXPECT_EQ(poll(&event, 1, 0), 0);
  close(monitor);
}

INSTANTIATE_TEST_SUITE_P(
  HardwareConfiguration, InvalidMatrix,
  ::testing::Combine(
    ::testing::Values("transmission_to_joint_matrix", "joint_to_transmission_matrix"),
    ::testing::Values("1,2", "invalid")));

TEST_F(DhiContract, GpioWithoutAnIdTerminatesInitializationWithExitCode255)
{
  auto gpio = component("axis", {});
  gpio.parameters["type"] = "dxl";
  info.gpios = {gpio};
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  EXPECT_EXIT(
    initialize_in_exit_test(), ::testing::ExitedWithCode(255), "ID is not found");
}

TEST_F(DhiContract, GpioWithoutATypeTerminatesInitializationWithExitCode255)
{
  auto gpio = component("axis", {});
  gpio.parameters["ID"] = "1";
  info.gpios = {gpio};
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  EXPECT_EXIT(
    initialize_in_exit_test(), ::testing::ExitedWithCode(255), "type is not found");
}

TEST_F(DhiContract, GpioWithAnUnknownTypeTerminatesInitializationWithExitCode255)
{
  info.gpios = {device(component("axis", {}), "unrecognized", 1, 1, 1)};
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  EXPECT_EXIT(
    initialize_in_exit_test(), ::testing::ExitedWithCode(255), "Invalid DXL / Sensor type");
}

TEST_F(DhiContract, UnlistedVirtualModelWithNoControlItemsStillInitializes)
{
  info.gpios = {device(component("sensor", {}), "virtual_sensor", 1, 1, 65535)};
  bus.run({}, [&] {EXPECT_EQ(initialize(), CallbackReturn::SUCCESS);});
}

TEST_F(DhiContract, RequestingAControlItemOnAnUnlistedVirtualModelReturnsInitializationError)
{
  info.gpios = {device(component("sensor", {"A"}), "virtual_sensor", 1, 1, 65535)};
  bus.run({}, [&] {EXPECT_EQ(initialize(), CallbackReturn::ERROR);});
}

TEST_F(DhiContract, UnknownJointStateInterfaceReturnsInitializationError)
{
  info.hardware_parameters["number_of_joints"] = "1";
  info.joints = {component("joint", {"temperature"}, {"position"})};
  EXPECT_EQ(initialize(), CallbackReturn::ERROR);
}

TEST_F(DhiContract, StateOnlyJointInterfaceUsedAsACommandReturnsInitializationError)
{
  info.hardware_parameters["number_of_joints"] = "1";
  info.joints = {component("joint", {"position"}, {"torque_enable"})};
  EXPECT_EQ(initialize(), CallbackReturn::ERROR);
}

TEST_F(DhiContract, UnopenablePortReturnsInitializationError)
{
  info.hardware_parameters["port_name"] = bus.path() + "/missing";
  EXPECT_EQ(initialize(), CallbackReturn::ERROR);
}

TEST_F(DhiContract, UnansweredPhysicalDevicePingsReturnInitializationErrorAfterTenAttempts)
{
  info.gpios = {device(component("axis", {}), "dxl", 1, 1, 1)};
  info.hardware_parameters["number_of_transmissions"] = "1";
  bus.run(std::vector<Exchange>(10, {1, {1}, {}}), [&] {
      EXPECT_EQ(initialize(), CallbackReturn::ERROR);
    });
}

TEST_F(DhiContract, ReadingARegisterWithDifferentPhysicalAndCommunicationIdsFailsInitialization)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.gpios = {device(component("axis", {"A"}), "dxl", 7, 2, 1)};
  // Discovery and the firmware read succeed on ID 2. Model 1 defines register A.
  bus.run({{2, {1}, {0x55, 0, 1, 0, 1}}, {2, {2, 6, 0, 1, 0}, {0x55, 0, 1}}}, [&] {
      EXPECT_EQ(initialize(), CallbackReturn::ERROR);
    });
}

std::vector<Exchange> xm430Discovery(uint8_t torque)
{
  return {
    {1, {1}, {0x55, 0, 0xfc, 3, 1}},  // XM430-W350, model 1020.
    {1, {2, 6, 0, 1, 0}, {0x55, 0, 1}},
    {1, {2, 64, 0, 1, 0}, {0x55, 0, torque}}
  };
}

class Xm430Initialization : public DhiContract
{
protected:
  void SetUp() override
  {
    DhiContract::SetUp();
    info.hardware_parameters["dynamixel_model_folder"] = "/param/dxl_model";
    info.hardware_parameters["number_of_transmissions"] = "1";
    auto axis = component("axis", {});
    axis.parameters = {{"type", "dxl"}, {"ID", "1"}};
    info.gpios = {axis};
  }
};

TEST_F(Xm430Initialization, TorqueAlreadyOnWithDefaultSettingsReturnsErrorWithoutWritingTorque)
{
  bus.run(xm430Discovery(1), [&] {EXPECT_EQ(initialize(), CallbackReturn::ERROR);});
}

TEST_F(Xm430Initialization, CapitalizedTrueWithTorqueAlreadyOnReturnsErrorWithoutWritingTorque)
{
  info.hardware_parameters["disable_torque_at_init"] = "True";
  bus.run(xm430Discovery(1), [&] {EXPECT_EQ(initialize(), CallbackReturn::ERROR);});
}

TEST_F(Xm430Initialization, LowercaseTrueWithTorqueAlreadyOnWritesTorqueOffAndSucceeds)
{
  info.hardware_parameters["disable_torque_at_init"] = "true";
  auto script = xm430Discovery(1);
  script.push_back({1, {3, 64, 0, 0}, {0x55, 0}});
  bus.run(script, [&] {EXPECT_EQ(initialize(), CallbackReturn::SUCCESS);});
}

TEST_F(Xm430Initialization, ModeIsWrittenBeforeLimitAndLimitBeforeOrdinaryRegister)
{
  info.gpios.front().parameters.insert({
      {"LED", "1"}, {"Current Limit", "300"}, {"Operating Mode", "5"}});
  auto script = xm430Discovery(0);
  script.push_back({1, {3, 11, 0, 5}, {0x55, 0}});
  script.push_back({1, {3, 38, 0, 0x2c, 1}, {0x55, 0}});
  script.push_back({1, {3, 65, 0, 1}, {0x55, 0}});
  bus.run(script, [&] {EXPECT_EQ(initialize(), CallbackReturn::SUCCESS);});
}

template<typename Interface>
std::vector<std::string> names(const std::vector<Interface> & interfaces)
{
  std::vector<std::string> result;
  for (const auto & item : interfaces) {
    result.push_back(item.get_name());
  }
  return result;
}

TEST_F(DhiContract, ExportsTransmissionJointSensorAndControllerInterfacesInTheirDeclaredOrder)
{
  info.hardware_parameters["number_of_joints"] = "1";
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.gpios = {
    device(component("controller", {"B", "A"}, {"A", "B"}), "controller", 2, 2, 1),
    device(component("axis", {"A", "B"}, {"B", "A"}), "virtual_dxl", 1, 1, 1),
    device(component("sensor", {"B", "A"}), "virtual_sensor", 3, 3, 1)};
  info.sensors = {component("sensor", {"B", "A"})};
  info.joints = {component("joint",
      {"torque_enable", "velocity", "effort", "hardware_state", "acceleration", "position"},
      {"effort", "acceleration", "position", "velocity"})};
  bus.run({
      {2, {1}, {0x55, 0, 1, 0, 1}},
      {2, {2, 6, 0, 1, 0}, {0x55, 0, 0}}}, [&] {
      ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
    });

  EXPECT_EQ(
    names(plugin->export_state_interfaces()), (std::vector<std::string>{
      "axis/A", "axis/B", "joint/torque_enable", "joint/velocity", "joint/effort",
      "joint/hardware_state", "joint/acceleration", "joint/position", "sensor/B", "sensor/A",
      "controller/B", "controller/A"}));
  EXPECT_EQ(
    names(plugin->export_command_interfaces()), (std::vector<std::string>{
      "axis/B", "axis/A", "joint/effort", "joint/acceleration", "joint/position", "joint/velocity",
      "controller/A", "controller/B"}));
}

TEST_F(DhiContract, MatchingSensorAndGpioItemsPublishTheirRespectiveSamples)
{
  info.gpios = {device(component("sensor", {"A", "B"}), "virtual_sensor", 1, 1, 1)};
  info.sensors = {component("sensor", {"A", "B"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 100, 0, 2, 0}, {0x55, 0, 1, 41, 73}}}, [&] {
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("sensor/A"), 41);
  EXPECT_EQ(state("sensor/B"), 73);
}

ComponentInfo positionAxis(int id)
{
  return device(component("axis" + std::to_string(id), {"Present Position"}, {"Goal Position"}),
    "virtual_dxl", id, id, 1);
}

TEST_F(DhiContract, OmittedRectangularMatricesMapTheSharedDiagonalAndZeroTheExtraTransmission)
{
  info.hardware_parameters["number_of_transmissions"] = "2";
  info.hardware_parameters["number_of_joints"] = "1";
  info.gpios = {positionAxis(1), positionAxis(2)};
  info.joints = {component("joint", {"position"}, {"position"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 102, 0, 1, 0, 2, 102, 0, 1, 0},
      fast_status({{1, 3}, {2, 8}})}}, [&] {EXPECT_EQ(read(), return_type::OK);});
  EXPECT_EQ(state("axis2/Present Position"), 16);
  EXPECT_EQ(state("joint/position"), 6);
  command("joint/position", 18);
  bus.run({{254, {0x93, 1, 103, 0, 1, 0, 9, 2, 103, 0, 1, 0, 0}, {}}}, [&] {
      EXPECT_EQ(write(), return_type::OK);
    });
}

TEST_F(DhiContract, EffortUsesPresentCurrentEvenWhenPresentLoadIsDeclaredFirst)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["number_of_joints"] = "1";
  info.gpios = {device(component("axis", {"Present Load", "Present Current"}),
      "virtual_dxl", 1, 1, 1)};
  info.joints = {component("joint", {"effort"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 104, 0, 2, 0}, {0x55, 0, 1, 13, 31}}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("axis/Present Load"), 13);
  EXPECT_EQ(state("joint/effort"), 31);
}

TEST_F(DhiContract, EffortUsesPresentLoadWhenPresentCurrentIsAbsent)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["number_of_joints"] = "1";
  info.gpios = {device(component("axis", {"Present Load"}), "virtual_dxl", 1, 1, 1)};
  info.joints = {component("joint", {"effort"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({{254, {0x9a, 1, 104, 0, 1, 0}, {0x55, 0, 1, 17}}}, [&] {
      EXPECT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(state("joint/effort"), 17);
}

TEST_F(Xm430Initialization, AccelerationOnlyJointCommandWritesRaw2048ToGoalPosition)
{
  info.hardware_parameters["number_of_joints"] = "1";
  info.joints = {component("joint", {"acceleration"}, {"acceleration"})};
  info.gpios.front().command_interfaces =
    component("axis", {}, {"Goal Position"}).command_interfaces;
  auto script = xm430Discovery(0);
  for (uint8_t i = 0; i < 4; ++i) {
    script.push_back({1, {3, static_cast<uint8_t>(168 + 2 * i), 0,
          static_cast<uint8_t>(116 + i), 0}, {0x55, 0}});
  }
  bus.run(script, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  command("joint/acceleration", 31);
  bus.run({{254, {0x83, 224, 0, 4, 0, 1, 0, 8, 0, 0}, {}}}, [&] {
      EXPECT_EQ(write(), return_type::OK);
    });
}

TEST_F(DhiContract, ActivationCopiesEachJointsPositionAndPreservesItsVelocityAndEffortCommands)
{
  info.hardware_parameters["number_of_transmissions"] = "2";
  info.hardware_parameters["number_of_joints"] = "2";
  info.gpios = {positionAxis(1), positionAxis(2)};
  info.joints = {
    component("left", {"position", "velocity", "effort"}, {"effort", "position", "velocity"}),
    component("right", {"velocity", "effort", "position"}, {"position", "velocity", "effort"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  command("left/position", 200);
  command("right/position", 300);
  command("left/velocity", 7);
  command("right/velocity", 9);
  command("left/effort", 21);
  command("right/effort", 42);

  bus.run({
      {254, {0x9a, 1, 102, 0, 1, 0, 2, 102, 0, 1, 0}, fast_status({{1, 5}, {2, 11}})},
      {254, {0x93, 1, 103, 0, 1, 0, 5, 2, 103, 0, 1, 0, 11}, {}}}, [&] {
      EXPECT_EQ(plugin->on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    });
  std::map<std::string, double> commands;
  for (const auto & item : plugin->export_command_interfaces()) {
    commands.emplace(item.get_name(), item.get_optional().value());
  }
  EXPECT_EQ(commands.at("left/position"), 10);  // Two radians per count.
  EXPECT_EQ(commands.at("right/position"), 22);
  EXPECT_EQ(commands.at("left/velocity"), 7);
  EXPECT_EQ(commands.at("right/velocity"), 9);
  EXPECT_EQ(commands.at("left/effort"), 21);
  EXPECT_EQ(commands.at("right/effort"), 42);
}

}  // namespace dhi_test
