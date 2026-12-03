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

#ifndef DHI_CONTRACT_HPP_
#define DHI_CONTRACT_HPP_

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "dynamixel_interfaces/msg/dynamixel_state.hpp"
#include "dynamixel_interfaces/srv/reboot_dxl.hpp"
#include "dynamixel_interfaces/srv/set_data_to_dxl.hpp"
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "serial_peer.hpp"
#include "tx_failure.hpp"

namespace dhi_test
{
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;
using hardware_interface::CallbackReturn;
using hardware_interface::ComponentInfo;
using hardware_interface::return_type;
using SetData = dynamixel_interfaces::srv::SetDataToDxl;
using Reboot = dynamixel_interfaces::srv::RebootDxl;
using State = dynamixel_interfaces::msg::DynamixelState;

inline ComponentInfo component(
  const std::string & name, const std::vector<std::string> & states,
  const std::vector<std::string> & commands = {})
{
  ComponentInfo info{};
  info.name = name;
  for (const auto & state : states) {
    hardware_interface::InterfaceInfo item{};
    item.name = state;
    info.state_interfaces.push_back(item);
  }
  for (const auto & command : commands) {
    hardware_interface::InterfaceInfo item{};
    item.name = command;
    info.command_interfaces.push_back(item);
  }
  return info;
}

inline ComponentInfo device(ComponentInfo info, const char * type, int id, int parent, int model)
{
  info.parameters = {{"type", type}, {"ID", std::to_string(id)},
    {"comm_id", std::to_string(parent)}, {"model_num", std::to_string(model)}};
  return info;
}

class DhiContract : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    auto ns = "__ns:=/dhi_test_" + std::to_string(getpid());
    const char * args[] = {"dhi_contract", "--ros-args", "-r", ns.c_str()};
    rclcpp::init(4, args);
  }

  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    auto share = ament_index_cpp::get_package_share_directory("dynamixel_hardware_interface");
    auto models = std::filesystem::relative(std::filesystem::absolute("models"), share);
    info.name = "contract";
    info.hardware_parameters = {{"port_name", bus.path()}, {"baud_rate", "57600"},
      {"number_of_transmissions", "0"}, {"number_of_joints", "0"},
      {"dynamixel_model_folder", "/" + models.string()}};
    plugin = loader.createSharedInstance("dynamixel_hardware_interface/DynamixelHardware");
  }

  CallbackReturn initialize()
  {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = info;
    return plugin->on_init(params);
  }

  void initialize_in_exit_test()
  {
    // Each threadsafe death test re-execs in a fresh child. std::exit skips
    // fixture teardown, so release its nodes before the ROS static destructors.
    static DhiContract & child = *this;
    ASSERT_EQ(std::atexit([] {
        child.observer.reset();
        child.plugin.reset();
        rclcpp::shutdown();
        }), 0);
    initialize();
  }

  return_type read(std::chrono::milliseconds period = 100ms)
  {
    return plugin->read(rclcpp::Time(0), rclcpp::Duration(period));
  }

  return_type write(std::chrono::milliseconds period = 100ms)
  {
    return plugin->write(rclcpp::Time(0), rclcpp::Duration(period));
  }

  double state(const std::string & name)
  {
    for (const auto & item : plugin->export_state_interfaces()) {
      if (item.get_name() == name) {
        return item.get_optional().value();
      }
    }
    throw std::runtime_error("Missing state interface: " + name);
  }

  void command(const std::string & name, double value)
  {
    for (auto & item : plugin->export_command_interfaces()) {
      if (item.get_name() == name) {
        ASSERT_TRUE(item.set_value(value));
        return;
      }
    }
    FAIL() << "Missing command interface: " << name;
  }

  template<typename Service>
  typename Service::Response::SharedPtr request(
    const std::string & name, typename Service::Request::SharedPtr message)
  {
    auto client = observer->create_client<Service>(name);
    if (!client->wait_for_service(3s)) {
      throw std::runtime_error("Missing service: " + name);
    }
    auto future = client->async_send_request(message);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);
    auto deadline = std::chrono::steady_clock::now() + 6s;
    do {
      if (read() != return_type::OK) {
        throw std::runtime_error("DHI read failed while processing " + name);
      }
      if (executor.spin_until_future_complete(future, 20ms) == rclcpp::FutureReturnCode::SUCCESS) {
        return future.get();
      }
    } while (std::chrono::steady_clock::now() < deadline);
    throw std::runtime_error("No response from " + name);
  }

  dhi_test::SerialPeer bus;
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader{
    "hardware_interface", "hardware_interface::SystemInterface"};
  std::shared_ptr<hardware_interface::SystemInterface> plugin;
  hardware_interface::HardwareInfo info{};
  rclcpp::Node::SharedPtr observer = std::make_shared<rclcpp::Node>("contract_client");
};

class Xm430Activation : public DhiContract
{
protected:
  void SetUp() override
  {
    DhiContract::SetUp();
    info.hardware_parameters["dynamixel_model_folder"] = "/param/dxl_model";
    info.hardware_parameters["number_of_joints"] = "1";
    info.hardware_parameters["number_of_transmissions"] = "1";
    auto axis = component("axis", {"Present Position"}, {"Goal Position"});
    axis.parameters = {{"type", "dxl"}, {"ID", "1"}};
    info.gpios = {axis};
    info.joints = {component("joint", {"position"}, {"position"})};

    std::vector<Exchange> setup{
      {1, {1}, {0x55, 0, 0xfc, 3, 1}},  // XM430-W350, model 1020
      {1, {2, 6, 0, 1, 0}, {0x55, 0, 1}},
      {1, {2, 64, 0, 1, 0}, {0x55, 0, 0}}};
    for (uint8_t i = 0; i < 4; ++i) {
      setup.push_back({1, {3, static_cast<uint8_t>(66 + 2 * i), 2,
            static_cast<uint8_t>(132 + i), 0}, {0x55, 0}});
    }
    for (uint8_t i = 0; i < 4; ++i) {
      setup.push_back({1, {3, static_cast<uint8_t>(168 + 2 * i), 0,
            static_cast<uint8_t>(116 + i), 0}, {0x55, 0}});
    }
    bus.run(setup, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  }

  const rclcpp_lifecycle::State previous_state{};
  const Exchange position{254, {0x8a, 122, 2, 4, 0, 1}, {0x55, 0, 1, 0, 9, 0, 0}};
  const Exchange goal{254, {0x83, 224, 0, 4, 0, 1, 0, 9, 0, 0}, {}};
  const Exchange enable{1, {3, 64, 0, 1}, {0x55, 0}};
  const Exchange disable{1, {3, 64, 0, 0}, {0x55, 0}};
};

}  // namespace dhi_test

#endif  // DHI_CONTRACT_HPP_
