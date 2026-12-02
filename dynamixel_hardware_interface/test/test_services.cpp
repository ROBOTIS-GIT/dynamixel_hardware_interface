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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "dhi_contract.hpp"
#include "dynamixel_interfaces/srv/get_data_from_dxl.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace dhi_test
{
namespace
{
using GetData = dynamixel_interfaces::srv::GetDataFromDxl;
using SetTorque = std_srvs::srv::SetBool;

const char kGet[] = "dynamixel_hardware_interface/get_dxl_data";
const char kSet[] = "dynamixel_hardware_interface/set_dxl_data";
const char kTorque[] = "dynamixel_hardware_interface/set_dxl_torque";
const char kReboot[] = "dynamixel_hardware_interface/reboot_dxl";

SetData::Request::SharedPtr set_item(uint8_t id, const std::string & item, uint32_t value)
{
  auto req = std::make_shared<SetData::Request>();
  req->id = id;
  req->item_name = item;
  req->item_data = value;
  return req;
}

GetData::Request::SharedPtr get_item(uint8_t id, const std::string & item)
{
  auto req = std::make_shared<GetData::Request>();
  req->id = id;
  req->item_name = item;
  req->timeout_sec = 0.025;
  return req;
}

class DxlServices : public DhiContract
{
protected:
  // With no cyclic register mappings, every packet belongs to the action under test.
  void initialize_xm430(bool add_excluded_axis = false)
  {
    info.hardware_parameters["dynamixel_model_folder"] = "/param/dxl_model";
    const int count = add_excluded_axis ? 2 : 1;
    info.hardware_parameters["number_of_transmissions"] = std::to_string(count);
    std::vector<Exchange> setup;
    for (uint8_t id = 1; id <= count; ++id) {
      auto axis = device(component("axis" + std::to_string(id), {}), "dxl", id, id, 1020);
      if (id == 2) {
        axis.parameters["Torque Enable"] = "0";
      }
      info.gpios.push_back(axis);
      setup.insert(setup.end(), {
            {id, {1}, {0x55, 0, 0xfc, 3, 1}},
            {id, {2, 6, 0, 1, 0}, {0x55, 0, 1}},
            {id, {2, 64, 0, 1, 0}, {0x55, 0, 0}}});
    }
    bus.run(setup, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  }

  void expect_torque_response(
    bool value, const std::string & message, const std::string & service = kTorque)
  {
    auto req = std::make_shared<SetTorque::Request>();
    req->data = value;
    auto reply = request<SetTorque>(service, req);
    EXPECT_TRUE(reply->success);
    EXPECT_EQ(reply->message, message);
  }

  const rclcpp_lifecycle::State previous_state{};
  const Exchange enable{1, {3, 64, 0, 1}, {0x55, 0}};
  const Exchange disable{1, {3, 64, 0, 0}, {0x55, 0}};
};

TEST_F(DxlServices, UnknownControlItemMakesBothGetAndSetFailWithoutBusTraffic)
{
  initialize_xm430();
  bus.run({}, [&] {
      EXPECT_FALSE(request<GetData>(kGet, get_item(1, "No Such Item"))->result);
      EXPECT_FALSE(request<SetData>(kSet, set_item(1, "No Such Item", 7))->result);
      EXPECT_EQ(write(), return_type::OK);
    });
}

TEST_F(DxlServices, VirtualIdWithoutItsOwnPhysicalIdCannotGetOrSetItsRegisteredItem)
{
  info.hardware_parameters["get_dynamixel_data_srv_name"] = "read_register";
  info.gpios = {device(component("child", {}), "virtual_sensor", 7, 1, 3)};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  bus.run({}, [&] {
      EXPECT_FALSE(request<GetData>("read_register", get_item(7, "A"))->result);
      EXPECT_FALSE(request<SetData>(kSet, set_item(7, "A", 10))->result);
      EXPECT_EQ(write(), return_type::OK);
    });
}

TEST_F(DxlServices, SettingXm430GoalPositionDefersFourByteWriteAt116UntilWrite)
{
  initialize_xm430();
  bus.run({}, [&] {
      EXPECT_TRUE(request<SetData>(kSet, set_item(1, "Goal Position", 0x12345678))->result);
    });
  bus.run({{1, {3, 116, 0, 0x78, 0x56, 0x34, 0x12}, {0x55, 0}}}, [&] {
      EXPECT_EQ(write(), return_type::OK);
      EXPECT_EQ(write(), return_type::OK);
    });
}

TEST_F(DxlServices, QueuedOrdinaryWriteWithTorqueOnDisablesTorqueBeforeWriting)
{
  initialize_xm430();
  bus.run({enable}, [&] {
      ASSERT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);
    });
  bus.run({}, [&] {
      ASSERT_TRUE(request<SetData>(kSet, set_item(1, "LED", 1))->result);
    });
  bus.run({disable, {1, {3, 65, 0, 1}, {0x55, 0}}}, [&] {
      EXPECT_EQ(write(), return_type::OK);
    });
}

TEST_F(DxlServices, GetTimesOutThenAnIdenticalGetReturnsTheEarlierBufferedValue)
{
  initialize_xm430();
  auto req = get_item(1, "Present Position");
  const auto query = packet(1, {2, 132, 0, 4, 0});
  unsigned int samples = 0;
  // Every later read returns a different value from the sample queued by the first request.
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, query);
      return packet(1, {0x55, 0, static_cast<uint8_t>(++samples == 1 ? 42 : 99), 0, 0, 0});
    }, [&] {
      EXPECT_FALSE(request<GetData>(kGet, req)->result);
      ASSERT_EQ(read(), return_type::OK);
      auto reply = request<GetData>(kGet, req);
      EXPECT_TRUE(reply->result);
      EXPECT_EQ(reply->item_data, 42u);
      ASSERT_EQ(read(), return_type::OK);
    });
  EXPECT_EQ(samples, 2u);
}

TEST_F(DxlServices, CommunicationErrorDefersPendingServiceUntilAReadSucceeds)
{
  info.gpios = {device(component("sensor", {"A"}), "virtual_sensor", 1, 1, 1)};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  auto client = observer->create_client<SetData>(kSet);
  ASSERT_TRUE(client->wait_for_service(3s));
  auto future = client->async_send_request(set_item(1, "B", 77));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  const Bytes query = packet(254, {0x9a, 1, 100, 0, 1, 0});
  const Bytes valid = packet(254, {0x55, 0, 1, 10});
  Bytes corrupt = valid;
  corrupt.back() ^= 1;
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, query);
      return corrupt;
    }, [&] {
      for (int cycle = 0; cycle < 2; ++cycle) {
        ASSERT_EQ(read(), return_type::OK);
        EXPECT_EQ(executor.spin_until_future_complete(future, 75ms),
          rclcpp::FutureReturnCode::TIMEOUT);
      }
    });
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, query);
      return valid;
    }, [&] {
      auto deadline = std::chrono::steady_clock::now() + 3s;
      do {
        ASSERT_EQ(read(), return_type::OK);
        if (executor.spin_until_future_complete(future, 20ms) ==
        rclcpp::FutureReturnCode::SUCCESS)
        {
          EXPECT_TRUE(future.get()->result);
          return;
        }
      } while (std::chrono::steady_clock::now() < deadline);
      FAIL() << "Service still pending after communication recovered";
    });
  bus.run({{1, {3, 101, 0, 77}, {0x55, 0}}}, [&] {EXPECT_EQ(write(), return_type::OK);});
}

TEST_F(DxlServices, EnableBeforeFirstWriteReportsAlreadyEnabledDespiteOffRegister)
{
  info.hardware_parameters["set_dxl_torque_srv_name"] = "axis_torque";
  initialize_xm430();
  bus.run({}, [&] {
      expect_torque_response(true, "Already enabled.", "axis_torque");
      EXPECT_EQ(write(), return_type::OK);
      expect_torque_response(false, "Already disabled.", "axis_torque");
    });
}

TEST_F(DxlServices, AcceptedTorqueRequestsChangeTheRegisterOnlyOnTheNextWrite)
{
  initialize_xm430();
  bus.run({}, [&] {
      ASSERT_EQ(write(), return_type::OK);
      expect_torque_response(true, "Success to write request.");
    });
  bus.run({enable}, [&] {EXPECT_EQ(write(), return_type::OK);});
  bus.run({}, [&] {
      expect_torque_response(true, "Already enabled.");
      expect_torque_response(false, "Success to write request.");
    });
  bus.run({disable}, [&] {EXPECT_EQ(write(), return_type::OK);});
  bus.run({}, [&] {expect_torque_response(false, "Already disabled.");});
}

TEST_F(DxlServices, ExcludedOffDeviceKeepsAggregateDisabledAfterIncludedDeviceEnables)
{
  initialize_xm430(true);
  bus.run({enable}, [&] {
      ASSERT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);
      ASSERT_EQ(write(), return_type::OK);
    });
  bus.run({}, [&] {
      expect_torque_response(false, "Already disabled.");
      for (int attempt = 0; attempt < 2; ++attempt) {
        expect_torque_response(true, "Success to write request.");
        ASSERT_EQ(write(), return_type::OK);
      }
    });
  bus.run({disable}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous_state), CallbackReturn::SUCCESS);
    });
}

TEST_F(DxlServices, SuccessfulTorqueEnableStillPublishesFalseForTheDevice)
{
  initialize_xm430();
  bus.run({enable}, [&] {
      ASSERT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);
      ASSERT_EQ(write(), return_type::OK);
    });
  // Subscribe after activation so no pre-enable sample can satisfy the assertion.
  State::SharedPtr observed;
  auto subscription = observer->create_subscription<State>(
    "dynamixel_hardware_interface/dxl_state", rclcpp::SystemDefaultsQoS(),
    [&](State::SharedPtr msg) {observed = msg;});
  bus.run({}, [&] {
      auto deadline = std::chrono::steady_clock::now() + 3s;
      while (!observed && std::chrono::steady_clock::now() < deadline) {
        ASSERT_EQ(read(), return_type::OK);
        rclcpp::spin_some(observer);
      }
    });
  bus.run({disable}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous_state), CallbackReturn::SUCCESS);
    });
  ASSERT_NE(observed, nullptr);
  EXPECT_EQ(observed->comm_state, 0);
  EXPECT_EQ(observed->dxl_hw_state, (std::vector<int32_t>{0}));
  EXPECT_EQ(observed->id, (std::vector<int32_t>{1}));
  EXPECT_EQ(observed->torque_state, (std::vector<bool>{false}));
}

TEST_F(DxlServices, DistinctIdsPublishTheirOwnHardwareErrorsAndCommStateMinusSixteen)
{
  info.hardware_parameters["number_of_transmissions"] = "2";
  for (uint8_t id : {1, 2}) {
    info.gpios.push_back(device(component("axis" + std::to_string(id), {"Hardware Error Status"}),
      "virtual_dxl", id, id, 1));
  }
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  State::SharedPtr observed;
  auto subscription = observer->create_subscription<State>(
    "dynamixel_hardware_interface/dxl_state", rclcpp::SystemDefaultsQoS(),
    [&](State::SharedPtr msg) {observed = msg;});
  const Bytes query = packet(254, {0x9a, 1, 38, 0, 1, 0, 2, 38, 0, 1, 0});
  const Bytes response = packet(254, fast_status({{1, 4}, {2, 32}}));
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, query);
      return response;
    }, [&] {
      auto deadline = std::chrono::steady_clock::now() + 3s;
      while (!observed && std::chrono::steady_clock::now() < deadline) {
        ASSERT_EQ(read(), return_type::OK);
        rclcpp::spin_some(observer);
      }
    });
  ASSERT_NE(observed, nullptr);
  EXPECT_EQ(observed->id, (std::vector<int32_t>{1, 2}));
  EXPECT_EQ(observed->dxl_hw_state, (std::vector<int32_t>{4, 32}));
  EXPECT_EQ(observed->comm_state, -16);
}

TEST_F(DxlServices, ErrorCodeAloneReportsMinusSixteenWhileDeviceHardwareBitsStayZero)
{
  info.hardware_parameters["number_of_transmissions"] = "1";
  info.hardware_parameters["number_of_joints"] = "1";
  info.gpios = {device(component("axis", {"Error Code"}), "virtual_dxl", 1, 1, 1)};
  info.joints = {component("joint", {"hardware_state"})};
  ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);
  State::SharedPtr observed;
  auto subscription = observer->create_subscription<State>(
    "dynamixel_hardware_interface/dxl_state", rclcpp::SystemDefaultsQoS(),
    [&](State::SharedPtr msg) {observed = msg;});
  const Bytes query = packet(254, {0x9a, 1, 107, 0, 1, 0});
  const Bytes response = packet(254, {0x55, 0, 1, 5});
  bus.serve([&](const Bytes & frame) {
      EXPECT_EQ(frame, query);
      return response;
    }, [&] {
      const auto deadline = std::chrono::steady_clock::now() + 3s;
      while (!observed && std::chrono::steady_clock::now() < deadline) {
        ASSERT_EQ(read(), return_type::OK);
        rclcpp::spin_some(observer);
      }
    });
  ASSERT_NE(observed, nullptr);
  EXPECT_EQ(state("axis/Error Code"), 5);
  EXPECT_EQ(state("joint/hardware_state"), -16);
  EXPECT_EQ(observed->comm_state, -16);
  EXPECT_EQ(observed->id, (std::vector<int32_t>{1}));
  EXPECT_EQ(observed->dxl_hw_state, (std::vector<int32_t>{0}));
}

TEST_F(DxlServices, RebootRequestAddressesEveryPhysicalMotorByCommIdAndSkipsVirtualDevices)
{
  info.hardware_parameters["reboot_dxl_srv_name"] = "restart_axes";
  info.hardware_parameters["number_of_transmissions"] = "3";
  info.gpios = {
    device(component("first", {}), "dxl", 7, 2, 1),
    device(component("child", {}), "virtual_dxl", 9, 2, 1),
    device(component("second", {}), "dxl", 8, 4, 1)};
  std::vector<Exchange> setup;
  for (uint8_t comm_id : {2, 4}) {
    setup.push_back({comm_id, {1}, {0x55, 0, 1, 0, 1}});
    setup.push_back({comm_id, {2, 6, 0, 1, 0}, {0x55, 0, 1}});
  }
  bus.run(setup, [&] {ASSERT_EQ(initialize(), CallbackReturn::SUCCESS);});
  bus.run({{2, {8}, {0x55, 0}}, {4, {8}, {0x55, 0}}}, [&] {
      EXPECT_TRUE(request<Reboot>("restart_axes", std::make_shared<Reboot::Request>())->result);
    });
}

TEST_F(Xm430Activation, RebootRebuildsMappingsAndWritesTheNewPresentPositionBeforeEnablingTorque)
{
  bus.run({position, goal, enable}, [&] {
      ASSERT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);
    });
  const Exchange reboot{1, {8}, {0x55, 0}};
  std::vector<Exchange> restart{disable, reboot};
  for (uint8_t i = 0; i < 4; ++i) {
    restart.push_back({1, {3, static_cast<uint8_t>(66 + 2 * i), 2,
          static_cast<uint8_t>(132 + i), 0}, {0x55, 0}});
  }
  for (uint8_t i = 0; i < 4; ++i) {
    restart.push_back({1, {3, static_cast<uint8_t>(168 + 2 * i), 0,
          static_cast<uint8_t>(116 + i), 0}, {0x55, 0}});
  }
  restart.push_back({position.id, position.request, {0x55, 0, 1, 0, 10, 0, 0}});
  restart.push_back({goal.id, {0x83, 224, 0, 4, 0, 1, 0, 10, 0, 0}, {}});
  restart.push_back(enable);

  size_t next = 0;
  bus.serve([&](const Bytes & frame) -> Bytes {
      // Service discovery can require extra periodic reads on either side of the callback.
      if ((next == 0 || next == restart.size()) && frame == packet(position.id, position.request)) {
        return packet(position.id, position.response);
      }
      if (next >= restart.size()) {
        ADD_FAILURE() << "Unexpected packet after restart";
        return {};
      }
      const auto & step = restart[next++];
      EXPECT_EQ(frame, packet(step.id, step.request));
      return step.response.empty() ? Bytes{} : packet(step.id, step.response);
    }, [&] {EXPECT_TRUE(request<Reboot>(kReboot, std::make_shared<Reboot::Request>())->result);});
  EXPECT_EQ(next, restart.size());
  bus.run({disable}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous_state), CallbackReturn::SUCCESS);
    });
}

TEST_F(DxlServices, RepeatedRebootRejectionStillAttemptsToStartAndReturnsFalse)
{
  initialize_xm430();
  bus.run({enable}, [&] {ASSERT_EQ(plugin->on_activate(previous_state), CallbackReturn::SUCCESS);});
  std::vector<Bytes> observed;
  const auto reboot = packet(1, {8});
  bus.serve([&](const Bytes & frame) {
      observed.push_back(frame);
      return packet(1, {0x55, static_cast<uint8_t>(frame == reboot ? 1 : 0)});
    }, [&] {
      EXPECT_FALSE(request<Reboot>(kReboot, std::make_shared<Reboot::Request>())->result);
    });
  bus.run({disable}, [&] {
      EXPECT_EQ(plugin->on_deactivate(previous_state), CallbackReturn::SUCCESS);
    });
  ASSERT_GE(observed.size(), 4u);
  EXPECT_EQ(observed.front(), packet(disable.id, disable.request));
  EXPECT_TRUE(std::all_of(observed.begin() + 1, observed.end() - 1,
    [&](const Bytes & frame) {return frame == reboot;}));
  EXPECT_EQ(observed.back(), packet(enable.id, enable.request));
}

}  // namespace
}  // namespace dhi_test
