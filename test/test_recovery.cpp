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

#include <gtest/gtest.h>
#include <pty.h>
#include <poll.h>
#include <unistd.h>
#include <atomic>
#include <array>
#include <thread>
#include <vector>
#include <algorithm>
#include <stdexcept>
#include <sstream>
#include <cstddef>
#include <future>
#include <new>
#include <mutex>
#include "allocation_counter.hpp"
#include "dynamixel_hardware_interface/dynamixel_hardware_interface.hpp"
#include "hardware_interface/hardware_component.hpp"
#include "hardware_interface/loaned_command_interface.hpp"

using dynamixel_hardware_interface::test::allocation_count;
using dynamixel_hardware_interface::test::count_allocations;

namespace dhi = dynamixel_hardware_interface;
using Callback = hardware_interface::CallbackReturn;

const std::vector<std::string> kModelDirectories{TEST_MODEL_DIRECTORY, TEST_PTY_MODELS};

class MotorEmulator
{
public:
  std::atomic<bool> alert{false}, absent{false}, torque_stuck_on{false};
  std::atomic<unsigned> reboots{0}, torque_on{0}, packets{0};
  std::atomic<unsigned> torque_off{0}, torque_reads{0};
  std::atomic<bool> drop_next_on_ack{false};
  std::atomic<uint32_t> position{2048};
  std::atomic<uint16_t> model_override{0};
  std::atomic<int> drop_address{-1};
  std::atomic<bool> neutral_before_on{true};
  std::atomic<bool> startup_before_on{false}, torque_enabled{false};
  std::atomic<bool> support_optimized{true};
  std::atomic<unsigned> optimized_writes{0};
  std::atomic<unsigned> optimized_read_requests{0};
  std::vector<uint8_t> lastOptimizedCommand()
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    return optimized_command_;
  }
  std::atomic<bool> corrupt_optimized{false}, drop_optimized{false};
  std::atomic<bool> drop_next_read{false}, drop_next_reply{false}, corrupt_next_reply{false};
  std::atomic<uint8_t> slot_error{0};
  std::atomic<bool> repeated_command_matches{true};
  std::atomic<unsigned> registrations{0};

  void emitPosition(uint32_t pos, bool bad_crc = false)
  {
    reply(254, slot_error, {1, static_cast<uint8_t>(pos), static_cast<uint8_t>(pos >> 8),
        static_cast<uint8_t>(pos >> 16), static_cast<uint8_t>(pos >> 24),
        static_cast<uint8_t>(alert ? 4 : 0)}, bad_crc);
  }

  char path[128]{};
  explicit MotorEmulator(bool joint_model = false)
  : joint_model_(joint_model)
  {
    if (openpty(&master_, &slave_, path, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    worker_ = std::thread([this]() {serve();});
  }
  void disconnect()
  {
    stop_ = true;
    if (worker_.joinable()) {worker_.join();}
    if (master_ >= 0) {
      close(master_);
      master_ = -1;
    }
  }
  ~MotorEmulator()
  {
    disconnect();
    close(slave_);
  }

private:
  int master_{-1}, slave_{-1};
  std::thread worker_;
  std::atomic<bool> stop_{false};
  const bool joint_model_;
  std::array<uint8_t, 1024> registers_{};
  std::mutex command_mutex_;
  std::vector<uint8_t> optimized_command_;
  static uint16_t crc(const std::vector<uint8_t> & bytes)
  {
    uint16_t value = 0;
    for (uint8_t b : bytes) {
      value ^= static_cast<uint16_t>(b) << 8;
      for (int i = 0; i < 8; ++i) {
        value = (value & 0x8000) ? (value << 1) ^ 0x8005 : value << 1;
      }
    }
    return value;
  }
  void reply(uint8_t id, uint8_t error, const std::vector<uint8_t> & data, bool bad_crc = false)
  {
    std::vector<uint8_t> bytes{255, 255, 253, 0, id,
      static_cast<uint8_t>(data.size() + 4), 0, 0x55, error};
    bytes.insert(bytes.end(), data.begin(), data.end());
    const auto checksum = crc(bytes) ^ (bad_crc ? 1u : 0u);
    bytes.push_back(checksum & 255);
    bytes.push_back(checksum >> 8);
    const auto written = ::write(master_, bytes.data(), bytes.size());
    if (written != static_cast<ssize_t>(bytes.size())) {stop_ = true;}
  }
  void serve()
  {
    std::vector<uint8_t> buffer;
    while (!stop_) {
      pollfd fd{master_, POLLIN, 0};
      if (poll(&fd, 1, 10) <= 0) {continue;}
      uint8_t incoming[2048];
      const auto count = ::read(master_, incoming, sizeof(incoming));
      if (count <= 0) {continue;}
      buffer.insert(buffer.end(), incoming, incoming + count);
      while (buffer.size() >= 10) {
        const size_t length = 7 + buffer[5] + (buffer[6] << 8);
        if (buffer.size() < length) {break;}
        const auto end = buffer.begin() + static_cast<std::ptrdiff_t>(length);
        std::vector<uint8_t> p(buffer.begin(), end);
        buffer.erase(buffer.begin(), end);
        ++packets;
        if (absent) {continue;}
        const uint8_t instruction = p[7];
        if (instruction == 1) {
          uint16_t model = model_override.load();
          if (!model) {model = joint_model_ ? 65001 : 1020;}
          reply(p[4], alert ? 0x80 : 0,
            {static_cast<uint8_t>(model & 255), static_cast<uint8_t>(model >> 8), 1});
        } else if (instruction == 8) {
          ++reboots;
          reply(p[4], 0, {});
        } else if (instruction == 2 && p.size() >= 14) {
          const unsigned address = p[8] + (p[9] << 8);
          const unsigned size = p[10] + (p[11] << 8);
          if (address == static_cast<unsigned>(drop_address.load()) || address + size > 1024) {
            continue;
          }
          registers_[6] = 1;
          if (address == (joint_model_ ? 28u : 64u)) {
            ++torque_reads;
            if (torque_stuck_on) {registers_[address] = 1;}
            torque_enabled = registers_[address] != 0;
          }
          registers_[70] = alert ? 4 : 0;
          registers_[36] = alert ? 4 : 0;
          const uint32_t pos = position;
          for (unsigned i = 0; i < 4; ++i) {
            registers_[(joint_model_ ? 54 : 132) + i] = (pos >> (8 * i)) & 255;
          }
          reply(p[4], 0, std::vector<uint8_t>(registers_.begin() + address,
              registers_.begin() + address + size));
        } else if (instruction == 3 && p.size() >= 13) {
          const unsigned address = p[8] + (p[9] << 8);
          if (address + p.size() - 12 <= 1024) {
            std::copy(p.begin() + 10, p.end() - 2, registers_.begin() + address);
          }
          if (address == (joint_model_ ? 28u : 64u)) {
            torque_enabled = p[10] != 0;
            if (!p[10]) {++torque_off;}
          }
          if (address == (joint_model_ ? 28u : 64u) && p[10]) {
            ++torque_on;
            if (drop_next_on_ack.exchange(false)) {continue;}
            if (joint_model_) {
              neutral_before_on = registers_[46] == 0 && registers_[47] == 0 &&
                registers_[48] == 0 && registers_[49] == 0 &&
                registers_[50] == 44 && registers_[51] == 1;  // kd 3.00 -> raw 300
              startup_before_on = registers_[46] == 0 && registers_[47] == 0 &&
                registers_[48] == 0 && registers_[49] == 0 &&
                registers_[50] == 0 && registers_[51] == 0;
            }
          }
          reply(p[4], 0, {});
        } else if (joint_model_ && instruction == 0x70 && support_optimized && p.size() > 10) {
          if (p[8] == 0x82 || p[8] == 0x83) {
            ++registrations;
            reply(254, 0, {1});
          } else if (p[8] == 0x02 && p.size() == 11) {
            ++optimized_read_requests;
            if (!drop_optimized && !drop_next_read.exchange(false)) {
              emitPosition(position, corrupt_optimized);
            }
          } else if (p[8] == 0x32) {
            {
              std::lock_guard<std::mutex> lock(command_mutex_);
              if (optimized_writes == 1) {
                repeated_command_matches = std::equal(
                  optimized_command_.begin(), optimized_command_.end(), p.begin() + 9, p.end() - 4);
              }
              optimized_command_.assign(p.begin() + 9, p.end() - 4);  // tRD + CRC
            }
            const bool respond = !drop_optimized && !drop_next_reply.exchange(false);
            const bool bad_crc =
              respond && (corrupt_optimized || corrupt_next_reply.exchange(false));
            const auto sample = position.load();
            // The PTY reader may return as soon as the reply is sent.
            ++optimized_writes;
            if (respond) {
              emitPosition(sample, bad_crc);
            }
          }
        } else if (p[4] != 254) {
          reply(p[4], 2, {});
        }
      }
    }
  }
};

TEST(BridgeStartup, ExplicitServiceIdRequiresABridgeBeforeActuatorTraffic)
{
  MotorEmulator motor;
  dhi::Dynamixel dxl(kModelDirectories);
  EXPECT_EQ(dxl.SetupPort(motor.path, "115200", 200), dhi::DxlError::OPEN_PORT_FAIL);
  EXPECT_EQ(motor.packets, 0u);
}

TEST(RecoveryProtocol, AlertDoesNotRebootOrEnableTorque)
{
  MotorEmulator motor;
  motor.alert = true;
  dhi::Dynamixel dxl(kModelDirectories);
  ASSERT_EQ(dxl.SetupPort(motor.path, "115200"), dhi::DxlError::OK);
  EXPECT_EQ(dxl.InitDxlCommForRecovery(1, 1), dhi::DxlError::DXL_HARDWARE_ERROR);
  EXPECT_EQ(motor.reboots, 0u);
  EXPECT_EQ(motor.torque_on, 0u);
}

TEST(OptimizedWrite, FirstAndRepeatedCommandsAvoidCppAllocationAndKeepWireValues)
{
  MotorEmulator motor(true);
  dhi::Dynamixel dxl(kModelDirectories);
  ASSERT_EQ(dxl.SetupPort(motor.path, "115200"), dhi::DxlError::OK);
  ASSERT_EQ(dxl.InitDxlCommForRecovery(1, 1), dhi::DxlError::OK);
  ASSERT_EQ(dxl.InitTorqueStates({{1, 1}}), dhi::DxlError::OK);
  EXPECT_FALSE(dxl.AllDxlTorqueEnabled());
  ASSERT_EQ(dxl.DynamixelEnable({{1, 1}}), dhi::DxlError::OK);
  EXPECT_TRUE(dxl.AllDxlTorqueEnabled());
  dxl.SetOptimizedSyncReadTiming(500, 0, 50000);
  auto position = std::make_shared<double>(0.0);
  auto fault = std::make_shared<double>(0.0);
  const auto goal = std::make_shared<double>(1.25);
  const auto current = std::make_shared<double>(-0.5);
  const auto kp = std::make_shared<double>(1.5);
  const auto kd = std::make_shared<double>(3.0);
  const auto shutdown = std::make_shared<double>(4.0);
  dxl.OverrideUnitInfo(1, 1, "Goal Position", 0.25, true, 0.5);
  dxl.OverrideUnitInfo(1, 1, "Present Position", 0.25, true, 0.5);
  for (int configuration = 0; configuration < 2; ++configuration) {
    dxl.RWDataReset();
    ASSERT_EQ(dxl.SetDxlReadItems(1, 1, {"Present Position", "Error Code"},
      {position, fault}), dhi::DxlError::OK);
    ASSERT_EQ(dxl.SetMultiDxlRead(), dhi::DxlError::OK);
    ASSERT_EQ(dxl.SetDxlWriteItems(1, 1, {"Goal Position"}, {goal}), dhi::DxlError::OK);
    if (configuration) {
      ASSERT_EQ(dxl.SetDxlWriteItems(1, 1,
        {"Current Offset", "MIT P Gain", "MIT D Gain", "Shutdown 0"},
        {current, kp, kd, shutdown}), dhi::DxlError::OK);
    }
    ASSERT_EQ(dxl.SetMultiDxlWrite(), dhi::DxlError::OK);
    ASSERT_TRUE(dxl.OptimizedSyncReadConfigured());
    ASSERT_EQ(dxl.DynamixelEnable({{1, 1}}), dhi::DxlError::OK);
    EXPECT_EQ(dxl.GetBusProtocol().read, dhi::diagnostics::GroupRead::OptimizedSyncRead);
    EXPECT_EQ(dxl.GetBusProtocol().write, dhi::diagnostics::GroupWrite::ReadAfterWrite);
    ASSERT_EQ(dxl.ReadMultiDxlData(1.0), dhi::DxlError::OK);
    EXPECT_FALSE(dxl.GetBusProtocol().read_verified);
    for (int cycle = 0; cycle < 100; ++cycle) {
      allocation_count = 0;
      count_allocations = true;
      const bool torque = dxl.AllDxlTorqueEnabled();
      const auto result = dxl.WriteMultiDxlData();
      count_allocations = false;
      EXPECT_TRUE(torque);
      ASSERT_EQ(result, dhi::DxlError::OK);
      EXPECT_EQ(allocation_count, 0u) << "configuration " << configuration << ", cycle " << cycle;
      allocation_count = 0;
      count_allocations = true;
      const auto read_result = dxl.ReadMultiDxlData(1.0);
      count_allocations = false;
      ASSERT_EQ(read_result, dhi::DxlError::OK);
      EXPECT_TRUE(dxl.GetBusProtocol().read_verified);
      EXPECT_EQ(allocation_count,
        0u) << "read configuration " << configuration << ", cycle " << cycle;
      EXPECT_DOUBLE_EQ(*position, 512.5);  // Emulator raw 2048 * unit 0.25 + offset 0.5.
      EXPECT_DOUBLE_EQ(*fault, 0.0);
      const auto payload = motor.lastOptimizedCommand();
      const std::vector<uint8_t> expected = configuration ?
        std::vector<uint8_t>{3, 0, 0, 0, 206, 255, 15, 0, 44, 1, 4} :
      std::vector<uint8_t>{3, 0, 0, 0};
      EXPECT_EQ(payload, expected);
    }
  }
  EXPECT_EQ(motor.optimized_writes, 200u);
  ASSERT_EQ(dxl.DynamixelDisable({{1, 1}}), dhi::DxlError::OK);
  EXPECT_FALSE(dxl.AllDxlTorqueEnabled());
}

TEST(OptimizedWrite, UnitAndSignLookupPreservesMissingAndUpdatedMetadata)
{
  dhi::DynamixelInfo info;
  const std::string name = "long command name requiring heap storage";
  double unit = 10.0;
  bool sign = false;
  EXPECT_FALSE(info.GetDxlUnitAndSign(2, 7, name, unit, sign));
  EXPECT_TRUE(info.dxl_info_by_comm_.empty());
  auto & device = info.dxl_info_by_comm_[2][7];
  device.unit_map[name] = 0.25;
  EXPECT_FALSE(info.GetDxlUnitAndSign(2, 7, name, unit, sign));
  device.sign_type_map[name] = true;
  device.offset_map[name] = 0.5;
  allocation_count = 0;
  count_allocations = true;
  const bool found = info.GetDxlUnitAndSign(2, 7, name, unit, sign);
  const auto raw = info.ConvertUnitToValue<int16_t>(2, 7, name, -0.75);
  count_allocations = false;
  EXPECT_TRUE(found);
  EXPECT_EQ(allocation_count, 0u);
  EXPECT_DOUBLE_EQ(unit, 0.25);
  EXPECT_TRUE(sign);
  EXPECT_EQ(raw, -5);
  device.unit_map[name] = 0.5;
  EXPECT_EQ(info.ConvertUnitToValue<int16_t>(2, 7, name, -0.5), -2);
}

class PermitPublisher
{
public:
  std::atomic<bool> allowed{true};
  std::atomic<bool> transmit{true};
  std::atomic<int64_t> deadline_offset_ns{250000000};
  explicit PermitPublisher(const std::string & topic, int64_t lifetime_ns = 250000000)
  : deadline_offset_ns(lifetime_ns)
  {
    node_ = std::make_shared<rclcpp::Node>("recovery_permit_fixture");
    publisher_ = node_->create_publisher<std_msgs::msg::UInt64>(topic, 1);
    worker_ = std::thread([this]() {
          while (!stop_) {
            if (transmit) {
              std_msgs::msg::UInt64 msg;
              msg.data = allowed ? dhi::diagnostics::steadyNowNs() + deadline_offset_ns.load() : 0;
              publisher_->publish(msg);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
          }
      });
  }
  ~PermitPublisher() {stop_ = true; worker_.join();}

private:
  std::atomic<bool> stop_{false};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr publisher_;
  std::thread worker_;
};

Callback activateWhileLocked(
  dhi::DynamixelHardware & hardware, const rclcpp_lifecycle::State & state,
  std::shared_mutex & mutex)
{
  std::shared_lock<std::shared_mutex> lock(mutex);
  auto attempt = std::async(std::launch::async, [&]() {return hardware.on_activate(state);});
  const auto status = attempt.wait_for(std::chrono::seconds(2));
  lock.unlock();
  EXPECT_EQ(status, std::future_status::ready);
  return attempt.get();
}

enum class RearmFault : uint8_t
{
  None, Readback, CommandReply, PositionReply, Alert, Expired, Busy, Hold
};

void testRearm(bool startup, RearmFault fault = RearmFault::None)
{
  const bool fail_readback = fault == RearmFault::Readback;
  const bool expire = fault == RearmFault::Expired;
  const bool hold = fault == RearmFault::Hold;
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  const std::string topic =
    fail_readback ? "/recovery_test/readback_permit" : "/recovery_test/rearm_permit";
  MotorEmulator motor(true);
  auto node = std::make_shared<rclcpp::Node>("joint_rearm_fixture");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  auto & info = params.hardware_info;
  info.name = "rearm_fixture";
  info.type = "system";
  info.hardware_parameters = {{"number_of_joints", "1"}, {"number_of_transmissions", "1"},
    {"port_name", motor.path}, {"baud_rate", "115200"},
    {"dynamixel_model_paths", TEST_PTY_MODELS}, {"recovery_enabled", "true"},
    {"recovery_auto_rearm", "true"}, {"recovery_damping_gain", "3.0"},
    {"optimized_sync_read_rx_timeout_us", "50000"},
    {"recovery_permit_topic", topic}};
  info.hardware_parameters["recovery_rearm_mode"] = startup ? "startup" : "damping";
  if (hold) {info.hardware_parameters["error_timeout_ms"] = "2";}
  hardware_interface::ComponentInfo joint;
  joint.name = "joint";
  joint.type = "joint";
  hardware_interface::InterfaceInfo position;
  position.name = "position";
  joint.state_interfaces.push_back(position);
  for (const char * name : {"position", "feedforward", "proportional", "derivative"}) {
    hardware_interface::InterfaceInfo iface;
    iface.name = name;
    joint.command_interfaces.push_back(iface);
  }
  info.joints.push_back(joint);
  hardware_interface::ComponentInfo gpio;
  gpio.name = "motor";
  gpio.type = "gpio";
  gpio.parameters = {{"ID", "1"}, {"type", "dxl"}, {"Torque Enable", "1"}, {"Operating Mode", "6"}};
  for (const char * name : {"Present Position", "Error Code"}) {
    hardware_interface::InterfaceInfo iface;
    iface.name = name;
    gpio.state_interfaces.push_back(iface);
  }
  for (const char * name : {"Goal Position", "Current Offset", "MIT P Gain", "MIT D Gain"}) {
    hardware_interface::InterfaceInfo iface;
    iface.name = name;
    gpio.command_interfaces.push_back(iface);
  }
  info.gpios.push_back(gpio);
  dhi::DynamixelHardware hardware;
  ASSERT_EQ(hardware.init(params), Callback::SUCCESS);
  auto commands = hardware.on_export_command_interfaces();
  if (startup) {
    for (auto & command : commands) {
      ASSERT_TRUE(command->set_value(100.0));
    }
  }
  const rclcpp_lifecycle::State state(1, "unconfigured");
  if (hold) {
    ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    motor.drop_optimized = true;
    const auto period = rclcpp::Duration::from_seconds(.001);
    for (int i = 0; i < 2; ++i) {
      ASSERT_EQ(hardware.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
      ASSERT_EQ(hardware.read(rclcpp::Time(0), period),
        i == 0 ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR);
    }
    motor.drop_optimized = false;
  }
  const auto previous_ons = motor.torque_on.load();
  const auto previous_requests = motor.optimized_read_requests.load();
  ASSERT_EQ(hardware.on_error(state), Callback::SUCCESS);
  motor.support_optimized = false;
  EXPECT_EQ(hardware.on_configure(state), Callback::FAILURE);
  EXPECT_EQ(motor.torque_on, previous_ons);
  motor.support_optimized = true;
  ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hardware.on_activate(state), Callback::FAILURE);
  EXPECT_EQ(motor.torque_on, previous_ons);
  PermitPublisher permit(topic, expire ? 85000000 : 250000000);
  auto gate = dhi::RecoveryGate::acquire(topic);
  for (int i = 0; i < 200 && !gate->valid(dhi::diagnostics::steadyNowNs()); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gate->valid(dhi::diagnostics::steadyNowNs()));
  if (startup) {motor.drop_address = 40;}  // Goal Position readback is not required.
  if (fail_readback) {motor.drop_address = startup ? 28 : 50;}
  motor.position = 4096;
  motor.drop_next_reply = fault == RearmFault::CommandReply;
  motor.drop_next_read = fault == RearmFault::PositionReply;
  motor.slot_error = fault == RearmFault::Alert ? 0x80 : 0;
  if (expire) {
    permit.transmit = false;
    motor.drop_next_on_ack = true;
  }
  if (fault == RearmFault::Busy) {
    ASSERT_FALSE(commands.empty());
    EXPECT_EQ(activateWhileLocked(hardware, state, commands.front()->get_mutex()), Callback::ERROR);
    EXPECT_EQ(motor.torque_on.load(), 1u);
    EXPECT_EQ(motor.torque_off.load(), 1u);
    EXPECT_FALSE(motor.torque_enabled.load());
    return;
  }
  const auto result = hardware.on_activate(state);
  if (expire) {
    EXPECT_EQ(result, Callback::ERROR);
    EXPECT_FALSE(gate->valid(dhi::diagnostics::steadyNowNs()));
    EXPECT_EQ(motor.torque_on.load(), 1u);
    EXPECT_EQ(motor.torque_off.load(), 1u);
    EXPECT_FALSE(motor.torque_enabled.load());
    return;
  }
  if (fault == RearmFault::PositionReply || fault == RearmFault::Alert) {
    EXPECT_EQ(result, Callback::ERROR);
    EXPECT_EQ(motor.optimized_writes.load(), startup ? 0u : 1u);
    EXPECT_EQ(motor.torque_on.load(), 0u);
    return;
  }
  if (fault == RearmFault::CommandReply) {
    EXPECT_EQ(result, Callback::ERROR);
    EXPECT_EQ(motor.optimized_writes.load(), 1u);
    EXPECT_EQ(motor.torque_on.load(), 0u);
    EXPECT_FALSE(motor.torque_enabled.load());
    return;
  }
  if (fail_readback) {
    EXPECT_EQ(result, Callback::ERROR);
    EXPECT_EQ(motor.torque_on, startup ? 1u : 0u);
    EXPECT_FALSE(motor.torque_enabled);
    return;
  }
  ASSERT_EQ(result, Callback::SUCCESS);
  EXPECT_EQ(motor.torque_on, previous_ons + 1);
  EXPECT_EQ(motor.optimized_read_requests.load(), previous_requests + (startup || hold ? 1 : 0));
  if (startup) {
    EXPECT_TRUE(motor.startup_before_on);
    const auto frame = motor.lastOptimizedCommand();
    ASSERT_GE(frame.size(), 4u);
    EXPECT_EQ(std::vector<uint8_t>(frame.begin(), frame.begin() + 4),
      std::vector<uint8_t>({0, 16, 0, 0}));
    EXPECT_EQ(commands[1]->get_optional(), 0.0);
    EXPECT_EQ(commands[2]->get_optional(), 0.0);
    EXPECT_EQ(commands[3]->get_optional(), 0.0);
  } else {
    EXPECT_TRUE(motor.neutral_before_on);
  }
  // A queued controller command must not override recovery damping.
  for (auto & command : commands) {
    ASSERT_TRUE(command->set_value(100.0));
  }
  ASSERT_EQ(hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.001)),
    hardware_interface::return_type::OK);
  EXPECT_EQ(commands[1]->get_optional(), startup ? 100.0 : 0.0);
  EXPECT_EQ(commands[2]->get_optional(), startup ? 100.0 : 0.0);
  EXPECT_EQ(commands[3]->get_optional(), startup ? 100.0 : 3.0);
  permit.transmit = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(350));
  EXPECT_EQ(hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.001)),
    hardware_interface::return_type::ERROR);
  EXPECT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
  EXPECT_EQ(motor.reboots, 0u);
}

TEST(RecoveryRearm, DampingIsWrittenBeforeTorqueAndStaleCommandsAreClamped)
{
  testRearm(false);
}

TEST(RecoveryRearm, FailedDampingReadbackPreventsTorqueOn)
{
  testRearm(false, RearmFault::Readback);
}

TEST(RecoveryRearm, StartupRestoresInitialCommandsWithoutGoalReadbackOrDampingLatch)
{
  testRearm(true);
}

TEST(RecoveryRearm, StartupTorqueReadbackFailureRollsBackTorque)
{
  testRearm(true, RearmFault::Readback);
}

TEST(RecoveryRearm, NoAutomaticCommandReplayDuringRecovery)
{
  testRearm(true, RearmFault::CommandReply);
}

TEST(RecoveryRearm, MissingFreshPositionPreventsStartupCommand)
{
  testRearm(true, RearmFault::PositionReply);
}

TEST(RecoveryRearm, OptimizedDeviceAlertPreventsDampingTorque)
{
  testRearm(false, RearmFault::Alert);
}

TEST(RecoveryRearm, ExpiredPermitBlocksTorqueRetryAfterLostAcknowledgement)
{
  testRearm(false, RearmFault::Expired);
  testRearm(true, RearmFault::Expired);
}

TEST(RecoveryRearm, FreshSampleIsRequiredToResumeAfterAWriteHold)
{
  testRearm(false, RearmFault::Hold);
  testRearm(true, RearmFault::Hold);
}

TEST(RecoveryRearm, CommandPublicationFailureDisablesTorque)
{
  testRearm(false, RearmFault::Busy);
  testRearm(true, RearmFault::Busy);
}

TEST(RecoveryPermit, DelayedOrForeignClockDeadlineCannotRenewPermission)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  const std::string topic = "/recovery_test/deadline";
  auto gate = dhi::RecoveryGate::acquire(topic);
  PermitPublisher permit(topic);
  for (int i = 0; i < 200 && !gate->valid(dhi::diagnostics::steadyNowNs()); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(gate->valid(dhi::diagnostics::steadyNowNs()));
  permit.deadline_offset_ns = -1;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_FALSE(gate->valid(dhi::diagnostics::steadyNowNs()));
  permit.deadline_offset_ns = 10000000000;
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_FALSE(gate->valid(dhi::diagnostics::steadyNowNs()));
}

TEST(RecoveryProtocol, FailedSnapshotDoesNotPartiallyOverwriteHandles)
{
  MotorEmulator motor;
  dhi::Dynamixel dxl(kModelDirectories);
  ASSERT_EQ(dxl.SetupPort(motor.path, "115200"), dhi::DxlError::OK);
  ASSERT_EQ(dxl.InitDxlCommForRecovery(1, 1), dhi::DxlError::OK);
  auto position = std::make_shared<double>(123.0);
  auto fault = std::make_shared<double>(99.0);
  ASSERT_EQ(dxl.SetDxlReadItems(1, 1, {"Present Position", "Hardware Error Status"},
    {position, fault}), dhi::DxlError::OK);
  motor.drop_address = 70;
  EXPECT_NE(dxl.ReadConfiguredItemsForRecovery(), dhi::DxlError::OK);
  EXPECT_EQ(*position, 123.0);
  EXPECT_EQ(*fault, 99.0);
  motor.drop_address = -1;
  ASSERT_EQ(dxl.ReadConfiguredItemsForRecovery(), dhi::DxlError::OK);
  EXPECT_NEAR(*position, 0.0, 1e-6);
  EXPECT_EQ(*fault, 0.0);
  EXPECT_EQ(motor.torque_on, 0u);
}

TEST(RecoveryLifecycle, ReconfigurePreservesExportedHandlesAndNeverArms)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  MotorEmulator motor;
  auto node = std::make_shared<rclcpp::Node>("recovery_fixture");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  auto & info = params.hardware_info;
  info.name = "recovery_fixture";
  info.type = "system";
  info.hardware_parameters = {{"number_of_joints", "0"}, {"number_of_transmissions", "1"},
    {"port_name", motor.path}, {"baud_rate", "115200"},
    {"dynamixel_model_paths", TEST_PTY_MODELS}, {"recovery_enabled", "true"}};
  hardware_interface::ComponentInfo gpio;
  gpio.name = "motor";
  gpio.type = "gpio";
  gpio.parameters = {{"ID", "1"}, {"type", "dxl"}, {"Torque Enable", "1"}};
  hardware_interface::InterfaceInfo position, fault, goal;
  position.name = "Present Position";
  fault.name = "Hardware Error Status";
  goal.name = "Goal Position";
  gpio.state_interfaces = {position, fault};
  gpio.command_interfaces = {goal};
  info.gpios.push_back(gpio);
  dhi::DynamixelHardware hardware;
  ASSERT_EQ(hardware.init(params), Callback::SUCCESS);
  auto states = hardware.on_export_state_interfaces();
  auto commands = hardware.on_export_command_interfaces();
  ASSERT_EQ(states.size(), 2u);
  ASSERT_EQ(commands.size(), 1u);
  ASSERT_TRUE(commands[0]->set_value(100.0));
  const rclcpp_lifecycle::State active(3, "active"), unconfigured(1, "unconfigured");
  ASSERT_EQ(hardware.on_error(active), Callback::SUCCESS);
  motor.absent = true;
  EXPECT_EQ(hardware.on_configure(unconfigured), Callback::FAILURE);
  motor.absent = false;
  motor.torque_stuck_on = true;
  EXPECT_EQ(hardware.on_configure(unconfigured), Callback::FAILURE);
  motor.torque_stuck_on = false;
  for (unsigned i = 1; i <= 2; ++i) {
    motor.position = 2048 + i * 100;
    ASSERT_EQ(hardware.on_configure(unconfigured), Callback::SUCCESS);
    const auto position = states[0]->get_optional();
    if (!position) {
      FAIL() << "Missing position after reconfiguration";
    }
    EXPECT_NEAR(*position, i * 100 * 0.0015339807878856412, 1e-6);
    EXPECT_EQ(states[1]->get_optional(), 0.0);
    EXPECT_EQ(commands[0]->get_optional(), 0.0);
  }
  const auto packets = motor.packets.load();
  EXPECT_EQ(hardware.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.001)),
    hardware_interface::return_type::OK);
  EXPECT_EQ(hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.001)),
    hardware_interface::return_type::OK);
  EXPECT_EQ(motor.packets, packets);
  EXPECT_EQ(hardware.on_activate(unconfigured), Callback::FAILURE);
  EXPECT_EQ(motor.torque_on, 0u);
  EXPECT_EQ(motor.reboots, 0u);
}

class RuntimeState : public testing::Test
{
protected:
  virtual void configure(hardware_interface::HardwareInfo &) {}

  MotorEmulator motor{true};
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  dhi::DynamixelHardware hardware;

  void SetUp() override
  {
    if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
    node = std::make_shared<rclcpp::Node>("runtime_state_fixture");
    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    hardware_interface::HardwareComponentParams params;
    params.clock = node->get_clock();
    params.executor = executor;
    auto & info = params.hardware_info;
    info.name = "runtime_state_fixture";
    info.type = "system";
    info.hardware_parameters = {{"number_of_joints", "0"}, {"number_of_transmissions", "1"},
      {"port_name", motor.path}, {"baud_rate", "115200"},
      {"dynamixel_model_paths", TEST_PTY_MODELS},
      {"optimized_sync_read_rx_timeout_us", "50000"}};
    hardware_interface::ComponentInfo gpio;
    gpio.name = "motor";
    gpio.type = "gpio";
    gpio.parameters = {{"ID", "1"}, {"type", "dxl"},
      {"Torque Enable", "1"}, {"Operating Mode", "6"}};
    hardware_interface::InterfaceInfo position, fault, goal;
    position.name = "Present Position";
    fault.name = "Error Code";
    goal.name = "Goal Position";
    gpio.state_interfaces = {position, fault};
    gpio.command_interfaces = {goal};
    info.gpios.push_back(gpio);
    configure(info);
    ASSERT_EQ(hardware.init(params), Callback::SUCCESS);
  }

  void checkRecoveredStartup()
  {
    hardware.on_export_state_interfaces();
    hardware.on_export_command_interfaces();
    const rclcpp_lifecycle::State state(2, "inactive");
    ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    EXPECT_EQ(motor.optimized_writes.load(), 2u);
    EXPECT_TRUE(motor.repeated_command_matches.load());
    EXPECT_EQ(motor.torque_on.load(), 1u);
    ASSERT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
    EXPECT_FALSE(motor.torque_enabled.load());
  }

  void checkRejectedStartup()
  {
    hardware.on_export_state_interfaces();
    hardware.on_export_command_interfaces();
    const rclcpp_lifecycle::State state(2, "inactive");
    ASSERT_EQ(hardware.on_activate(state), Callback::ERROR);
    EXPECT_EQ(motor.optimized_writes.load(), 1u);
    EXPECT_EQ(motor.torque_on.load(), 0u);
    EXPECT_FALSE(motor.torque_enabled.load());
  }
};

TEST_F(RuntimeState, FailedPublicationVerifiesTorqueOffBeforeRetry)
{
  const auto states = hardware.on_export_state_interfaces();
  ASSERT_FALSE(states.empty());
  const rclcpp_lifecycle::State state(2, "inactive");
  const auto reads = motor.torque_reads.load();
  EXPECT_EQ(activateWhileLocked(hardware, state, states.front()->get_mutex()), Callback::ERROR);
  EXPECT_EQ(motor.torque_on.load(), 1u);
  EXPECT_EQ(motor.torque_off.load(), 1u);
  EXPECT_EQ(motor.torque_reads.load(), reads + 1);
  EXPECT_FALSE(motor.torque_enabled.load());
  ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(motor.torque_on.load(), 2u);
  EXPECT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
}

TEST_F(RuntimeState, UnconfirmedTorqueOffBlocksActivationUntilReconfigured)
{
  const auto commands = hardware.on_export_command_interfaces();
  ASSERT_FALSE(commands.empty());
  const rclcpp_lifecycle::State state(2, "inactive");
  motor.torque_stuck_on = true;
  ASSERT_EQ(activateWhileLocked(hardware, state, commands.front()->get_mutex()), Callback::ERROR);
  EXPECT_EQ(motor.torque_off.load(), 1u);
  EXPECT_TRUE(motor.torque_enabled.load());
  EXPECT_EQ(hardware.on_activate(state), Callback::FAILURE);
  EXPECT_EQ(hardware.on_configure(state), Callback::FAILURE);
  EXPECT_EQ(motor.torque_on.load(), 1u);
  motor.torque_stuck_on = false;
  ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
  EXPECT_FALSE(motor.torque_enabled.load());
  ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(motor.torque_on.load(), 2u);
  EXPECT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
}

TEST(ReadOnlyStartup, RejectsImplicitOrExplicitTorqueBeforePortTraffic)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  MotorEmulator motor(true);
  auto node = std::make_shared<rclcpp::Node>("readonly_fixture");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  auto & info = params.hardware_info;
  info.name = "readonly_fixture";
  info.type = "system";
  info.hardware_parameters = {{"number_of_joints", "0"}, {"number_of_transmissions", "1"},
    {"port_name", motor.path}, {"baud_rate", "115200"}, {"dynamixel_model_paths", TEST_PTY_MODELS},
    {"optimized_read_only", "true"}};
  hardware_interface::ComponentInfo gpio;
  gpio.type = "gpio";
  gpio.name = "motor";
  hardware_interface::InterfaceInfo position;
  position.name = "Present Position";
  gpio.state_interfaces = {position};
  for (const auto & type : {"dxl", "sensor"}) {
    gpio.parameters = {{"ID", "1"}, {"type", type}};
    if (std::string(type) == "sensor") {gpio.parameters["Torque Enable"] = "1";}
    info.gpios = {gpio};
    dhi::DynamixelHardware hardware;
    EXPECT_EQ(hardware.init(params), Callback::ERROR);
    EXPECT_EQ(motor.packets.load(), 0u);
  }
}

TEST_F(RuntimeState, StartupRetriesOneLostReplyBeforeEnabling)
{
  motor.drop_next_reply = true;
  checkRecoveredStartup();
}

TEST_F(RuntimeState, StartupRetriesOneCorruptReplyBeforeEnabling)
{
  motor.corrupt_next_reply = true;
  checkRecoveredStartup();
}

TEST_F(RuntimeState, StartupDoesNotRetryDeviceFault)
{
  motor.alert = true;
  checkRejectedStartup();
}

TEST_F(RuntimeState, StartupRejectsStatusErrorEvenWhenErrorRegisterIsClear)
{
  motor.slot_error = 0x04;
  checkRejectedStartup();
}

TEST_F(RuntimeState, StartupRejectsHardwareAlertEvenWhenErrorRegisterIsClear)
{
  motor.slot_error = 0x80;
  checkRejectedStartup();
}

class ShortStartup : public RuntimeState
{
  void configure(hardware_interface::HardwareInfo & info) override
  {
    info.hardware_parameters["start_timeout_ms"] = "10";
  }
};

TEST_F(ShortStartup, ExpiredDeadlinePreventsAnotherCommand)
{
  motor.drop_next_reply = true;
  checkRejectedStartup();
}

class SetupRegister : public RuntimeState
{
  void configure(hardware_interface::HardwareInfo & info) override
  {
    info.gpios.front().command_interfaces.front().name = "Drive Mode";
  }
};

TEST_F(SetupRegister, NoAutomaticReplayOfConfiguration)
{
  motor.drop_next_reply = true;
  checkRejectedStartup();
}

class SensorStartup : public RuntimeState, public testing::WithParamInterface<uint16_t>
{
  void configure(hardware_interface::HardwareInfo & info) override
  {
    motor.model_override = GetParam();
    info.hardware_parameters["number_of_transmissions"] = "0";
    auto & gpio = info.gpios.front();
    gpio.parameters = {{"ID", "1"}, {"type", "sensor"}};
    gpio.command_interfaces.front().name = "Optimized Read Dummy";
    gpio.state_interfaces.front().name = "Model Information";
    gpio.state_interfaces.back().name = "Hardware Error Status";
  }
};

TEST_P(SensorStartup, RetriesOnlyTheReadOnlyDummyByte)
{
  hardware.on_export_state_interfaces();
  hardware.on_export_command_interfaces();
  const rclcpp_lifecycle::State state(2, "inactive");
  motor.drop_next_reply = true;
  ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(motor.optimized_writes.load(), 2u);
  EXPECT_TRUE(motor.repeated_command_matches.load());
  EXPECT_EQ(motor.lastOptimizedCommand(), std::vector<uint8_t>({static_cast<uint8_t>(GetParam())}));
  EXPECT_EQ(motor.torque_on.load(), 0u);
  ASSERT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
}

INSTANTIATE_TEST_SUITE_P(Sensors, SensorStartup, testing::Values(5105, 42689));

class PositionStartup : public RuntimeState
{
  void configure(hardware_interface::HardwareInfo & info) override
  {
    info.hardware_parameters["number_of_joints"] = "1";
    hardware_interface::ComponentInfo joint;
    joint.type = "joint";
    joint.name = "joint";
    hardware_interface::InterfaceInfo position;
    position.name = "position";
    joint.state_interfaces = {position};
    joint.command_interfaces = {position};
    info.joints = {joint};
  }
};

TEST_F(PositionStartup, InitialPositionCommandUsesTheMeasuredPosition)
{
  hardware.on_export_state_interfaces();
  hardware.on_export_command_interfaces();
  const rclcpp_lifecycle::State state(2, "inactive");
  motor.position = 2048;
  ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(motor.optimized_read_requests.load(), 1u);
  EXPECT_EQ(motor.lastOptimizedCommand(), std::vector<uint8_t>({0, 8, 0, 0}));
  EXPECT_EQ(motor.optimized_writes.load(), 1u);
  ASSERT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);

  motor.position = 4096;
  motor.drop_next_read = true;
  ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(motor.optimized_read_requests.load(), 3u);
  EXPECT_EQ(motor.lastOptimizedCommand(), std::vector<uint8_t>({0, 16, 0, 0}));
  EXPECT_EQ(motor.optimized_writes.load(), 2u);
  ASSERT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
}

TEST_F(PositionStartup, NoCommandWithoutPosition)
{
  hardware.on_export_state_interfaces();
  hardware.on_export_command_interfaces();
  const rclcpp_lifecycle::State state(2, "inactive");
  motor.drop_optimized = true;
  ASSERT_EQ(hardware.on_activate(state), Callback::ERROR);
  EXPECT_EQ(motor.optimized_read_requests.load(), 2u);
  EXPECT_EQ(motor.optimized_writes.load(), 0u);
  EXPECT_EQ(motor.torque_on.load(), 0u);
}

TEST_F(PositionStartup, OneRetrySharedByBothStartupRequests)
{
  motor.drop_next_read = true;
  motor.drop_next_reply = true;
  checkRejectedStartup();
  EXPECT_EQ(motor.optimized_read_requests.load(), 2u);
}

TEST_F(PositionStartup, RetriesTheMeasuredCommandWithoutChangingIt)
{
  motor.corrupt_next_reply = true;
  checkRecoveredStartup();
  EXPECT_EQ(motor.optimized_read_requests.load(), 1u);
  EXPECT_EQ(motor.lastOptimizedCommand(), std::vector<uint8_t>({0, 8, 0, 0}));
}

TEST_F(PositionStartup, NoCommandAfterPositionFault)
{
  hardware.on_export_state_interfaces();
  hardware.on_export_command_interfaces();
  const rclcpp_lifecycle::State state(2, "inactive");
  motor.alert = true;
  ASSERT_EQ(hardware.on_activate(state), Callback::ERROR);
  EXPECT_EQ(motor.optimized_read_requests.load(), 1u);
  EXPECT_EQ(motor.optimized_writes.load(), 0u);
  EXPECT_EQ(motor.torque_on.load(), 0u);
}

TEST_F(RuntimeState, MissingStartupSampleStopsBeforeTorqueAndAllowsRetry)
{
  hardware.on_export_state_interfaces();
  hardware.on_export_command_interfaces();
  const rclcpp_lifecycle::State state(2, "inactive");
  motor.drop_optimized = true;
  ASSERT_EQ(hardware.on_activate(state), Callback::ERROR);
  EXPECT_EQ(motor.optimized_writes.load(), 2u);
  EXPECT_EQ(motor.torque_on.load(), 0u);
  EXPECT_FALSE(motor.torque_enabled.load());

  motor.drop_optimized = false;
  ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
  EXPECT_TRUE(motor.torque_enabled.load());
  ASSERT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
  EXPECT_FALSE(motor.torque_enabled.load());
}

TEST_F(RuntimeState, ContendedHandleKeepsItsSampleUntilTheNextRead)
{
  const auto states = hardware.on_export_state_interfaces();
  const auto commands = hardware.on_export_command_interfaces();
  ASSERT_EQ(states.size(), 2u);
  ASSERT_EQ(commands.size(), 1u);
  const rclcpp_lifecycle::State state(2, "inactive");
  ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
  const auto period = rclcpp::Duration::from_seconds(.001);
  const auto old_position = states[0]->get_optional();
  ASSERT_TRUE(old_position.has_value());
  motor.position = 2300;
  ASSERT_EQ(hardware.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  std::shared_lock<std::shared_mutex> lock(states[0]->get_mutex());
  auto read = std::async(std::launch::async,
      [&]() {return hardware.read(rclcpp::Time(0), period);});
  const auto read_status = read.wait_for(std::chrono::seconds(2));
  lock.unlock();
  EXPECT_EQ(read_status, std::future_status::ready);
  EXPECT_EQ(read.get(), hardware_interface::return_type::OK);
  EXPECT_EQ(states[0]->get_optional(), old_position);
  ASSERT_EQ(hardware.write(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  ASSERT_EQ(hardware.read(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  const auto fresh_position = states[0]->get_optional();
  ASSERT_TRUE(fresh_position.has_value());
  EXPECT_NE(fresh_position, old_position);
  EXPECT_EQ(hardware.on_deactivate(state), Callback::SUCCESS);
}

namespace
{
using JointClock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct JointPort
{
  MotorEmulator motor{true};
  dhi::Dynamixel bus{kModelDirectories};
  std::shared_ptr<double> position = std::make_shared<double>(0.0);
  std::shared_ptr<double> fault = std::make_shared<double>(0.0);
  std::shared_ptr<double> command = std::make_shared<double>(0.0);

  void configure()
  {
    ASSERT_EQ(std::string(motor.path).rfind("/dev/pts/", 0), 0u);
    ASSERT_EQ(bus.SetupPort(motor.path, "6000000"), dhi::OK);
    ASSERT_EQ(bus.InitDxlCommForRecovery(1, 1), dhi::OK);
    bus.SetOptimizedSyncReadTiming(0, 0, 800);
    bus.OverrideUnitInfo(1, 1, "Present Position", 1.0, true, 0.0);
    bus.OverrideUnitInfo(1, 1, "Goal Position", 1.0, true, 0.0);
    ASSERT_EQ(bus.SetDxlReadItems(1, 1, {"Present Position", "Error Code"},
      {position, fault}), dhi::OK);
    ASSERT_EQ(bus.SetMultiDxlRead(), dhi::OK);
    ASSERT_EQ(bus.SetDxlWriteItems(1, 1, {"Goal Position"}, {command}), dhi::OK);
    ASSERT_EQ(bus.SetMultiDxlWrite(), dhi::OK);
    ASSERT_TRUE(bus.OptimizedSyncReadConfigured());
    good(11);
  }

  void good(unsigned marker)
  {
    motor.position = marker;
    ASSERT_EQ(bus.WriteMultiDxlData(), dhi::OK);
    ASSERT_EQ(bus.ReadMultiDxlData(1.), dhi::OK);
    ASSERT_TRUE(bus.DidReadReceive());
    ASSERT_EQ(*position, marker);
  }

  void corrupt()
  {
    motor.corrupt_optimized = true;
    ASSERT_EQ(bus.WriteMultiDxlData(), dhi::OK);
    ASSERT_EQ(bus.ReadMultiDxlData(1.), dhi::SYNC_READ_FAIL);
    ASSERT_EQ(bus.LastReadSdkResult().result, COMM_RX_CORRUPT);
    ASSERT_FALSE(bus.DidReadReceive());
    motor.corrupt_optimized = false;
  }
};
}  // namespace

TEST(OptimizedWrite, ConfiguredGroupsHonorSubsequentUnitOverrides)
{
  JointPort port;
  ASSERT_NO_FATAL_FAILURE(port.configure());
  port.bus.OverrideUnitInfo(1, 1, "Goal Position", 0.25, true, 0.5);
  port.bus.OverrideUnitInfo(1, 1, "Present Position", 0.5, true, -1.0);
  *port.command = -0.75;
  port.motor.position = 10;
  ASSERT_EQ(port.bus.WriteMultiDxlData(), dhi::OK);
  ASSERT_EQ(port.bus.ReadMultiDxlData(1.), dhi::OK);
  EXPECT_DOUBLE_EQ(*port.position, 4.0);
  const std::vector<uint8_t> expected{251, 255, 255, 255};
  EXPECT_EQ(port.motor.lastOptimizedCommand(), expected);
}

TEST(OptimizedSensorRead, ReceivesWithoutWriteAndResumesAfterTwoMissedReads)
{
  JointPort port;
  auto & bus = port.bus;
  ASSERT_EQ(bus.SetupPort(port.motor.path, "6000000"), dhi::OK);
  ASSERT_EQ(bus.InitDxlCommForRecovery(1, 1), dhi::OK);
  bus.SetOptimizedSyncReadTiming(0, 0, 50000);
  bus.SetOptimizedReadOnly(true);
  bus.OverrideUnitInfo(1, 1, "Present Position", 1.0, true, 0.0);
  ASSERT_EQ(bus.SetDxlReadItems(1, 1, {"Present Position", "Error Code"},
    {port.position, port.fault}), dhi::OK);
  ASSERT_EQ(bus.SetMultiDxlRead(), dhi::OK);
  ASSERT_TRUE(bus.OptimizedSyncReadConfigured());
  ASSERT_EQ(bus.ReadMultiDxlData(1.), dhi::OK);
  EXPECT_TRUE(bus.DidReadReceive());
  port.motor.corrupt_optimized = true;
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(bus.ReadMultiDxlData(1.), dhi::SYNC_READ_FAIL);
    EXPECT_FALSE(bus.DidReadReceive());
  }
  port.motor.corrupt_optimized = false;
  port.motor.position = 123;
  ASSERT_EQ(bus.ReadMultiDxlData(1.), dhi::OK);
  EXPECT_TRUE(bus.DidReadReceive());
  EXPECT_EQ(*port.position, 123);
  EXPECT_EQ(port.motor.registrations.load(), 1u);
  EXPECT_EQ(port.motor.optimized_read_requests.load(), 4u);
  EXPECT_EQ(port.motor.optimized_writes.load(), 0u);
  EXPECT_EQ(bus.GetBusProtocol().write, dhi::diagnostics::GroupWrite::None);
}

TEST(JointOptimizedRecovery, DelayedPreviousReplyAndLatestCommandThroughDhi)
{
  JointPort target, other;
  ASSERT_NO_FATAL_FAILURE(target.configure());
  ASSERT_NO_FATAL_FAILURE(other.configure());
  const auto registrations = target.motor.registrations.load();
  for (unsigned episode = 0; episode < 12; ++episode) {
    const unsigned marker = 100 + episode;
    ASSERT_NO_FATAL_FAILURE(target.corrupt());
    ASSERT_NO_FATAL_FAILURE(target.good(marker));
    ASSERT_NO_FATAL_FAILURE(target.corrupt());
    ASSERT_NO_FATAL_FAILURE(target.corrupt());
    const auto sent = target.motor.optimized_writes.load();
    for (int i = 0; i < 5; ++i) {
      *target.command = 50 + i;
      ASSERT_EQ(target.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
      EXPECT_FALSE(target.bus.LastWriteSdkResult().valid);
      if (i == 1) {target.motor.emitPosition(900);}  // Valid CRC, old sample.
      for (int read = 0; read < 3; ++read) {
        ASSERT_EQ(target.bus.ReadMultiDxlData(1.), dhi::OPTIMIZED_NO_TRANSFER);
        EXPECT_FALSE(target.bus.LastReadSdkResult().valid);
        EXPECT_FALSE(target.bus.DidReadReceive());
        EXPECT_EQ(*target.position, marker);
      }
      ASSERT_NO_FATAL_FAILURE(other.good(marker));
    }
    ASSERT_EQ(target.motor.optimized_writes.load(), sent);
    *target.command = 79;
    ASSERT_NO_FATAL_FAILURE(target.good(marker + 200));
    EXPECT_EQ(target.motor.lastOptimizedCommand(), (std::vector<uint8_t>{79, 0, 0, 0}));
  }
  EXPECT_EQ(target.motor.registrations.load(), registrations);
  EXPECT_EQ(target.motor.reboots.load(), 0u);
  EXPECT_EQ(target.motor.torque_on.load(), 0u);
}

TEST(JointOptimizedRecovery, PersistentSilenceNeverProducesSuccessfulSample)
{
  JointPort port;
  ASSERT_NO_FATAL_FAILURE(port.configure());
  port.motor.drop_optimized = true;
  const auto start = JointClock::now();
  unsigned sent = 0, failed = 0, skipped = 0, fresh = 0;
  for (int i = 0; i < 20; ++i) {
    std::this_thread::sleep_until(start + i * 1ms);
    const bool tx = port.bus.WriteMultiDxlData() == dhi::OK;
    sent += tx;
    const auto result = port.bus.ReadMultiDxlData(1.);
    fresh += port.bus.DidReadReceive();
    if (tx) {
      EXPECT_EQ(result, dhi::SYNC_READ_FAIL);
      EXPECT_TRUE(port.bus.LastReadSdkResult().valid);
      ++failed;
    } else {
      EXPECT_NE(result, dhi::OK);
      EXPECT_FALSE(port.bus.LastReadSdkResult().valid);
      ++skipped;
    }
    EXPECT_EQ(*port.position, 11);
  }
  EXPECT_EQ(failed, sent);
  EXPECT_EQ(fresh, 0u);
  EXPECT_EQ(sent, 5u);  // Slots 1, 2, 8, 14 and 20.
  EXPECT_EQ(skipped, 15u);
  std::cout << "JOINT_SILENCE slots=20 tx=" << sent << " failed=" << failed
            << " skipped=" << skipped << " fresh=" << fresh << '\n';
}

TEST(JointOptimizedPolicy, BusyPortDoesNotConsumeAnOpportunity)
{
  dhi::OptimizedPortRecovery recovery;
  recovery.failure(dhi::diagnostics::HoldCause::Rx, COMM_RX_CORRUPT);
  EXPECT_FALSE(recovery.withholdWrite(false));
  recovery.failure(dhi::diagnostics::HoldCause::Rx, COMM_RX_CORRUPT);
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(recovery.withholdWrite(true));
    EXPECT_TRUE(recovery.withholdWrite(false));
  }
  EXPECT_TRUE(recovery.withholdWrite(true));
  EXPECT_FALSE(recovery.withholdWrite(false));
  recovery.success();
  recovery.failure(dhi::diagnostics::HoldCause::Rx, COMM_RX_CORRUPT);
  EXPECT_FALSE(recovery.withholdWrite(false));
}

TEST(JointOptimizedPolicy, PendingWriteCannotReplaceRequestOrCreateSecondFailure)
{
  JointPort port;
  ASSERT_NO_FATAL_FAILURE(port.configure());
  port.motor.corrupt_optimized = true;
  ASSERT_EQ(port.bus.WriteMultiDxlData(), dhi::OK);
  ASSERT_EQ(port.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
  EXPECT_FALSE(port.bus.LastWriteSdkResult().valid);
  ASSERT_EQ(port.bus.ReadMultiDxlData(1.), dhi::SYNC_READ_FAIL);
  EXPECT_EQ(port.bus.ReadMultiDxlData(1.), dhi::OPTIMIZED_NO_TRANSFER);
  EXPECT_FALSE(port.bus.DidReadReceive());
  EXPECT_FALSE(port.bus.LastReadSdkResult().valid);
  port.motor.corrupt_optimized = false;
  ASSERT_NO_FATAL_FAILURE(port.good(18));
  EXPECT_EQ(port.motor.optimized_writes, 3u);
}

TEST(JointOptimizedPolicy, SkipsPreserveDiagnosisAndFreshSampleAge)
{
  dhi::diagnostics::HealthChannel health(1);
  health.bind(0, nullptr, nullptr, true);
  health.read(0, true, 1, true, COMM_SUCCESS);
  health.write({0, true, COMM_SUCCESS}, 2);
  health.read(dhi::SYNC_READ_FAIL, false, 3, true, COMM_RX_CORRUPT);
  for (int i = 0; i < 5; ++i) {
    health.readWithoutTransfer(4 + i);
    health.writeWithoutTransfer(4 + i);
  }
  const auto state = health.ownerSnapshot();
  EXPECT_EQ(state.optimized_reads_without_transfer, 5u);
  EXPECT_EQ(state.optimized_writes_without_transfer, 5u);
  EXPECT_EQ(state.read_calls, 2u);
  EXPECT_EQ(state.write_calls, 1u);
  EXPECT_EQ(state.read_failures, 1u);
  EXPECT_EQ(state.write_failures, 0u);
  EXPECT_EQ(state.last_read_ns, 3);
  EXPECT_EQ(state.devices[0].sample_ns, 1);
  EXPECT_EQ(state.last_read_error_sdk, COMM_RX_CORRUPT);
  EXPECT_EQ(state.read_result, dhi::SYNC_READ_FAIL);
  EXPECT_FALSE(state.read_sdk_valid);
  EXPECT_FALSE(state.write_sdk_valid);
}

TEST(JointOptimizedPolicy, LifecycleResetPreservesOutstandingOpportunities)
{
  JointPort port;
  ASSERT_NO_FATAL_FAILURE(port.configure());
  ASSERT_NO_FATAL_FAILURE(port.corrupt());
  ASSERT_NO_FATAL_FAILURE(port.corrupt());
  ASSERT_EQ(port.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
  port.bus.ResetOptimizedSyncReadPipeline();
  for (int i = 0; i < 4; ++i) {
    ASSERT_EQ(port.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
    ASSERT_EQ(port.bus.ReadMultiDxlData(1.), dhi::OPTIMIZED_NO_TRANSFER);
    EXPECT_FALSE(port.bus.DidReadReceive());
  }
  ASSERT_NO_FATAL_FAILURE(port.good(37));
}

TEST(JointOptimizedPolicy, ActualSdkTxFailuresAndRxlessCallbacksCountOnce)
{
  JointPort port;
  ASSERT_NO_FATAL_FAILURE(port.configure());
  port.motor.disconnect();
  for (int attempt = 0; attempt < 2; ++attempt) {
    EXPECT_EQ(port.bus.WriteMultiDxlData(), dhi::SYNC_WRITE_FAIL);
    EXPECT_TRUE(port.bus.LastWriteSdkResult().valid);
    EXPECT_EQ(port.bus.LastWriteSdkResult().result, COMM_TX_FAIL);
    EXPECT_EQ(port.bus.ReadMultiDxlData(1.), dhi::OPTIMIZED_NO_TRANSFER);
    EXPECT_FALSE(port.bus.LastReadSdkResult().valid);
    EXPECT_FALSE(port.bus.DidReadReceive());
  }
  for (int i = 0; i < 5; ++i) {
    ASSERT_EQ(port.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
    EXPECT_FALSE(port.bus.LastWriteSdkResult().valid);
  }
  ASSERT_EQ(port.bus.WriteMultiDxlData(), dhi::SYNC_WRITE_FAIL);
  EXPECT_EQ(port.bus.LastWriteSdkResult().result, COMM_TX_FAIL);
}

TEST(JointOptimizedPolicy, FiveEligibleWritesAtRegularAndIrregularIntervals)
{
  JointPort target, other;
  ASSERT_NO_FATAL_FAILURE(target.configure());
  ASSERT_NO_FATAL_FAILURE(other.configure());
  // Offsets from failure return. The first eligible slot may be immediate or late.
  for (const auto & offsets : {std::array<int, 6>{0, 1000, 2000, 3000, 4000, 5000},
      std::array<int, 6>{7000, 7100, 7300, 15000, 15100, 22000},
      std::array<int, 6>{0, 50, 100, 150, 200, 250}})
  {
    ASSERT_NO_FATAL_FAILURE(target.corrupt());
    ASSERT_NO_FATAL_FAILURE(target.corrupt());
    const auto failed = JointClock::now();
    const auto sent = target.motor.optimized_writes.load();
    for (int i = 0; i < 6; ++i) {
      std::this_thread::sleep_until(failed + std::chrono::microseconds(offsets[i]));
      *target.command = i + 10;
      const auto tx = target.bus.WriteMultiDxlData();
      const auto elapsed = JointClock::now() - failed;
      if (i < 5) {
        ASSERT_EQ(tx, dhi::OPTIMIZED_NO_TRANSFER);
        ASSERT_FALSE(target.bus.LastWriteSdkResult().valid);
        ASSERT_EQ(target.bus.ReadMultiDxlData(1.), dhi::OPTIMIZED_NO_TRANSFER);
        EXPECT_FALSE(target.bus.DidReadReceive());
      } else {
        ASSERT_EQ(tx, dhi::OK);
        ASSERT_EQ(target.bus.ReadMultiDxlData(1.), dhi::OK);
        ASSERT_TRUE(target.bus.DidReadReceive());
        EXPECT_EQ(target.motor.optimized_writes.load(), sent + 1);
        EXPECT_EQ(target.motor.lastOptimizedCommand(), (std::vector<uint8_t>{15, 0, 0, 0}));
        std::cout << "JOINT_OPPORTUNITIES sixth_scheduled_us=" << offsets.back()
                  << " sixth_tx_return_us="
                  << std::chrono::duration<double, std::micro>(elapsed).count()
                  << " withheld=5" << '\n';
      }
      ASSERT_NO_FATAL_FAILURE(other.good(200 + i));
    }
  }
}

TEST(JointOptimizedNativeWatchdog, HeldWriteDoesNotResetThreeMillisecondReadWatchdog)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  MotorEmulator motor(true);
  auto node = std::make_shared<rclcpp::Node>("joint_watchdog_fixture");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  auto & info = params.hardware_info;
  info.name = "joint_watchdog_fixture";
  info.type = "system";
  info.hardware_parameters = {{"number_of_joints", "0"}, {"number_of_transmissions", "1"},
    {"port_name", motor.path}, {"baud_rate", "115200"},
    {"dynamixel_model_paths", TEST_PTY_MODELS}, {"error_timeout_ms", "3"},
    {"start_timeout_ms", "500"},
    {"optimized_sync_read_rx_timeout_us", "50000"}};
  hardware_interface::ComponentInfo gpio;
  gpio.name = "motor";
  gpio.type = "gpio";
  gpio.parameters = {{"ID", "1"}, {"type", "dxl"}, {"Torque Enable", "0"}, {"Operating Mode", "6"}};
  hardware_interface::InterfaceInfo position, fault, goal;
  position.name = "Present Position";
  fault.name = "Error Code";
  goal.name = "Goal Position";
  gpio.state_interfaces = {position, fault};
  gpio.command_interfaces = {goal};
  info.gpios.push_back(gpio);
  dhi::DynamixelHardware hardware;
  ASSERT_EQ(hardware.init(params), Callback::SUCCESS);
  hardware.on_export_state_interfaces();
  hardware.on_export_command_interfaces();
  const rclcpp_lifecycle::State inactive(2, "inactive");
  ASSERT_EQ(hardware.on_configure(inactive), Callback::SUCCESS);
  ASSERT_EQ(hardware.on_activate(inactive), Callback::SUCCESS);
  const auto period = rclcpp::Duration::from_seconds(0.001);
  using Result = hardware_interface::return_type;
  motor.corrupt_optimized = true;
  for (int i = 0; i < 2; ++i) {
    ASSERT_EQ(hardware.write(node->now(), period), Result::OK);
    ASSERT_EQ(hardware.read(node->now(), period), Result::OK);
  }
  const auto sent = motor.optimized_writes.load();
  ASSERT_EQ(hardware.write(node->now(), period), Result::OK);
  EXPECT_EQ(hardware.read(node->now(), period), Result::ERROR);
  EXPECT_EQ(motor.optimized_writes.load(), sent);
  EXPECT_EQ(hardware.on_deactivate(inactive), Callback::SUCCESS);
}

namespace
{
std::vector<std::string> finishHoldLogCapture()
{
  const auto captured = testing::internal::GetCapturedStderr();
  std::vector<std::string> warnings;
  std::istringstream lines(captured);
  for (std::string line; std::getline(lines, line); ) {
    if (line.find("Optimized 0x32 recovery hold:") != std::string::npos) {
      warnings.push_back(line);
      std::cout << line << '\n';
    }
  }
  return warnings;
}

void verifyPluginHoldWarning(bool diagnostics_on)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  MotorEmulator motor(true);
  auto node = std::make_shared<rclcpp::Node>("joint_hold_fixture");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  auto & info = params.hardware_info;
  info.name = "joint_hold_fixture";
  info.type = "system";
  info.hardware_parameters = {{"number_of_joints", "0"}, {"number_of_transmissions", "1"},
    {"port_name", motor.path}, {"baud_rate", "115200"},
    {"dynamixel_model_paths", TEST_PTY_MODELS}, {"error_timeout_ms", "500"},
    {"start_timeout_ms", "500"},
    {"optimized_sync_read_rx_timeout_us", "50000"},
    {"diagnostics_enabled", diagnostics_on ? "true" : "false"}, {"diagnostics_publish_rate", "20"}};
  hardware_interface::ComponentInfo gpio;
  gpio.name = "motor";
  gpio.type = "gpio";
  gpio.parameters = {{"ID", "1"}, {"type", "dxl"}, {"Torque Enable", "0"}, {"Operating Mode", "6"}};
  hardware_interface::InterfaceInfo position, fault, goal;
  position.name = "Present Position";
  fault.name = "Error Code";
  goal.name = "Goal Position";
  gpio.state_interfaces = {position, fault};
  gpio.command_interfaces = {goal};
  info.gpios.push_back(gpio);
  dhi::DynamixelHardware hardware;
  ASSERT_EQ(hardware.init(params), Callback::SUCCESS);
  hardware.on_export_state_interfaces();
  hardware.on_export_command_interfaces();
  const rclcpp_lifecycle::State inactive(2, "inactive");
  ASSERT_EQ(hardware.on_configure(inactive), Callback::SUCCESS);
  ASSERT_EQ(hardware.on_activate(inactive), Callback::SUCCESS);
  const auto period = rclcpp::Duration::from_seconds(0.001);
  using Result = hardware_interface::return_type;
  uint64_t published_starts = 0, published_rearms = 0;
  std::string read_protocol, write_protocol, baud_rate;
  auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(4).reliable().transient_local(),
    [&](const diagnostic_msgs::msg::DiagnosticArray & message) {
      for (const auto & status : message.status) {
        if (status.name != "joint_hold_fixture/bus" || status.hardware_id != motor.path) {continue;}
        for (const auto & value : status.values) {
          if (value.key == "optimized_hold_starts") {published_starts = std::stoull(value.value);}
          if (value.key == "optimized_hold_rearms") {published_rearms = std::stoull(value.value);}
          if (value.key == "read_protocol") {read_protocol = value.value;}
          if (value.key == "write_protocol") {write_protocol = value.value;}
          if (value.key == "baud_rate") {baud_rate = value.value;}
        }
      }
    });
  executor->add_node(node);
  testing::internal::CaptureStderr();
  motor.corrupt_optimized = true;
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(hardware.write(node->now(), period), Result::OK);
    EXPECT_EQ(hardware.read(node->now(), period), Result::OK);
  }
  for (int i = 0; i < 6; ++i) {  // Five withheld, then a third wire failure.
    EXPECT_EQ(hardware.write(node->now(), period), Result::OK);
    EXPECT_EQ(hardware.read(node->now(), period), Result::OK);
  }
  const auto deadline = JointClock::now() + (diagnostics_on ? 2s : 400ms);
  while (JointClock::now() < deadline && !published_rearms) {
    executor->spin_some();
    std::this_thread::sleep_for(2ms);
  }
  const auto lines = finishHoldLogCapture();
  EXPECT_EQ(published_starts, diagnostics_on ? 1u : 0u);
  EXPECT_EQ(published_rearms, diagnostics_on ? 1u : 0u);
  if (diagnostics_on) {
    EXPECT_EQ(read_protocol, "OptimizedSyncRead");
    EXPECT_EQ(write_protocol, "ReadAfterWrite");
    EXPECT_EQ(baud_rate, "115200");
  }
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("[WARN]"), std::string::npos);
  EXPECT_NE(lines[0].find(std::string("[joint_hold_fixture] Optimized 0x32 recovery hold: port=") +
    motor.path + " cause=RX sdk=-3002 skip_writes=5 hold_starts=1 coalesced=0"), std::string::npos);
  EXPECT_EQ(hardware.on_deactivate(inactive), Callback::SUCCESS);
}
}  // namespace

TEST(JointOptimizedWarnings, RealPluginDiagnosticsWorkerLogsOneWarningForPersistentFailure)
{
  verifyPluginHoldWarning(true);
}
TEST(JointOptimizedWarnings, RealPluginExecutorLogsWithOptionalDiagnosticsDisabled)
{
  verifyPluginHoldWarning(false);
}

TEST(JointOptimizedWarnings, IndependentPortsLatestCauseAndExactCoalescing)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  namespace diag = dhi::diagnostics;
  JointPort a, b;
  auto first = std::make_shared<diag::OptimizedHoldWarnings>();
  auto second = std::make_shared<diag::OptimizedHoldWarnings>();
  a.bus.ObserveOptimizedHolds(first); b.bus.ObserveOptimizedHolds(second);
  ASSERT_NO_FATAL_FAILURE(a.configure());
  ASSERT_NO_FATAL_FAILURE(b.configure());
  const auto logger = rclcpp::get_logger("hold_warning_test");
  ASSERT_NO_FATAL_FAILURE(a.corrupt());
  ASSERT_NO_FATAL_FAILURE(b.corrupt());
  EXPECT_EQ(first->report(logger, "a", a.motor.path).starts, 0u);
  EXPECT_EQ(second->report(logger, "b", b.motor.path).starts, 0u);
  ASSERT_NO_FATAL_FAILURE(a.good(13));
  a.motor.corrupt_optimized = true;
  ASSERT_EQ(a.bus.WriteMultiDxlData(), dhi::OK);
  ASSERT_EQ(a.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
  ASSERT_EQ(a.bus.ReadMultiDxlData(1.), dhi::SYNC_READ_FAIL);
  ASSERT_EQ(a.bus.ReadMultiDxlData(1.), dhi::OPTIMIZED_NO_TRANSFER);
  EXPECT_EQ(first->report(logger, "a", a.motor.path).starts, 0u);
  ASSERT_NO_FATAL_FAILURE(a.corrupt());
  testing::internal::CaptureStderr();
  auto counts = first->report(logger, "a", a.motor.path);
  EXPECT_EQ(counts.starts, 1u); EXPECT_EQ(counts.rearms, 0u);
  auto lines = finishHoldLogCapture();
  ASSERT_EQ(lines.size(), 1u);
  for (int i = 0; i < 5; ++i) {
    ASSERT_EQ(a.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
                                                                                                }
  ASSERT_NO_FATAL_FAILURE(a.corrupt());
  counts = first->report(logger, "a", a.motor.path);
  EXPECT_EQ(counts.starts, 1u); EXPECT_EQ(counts.rearms, 1u);
  for (unsigned episode = 0; episode < 2; ++episode) {
    for (int i = 0; i < 5; ++i) {
      ASSERT_EQ(a.bus.WriteMultiDxlData(), dhi::OPTIMIZED_NO_TRANSFER);
    }
    ASSERT_NO_FATAL_FAILURE(a.good(18));
    ASSERT_NO_FATAL_FAILURE(a.corrupt());
    ASSERT_NO_FATAL_FAILURE(a.corrupt());
  }
  testing::internal::CaptureStderr();
  counts = first->report(logger, "a", a.motor.path, true);
  first->report(logger, "a", a.motor.path, true);
  lines = finishHoldLogCapture();
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(counts.starts, 3u); EXPECT_EQ(counts.rearms, 1u);
  EXPECT_NE(lines[0].find("hold_starts=3 coalesced=1"), std::string::npos);
  EXPECT_EQ(second->report(logger, "b", b.motor.path).starts, 0u);
  b.motor.disconnect();
  ASSERT_EQ(b.bus.WriteMultiDxlData(), dhi::SYNC_WRITE_FAIL);
  testing::internal::CaptureStderr();
  counts = second->report(logger, "b", b.motor.path);
  lines = finishHoldLogCapture();
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find(std::string("port=") + b.motor.path + " cause=TX sdk=-1001"),
    std::string::npos);
  EXPECT_EQ(counts.starts, 1u); EXPECT_EQ(counts.rearms, 0u);
}

TEST(JointOptimizedWarnings, ProducerIsAllocationFreeAndBusySlotsDoNotGenerateIncidents)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  namespace diag = dhi::diagnostics;
  auto events = std::make_shared<diag::OptimizedHoldWarnings>();
  dhi::OptimizedPortRecovery recovery;
  recovery.observe(events);
  allocation_count = 0;
  count_allocations = true;
  recovery.failure(diag::HoldCause::Rx, COMM_RX_TIMEOUT);
  recovery.failure(diag::HoldCause::Tx, COMM_TX_FAIL);
  bool all_held = true;
  for (int i = 0; i < 5; ++i) {
    all_held &= recovery.withholdWrite(true);
    all_held &= recovery.withholdWrite(false);
  }
  const bool resumed = !recovery.withholdWrite(false);
  count_allocations = false;
  EXPECT_EQ(allocation_count, 0u);
  EXPECT_TRUE(all_held);
  EXPECT_TRUE(resumed);
  const auto counts = events->report(rclcpp::get_logger("hold_warning_test"), "mock", "mock-bus");
  EXPECT_EQ(counts.starts, 1u);
  EXPECT_EQ(counts.rearms, 0u);
}

class CommandHandoff : public testing::TestWithParam<bool>
{
protected:
  using Result = hardware_interface::return_type;
  using Lifecycle = lifecycle_msgs::msg::State;

  class ObservedHardware : public dhi::DynamixelHardware
  {
public:
    std::atomic<Result> last_read{Result::OK}, last_write{Result::OK};
    std::atomic<int64_t> last_write_us{0};
    std::atomic<unsigned> completed_reads{0};

    Result read(const rclcpp::Time & now, const rclcpp::Duration & period) override
    {
      const auto result = DynamixelHardware::read(now, period);
      last_read.store(result);
      ++completed_reads;
      return result;
    }

    Result write(const rclcpp::Time & now, const rclcpp::Duration & period) override
    {
      const auto start = std::chrono::steady_clock::now();
      const auto result = DynamixelHardware::write(now, period);
      last_write_us.store(std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now() - start).count());
      last_write.store(result);
      return result;
    }

    void waitForCycle() {async_handler_->wait_for_trigger_cycle_to_finish();}
  };

  void SetUp() override
  {
    ASSERT_EQ(std::string(motor.path).find("/dev/pts/"), 0u);
    if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
    node = std::make_shared<rclcpp::Node>("command_handoff_test");
    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    hardware_interface::HardwareComponentParams params;
    params.clock = node->get_clock();
    params.executor = executor;
    auto & info = params.hardware_info;
    info.name = "command_handoff_fixture";
    info.type = "system";
    info.is_async = true;
    info.rw_rate = 1000;
    const char * observe = GetParam() ? "true" : "false";
    info.hardware_parameters = {
      {"number_of_joints", "1"}, {"number_of_transmissions", "1"},
      {"port_name", motor.path}, {"baud_rate", "115200"},
      {"dynamixel_model_paths", TEST_PTY_MODELS}, {"optimized_sync_read_rx_timeout_us", "800"},
      {"error_timeout_ms", "500"}, {"diagnostics_enabled", observe},
      {"diagnostics_response_evidence_enabled", observe}, {"recovery_enabled", "false"}};

    hardware_interface::ComponentInfo joint;
    joint.name = "joint";
    joint.type = "joint";
    hardware_interface::InterfaceInfo joint_position, feedforward, proportional;
    joint_position.name = "position";
    feedforward.name = "feedforward";
    proportional.name = "proportional";
    joint.state_interfaces = {joint_position};
    joint.command_interfaces = {feedforward, proportional};
    info.joints = {joint};

    hardware_interface::ComponentInfo gpio;
    gpio.name = "motor";
    gpio.type = "gpio";
    gpio.parameters = {{"ID", "1"}, {"type", "dxl"},
      {"Operating Mode", "6"}, {"Torque Enable", "0"}};
    hardware_interface::InterfaceInfo position, fault, current_offset, gain;
    position.name = "Present Position";
    fault.name = "Error Code";
    current_offset.name = "Current Offset";
    gain.name = "MIT P Gain";
    gpio.state_interfaces = {position, fault};
    gpio.command_interfaces = {current_offset, gain};
    info.gpios = {gpio};

    auto implementation = std::make_unique<ObservedHardware>();
    hardware = implementation.get();
    component = std::make_unique<hardware_interface::HardwareComponent>(std::move(implementation));
    ASSERT_EQ(component->initialize(params).id(), Lifecycle::PRIMARY_STATE_UNCONFIGURED);
    for (const auto & state : component->export_state_interfaces()) {
      if (state->get_name() == "motor/Present Position") {
        position_state = state;
      }
    }
    for (const auto & command : component->export_command_interfaces()) {
      if (command->get_prefix_name() == "joint") {
        commands.push_back(command);
      }
    }
    ASSERT_NE(position_state, nullptr);
    ASSERT_EQ(commands.size(), 2u);
    ASSERT_EQ(commands[0]->get_interface_name(), "feedforward");
    ASSERT_EQ(commands[1]->get_interface_name(), "proportional");
    ASSERT_EQ(component->configure().id(), Lifecycle::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(component->activate().id(), Lifecycle::PRIMARY_STATE_ACTIVE);
    const unsigned before = motor.optimized_writes.load();
    ASSERT_EQ(cycle(), Result::OK);
    ASSERT_TRUE(waitForWrites(before + 1));
  }

  void TearDown() override
  {
    if (component && component->get_lifecycle_id() == Lifecycle::PRIMARY_STATE_ACTIVE) {
      component->deactivate();
    }
  }

  // A declined async trigger can return the previous result. Advance time only on a new read.
  bool readOneCycle()
  {
    const auto before = hardware->completed_reads.load();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    do {
      if (component->read(now, period) != Result::OK) {return false;}
      hardware->waitForCycle();
      const auto reads = hardware->completed_reads.load();
      if (reads != before) {return reads == before + 1;}
      std::this_thread::yield();
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

  Result cycle()
  {
    if (!readOneCycle()) {return Result::ERROR;}
    return component->write(now, period);
  }

  bool waitForWrites(unsigned expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    while (motor.optimized_writes < expected && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::yield();
    }
    return motor.optimized_writes == expected;
  }

  void logCycle(const char * scenario, Result result, unsigned before) const
  {
    std::cout << "COMMAND_HANDOFF " << scenario << " diagnostics=" << GetParam()
              << " read_ok=" << (hardware->last_read == Result::OK)
              << " write_ok=" << (hardware->last_write == Result::OK)
              << " write_us=" << hardware->last_write_us.load()
              << " wrapper_ok=" << (result == Result::OK)
              << " tx=" << motor.optimized_writes.load() - before
              << " active=" << (component->get_lifecycle_id() == Lifecycle::PRIMARY_STATE_ACTIVE)
              << '\n';
  }

  MotorEmulator motor{true};
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor;
  std::unique_ptr<hardware_interface::HardwareComponent> component;
  ObservedHardware * hardware = nullptr;
  hardware_interface::StateInterface::ConstSharedPtr position_state;
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands;
  const rclcpp::Time now{0};
  const rclcpp::Duration period = rclcpp::Duration::from_seconds(.001);
};

TEST_P(CommandHandoff, OneBusyCommandSkipsWholeFrameAndReprimesRead)
{
  const unsigned before = motor.optimized_writes.load();
  const auto last_payload = motor.lastOptimizedCommand();
  ASSERT_TRUE(commands[0]->set_value(5.0));
  Result contended;
  {
    std::unique_lock writer(commands[1]->get_mutex());
    contended = cycle();
  }
  logCycle("single_busy", contended, before);
  ASSERT_EQ(contended, Result::OK);
  EXPECT_GE(hardware->last_write_us.load(), 50);
  ASSERT_EQ(motor.optimized_writes, before);
  EXPECT_EQ(motor.lastOptimizedCommand(), last_payload);
  ASSERT_EQ(component->get_lifecycle_id(), Lifecycle::PRIMARY_STATE_ACTIVE);

  const auto last_sample = position_state->get_optional();
  ASSERT_TRUE(last_sample.has_value());
  motor.position = 2800;
  ASSERT_TRUE(commands[0]->set_value(2.0));
  ASSERT_TRUE(commands[1]->set_value(6.0));
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 1));
  EXPECT_EQ(position_state->get_optional(), last_sample);
  EXPECT_EQ(motor.lastOptimizedCommand(), (std::vector<uint8_t>{200, 0, 60, 0}));
  logCycle("reprimes_with_latest", Result::OK, before);
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 2));
  const auto fresh_position = position_state->get_optional();
  ASSERT_TRUE(fresh_position.has_value());
  EXPECT_NE(fresh_position, last_sample);
  logCycle("fresh_state_resumed", Result::OK, before);
}

TEST_P(CommandHandoff, SecondConsecutiveBusyCommandFailsWithoutSending)
{
  const unsigned before = motor.optimized_writes.load();
  std::unique_lock writer(commands[1]->get_mutex());
  const auto first = cycle();
  logCycle("persistent_first", first, before);
  ASSERT_EQ(first, Result::OK);
  const auto second = cycle();
  logCycle("persistent_second", second, before);
  EXPECT_EQ(second, Result::ERROR);
  EXPECT_EQ(motor.optimized_writes, before);
  EXPECT_EQ(component->get_lifecycle_id(), Lifecycle::PRIMARY_STATE_UNCONFIGURED);
}

TEST_P(CommandHandoff, SharedCommandReaderDoesNotDelayTheFrame)
{
  const unsigned before = motor.optimized_writes.load();
  hardware_interface::LoanedCommandInterface proportional(commands[1], nullptr);
  ASSERT_TRUE(commands[0]->set_value(2.0));
  ASSERT_TRUE(proportional.set_value(6.0));
  {
    std::shared_lock reader(commands[1]->get_mutex());
    auto writer = std::async(std::launch::async, [&]() {return proportional.set_value(8.0);});
    EXPECT_FALSE(writer.get());
    ASSERT_EQ(cycle(), Result::OK);
    ASSERT_TRUE(waitForWrites(before + 1));
  }
  logCycle("shared_command_reader", Result::OK, before);
  EXPECT_EQ(motor.lastOptimizedCommand(), (std::vector<uint8_t>{200, 0, 60, 0}));
  EXPECT_EQ(component->get_lifecycle_id(), Lifecycle::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(proportional.set_value(8.0));
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 2));
  EXPECT_EQ(motor.lastOptimizedCommand(), (std::vector<uint8_t>{200, 0, 80, 0}));
  logCycle("command_writer_resumed", Result::OK, before);
}

TEST_P(CommandHandoff, PausedControllerUpdateExposesTheTwoHandleBoundary)
{
  hardware_interface::LoanedCommandInterface feedforward(commands[0], nullptr);
  hardware_interface::LoanedCommandInterface proportional(commands[1], nullptr);
  const unsigned before = motor.optimized_writes.load();
  ASSERT_TRUE(feedforward.set_value(1.0));
  ASSERT_TRUE(proportional.set_value(3.0));
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 1));
  EXPECT_EQ(motor.lastOptimizedCommand(), (std::vector<uint8_t>{100, 0, 30, 0}));

  // Pause the producer between its two successful handle writes while DHI runs.
  ASSERT_TRUE(feedforward.set_value(2.0));
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 2));
  EXPECT_EQ(motor.lastOptimizedCommand(), (std::vector<uint8_t>{200, 0, 30, 0}));
  logCycle("controller_between_setters", Result::OK, before);

  ASSERT_TRUE(proportional.set_value(6.0));
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 3));
  EXPECT_EQ(motor.lastOptimizedCommand(), (std::vector<uint8_t>{200, 0, 60, 0}));
}

TEST_P(CommandHandoff, StateObservationDoesNotRejectTheCommandFrame)
{
  const unsigned before = motor.optimized_writes.load();
  const auto sample = position_state->get_optional();
  motor.position = 2800;
  Result observed;
  {
    std::shared_lock reader(position_state->get_mutex());
    observed = cycle();
  }
  ASSERT_TRUE(waitForWrites(before + 1));
  logCycle("state_observer", observed, before);
  EXPECT_EQ(observed, Result::OK);
  EXPECT_EQ(position_state->get_optional(), sample);
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 2));
  EXPECT_NE(position_state->get_optional(), sample);
}

TEST_P(CommandHandoff, RealResponseLossReachesExistingFiveHundredMillisecondDeadline)
{
  // Prime once while the last good reply is queued, so the next read sees loss.
  motor.drop_optimized = true;
  const unsigned before = motor.optimized_writes.load();
  ASSERT_EQ(cycle(), Result::OK);
  ASSERT_TRUE(waitForWrites(before + 1));
  const unsigned first_silent = motor.optimized_writes.load();
  for (unsigned tick = 1; tick <= 500; ++tick) {
    ASSERT_TRUE(readOneCycle()) << tick;
    ASSERT_EQ(hardware->last_read.load(), tick < 500 ? Result::OK : Result::ERROR) << tick;
    if (tick < 500) {
      EXPECT_EQ(component->write(now, period), Result::OK);
    }
  }
  std::cout   << "COMMAND_HANDOFF response_loss diagnostics=" << GetParam()
              << " read_error_ms=500 tx_after_first_silent="
              << motor.optimized_writes.load() - first_silent
              << '\n';
}

INSTANTIATE_TEST_SUITE_P(WithAndWithoutDiagnostics, CommandHandoff, testing::Values(false, true));

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
