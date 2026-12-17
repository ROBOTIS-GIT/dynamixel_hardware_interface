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

#include <array>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "dynamixel_hardware_interface/dynamixel_hardware_interface.hpp"

namespace diag = dynamixel_hardware_interface::diagnostics;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using namespace std::chrono_literals;

namespace
{
const std::vector<diag::DeviceIdentity> identities{{200, 21, "joint_a"}, {201, 21, "joint_b"}};
std::string field(const Status & status, const std::string & key)
{
  for (const auto & item : status.values) {
    if (item.key == key) {return item.value;}
  }
  return "MISSING";
}
auto message(diag::HealthChannel & channel, int64_t now = 1000)
{
  diag::HealthFrame frame;
  EXPECT_TRUE(channel.take(frame));
  return diag::makeDiagnostics(frame, "mock", "mock_bus", identities, now, 500);
}
}  // namespace

TEST(HealthChannel, PrimingIsNotASample)
{
  diag::HealthChannel channel(2);
  double code = 0;
  channel.bind(0, &code, nullptr);
  channel.phase(diag::Phase::Running, 100);
  channel.read(0, false, 1000);
  auto result = message(channel);
  EXPECT_NE(result.status[0].level, Status::OK);
  EXPECT_EQ(result.status[1].level, Status::STALE);
  EXPECT_EQ(field(result.status[1], "sample_received"), "false");
}

TEST(HealthChannel, ImuFreshnessUsesSensorCountNotTransportOrFaultSequence)
{
  diag::HealthChannel channel(2);
  double hw = 0, count = 10, sequence = 20, validity = 1023, latched = 0;
  double orientation = 9, gyro_cal = 129;
  channel.bind(0, nullptr, &hw);
  channel.bindImu(0, &count, &sequence, &validity, &latched, &orientation, &gyro_cal);
  channel.read(0, true, 0);
  auto result = message(channel, 0);
  EXPECT_EQ(result.status[1].level, Status::WARN);
  count++;
  channel.read(0, true, 100);
  result = message(channel, 100);
  EXPECT_EQ(result.status[1].level, Status::OK);
  EXPECT_EQ(field(result.status[1], "source_freshness"), "fresh");
  sequence++;
  channel.read(0, true, 1000);
  result = message(channel, 1000);
  EXPECT_EQ(field(result.status[1], "sample_fresh"), "true");
  EXPECT_EQ(field(result.status[1], "source_freshness"), "not_fresh");
  EXPECT_EQ(result.status[1].level, Status::ERROR);
  hw = 4; latched = 2; validity = 0;
  channel.read(0, true, 1100);
  EXPECT_EQ(field(message(channel, 1100).status[1], "hardware_error_status"), "4");
  hw = 0; validity = 1023; count++;
  channel.read(0, true, 1200);
  result = message(channel, 1200);
  EXPECT_EQ(result.status[1].level, Status::OK);
  EXPECT_EQ(field(result.status[1], "imu_latched_fault_flags"), "2");
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "1");
  count++;
  channel.read(-7, false, 1300, true, -3002);
  result = message(channel, 1300);
  EXPECT_EQ(result.status[1].level, Status::STALE);
  EXPECT_EQ(field(result.status[1], "imu_sample_count"), "12");
  channel.read(0, false, 1350);
  EXPECT_EQ(field(message(channel, 1350).status[1], "imu_sample_count"), "12");
  channel.read(0, true, 1400);
  EXPECT_EQ(message(channel, 1400).status[1].level, Status::OK);
}

TEST(HealthChannel, ImuWrapRestartInvalidAndCalibrationAreDistinct)
{
  diag::HealthChannel channel(2);
  double hw = 0, count = UINT32_MAX, validity = 1023, gyro_cal = 129, orientation = 9;
  channel.bind(0, nullptr, &hw);
  channel.bindImu(0, &count, nullptr, &validity, nullptr, &orientation, &gyro_cal);
  channel.read(0, true, 0);
  count = 0;
  channel.read(0, true, 100);
  auto result = message(channel, 100);
  EXPECT_EQ(result.status[1].level, Status::OK);
  EXPECT_EQ(field(result.status[1], "imu_counter_restarts"), "0");
  count = 100;
  channel.read(0, true, 200);
  count = 0;
  channel.read(0, true, 300);
  result = message(channel, 300);
  EXPECT_EQ(result.status[1].level, Status::WARN);
  EXPECT_EQ(field(result.status[1], "imu_counter_restarts"), "1");
  count = 1; gyro_cal = 2;
  channel.read(0, true, 400);
  result = message(channel, 400);
  EXPECT_EQ(result.status[1].message, "IMU gyro calibration in progress");
  count = 2; gyro_cal = 129; validity = 1;
  channel.read(0, true, 450);
  EXPECT_EQ(message(channel, 450).status[1].level, Status::WARN);
  orientation = 41; validity = 1023; count = 3;
  channel.read(0, true, 455);
  EXPECT_EQ(message(channel, 455).status[1].message, "IMU initializing or reacquiring attitude");
  orientation = 9;
  validity = std::numeric_limits<double>::quiet_NaN();
  channel.read(0, true, 460);
  EXPECT_EQ(message(channel, 460).status[1].level, Status::ERROR);
  validity = 1023; count = static_cast<double>(UINT32_MAX) + 1;
  channel.read(0, true, 470);
  EXPECT_EQ(message(channel, 470).status[1].level, Status::ERROR);
  count = 3;
  channel.read(0, true, 480);
  EXPECT_EQ(message(channel, 480).status[1].level, Status::WARN);
  count = 4;
  channel.read(0, true, 490);
  EXPECT_EQ(message(channel, 490).status[1].level, Status::OK);
  channel.phase(diag::Phase::Inactive, 500);
  EXPECT_EQ(message(channel, 500).status[1].level, Status::STALE);
  channel.phase(diag::Phase::Running, 1000);
  channel.read(0, true, 1000);
  EXPECT_EQ(message(channel, 1000).status[1].level, Status::ERROR);
}

TEST(HealthChannel, FaultIdentityRecoveryAndLastFaultSurviveSlowConsumer)
{
  diag::HealthChannel channel(2);
  double code = 4;
  double healthy = 0;
  channel.bind(0, &code, nullptr);
  channel.bind(1, &healthy, nullptr);
  channel.read(0, true, 1000);
  auto result = message(channel);
  EXPECT_EQ(result.status[1].level, Status::ERROR);
  EXPECT_EQ(result.status[2].level, Status::OK);
  EXPECT_EQ(result.status[1].name, "mock/dxl/200/21");
  EXPECT_EQ(result.status[2].name, "mock/dxl/201/21");
  code = 0;
  for (int i = 0; i < 10000; ++i) {
    channel.read(0, true, 1000);
                                                               }
  result = message(channel);
  EXPECT_EQ(result.status[1].level, Status::OK);
  EXPECT_EQ(field(result.status[1], "fault_changes"), "1");
  EXPECT_EQ(field(result.status[1], "last_error_code"), "4");
  code = 9;
  channel.read(0, true, 1000);
  result = message(channel);
  EXPECT_EQ(result.status[1].level, Status::ERROR);
  EXPECT_EQ(field(result.status[1], "error_code"), "9");
}

TEST(HealthChannel, FaultEpisodesAndClearancesSurviveSlowConsumer)
{
  diag::HealthChannel channel(2);
  double code = 0;
  channel.bind(0, &code, nullptr);
  channel.read(0, true, 0);
  auto result = message(channel, 0);
  EXPECT_EQ(field(result.status[1], "fault_occurrences"), "0");
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "0");
  EXPECT_EQ(field(result.status[1], "last_fault_started_age_ms"), "-1");
  EXPECT_EQ(field(result.status[1], "last_fault_cleared_age_ms"), "-1");
  code = 4;
  channel.read(0, true, 10000000);
  channel.read(0, true, 20000000);
  code = 8;
  channel.read(0, true, 30000000);
  result = message(channel, 30000000);
  EXPECT_EQ(field(result.status[1], "fault_occurrences"), "1");
  EXPECT_EQ(field(result.status[1], "last_fault_started_age_ms"), "20");
  EXPECT_EQ(field(result.status[1], "last_fault_age_ms"), "0");
  code = 0;
  channel.read(0, true, 40000000);
  code = 4;
  channel.read(0, true, 50000000);
  code = 0;
  channel.read(0, true, 60000000);
  result = message(channel, 70000000);
  EXPECT_EQ(field(result.status[1], "fault_occurrences"), "2");
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "2");
  EXPECT_EQ(field(result.status[1], "last_fault_started_age_ms"), "20");
  EXPECT_EQ(field(result.status[1], "last_fault_cleared_age_ms"), "10");
  EXPECT_EQ(field(result.status[1], "fault_changes"), "3");
  EXPECT_EQ(field(result.status[1], "last_error_code"), "4");
}

TEST(HealthChannel, FaultClearanceRequiresConfirmedReadNotPrimingOrCommunicationRecovery)
{
  diag::HealthChannel channel(2);
  double code = 4;
  channel.bind(0, &code, nullptr);
  channel.read(0, true, 0);
  code = 0;
  channel.read(-7, false, 1000000);
  channel.read(0, false, 2000000);
  channel.write({0}, 3000000);
  auto result = message(channel, 4000000);
  EXPECT_EQ(field(result.status[1], "fault_occurrences"), "1");
  EXPECT_EQ(field(result.status[1], "last_fault_started_age_ms"), "4");
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "0");
  EXPECT_EQ(field(result.status[1], "last_fault_cleared_age_ms"), "-1");
  EXPECT_EQ(field(result.status[1], "sample_fresh"), "false");
  channel.read(0, true, 5000000);
  channel.read(0, true, 6000000);
  result = message(channel, 6000000);
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "1");
  EXPECT_EQ(field(result.status[1], "last_fault_cleared_age_ms"), "1");
}

TEST(HealthChannel, FaultEpisodeIncludesAllConfiguredRegistersAndInvalidValues)
{
  diag::HealthChannel channel(2);
  double code = 0, hardware = 4, estop = 0;
  channel.bind(0, &code, &hardware, true, &estop);
  channel.read(0, true, 0);
  hardware = 0;
  estop = 1;
  channel.read(0, true, 1000000);
  estop = 0;
  code = std::numeric_limits<double>::quiet_NaN();
  channel.read(0, true, 2000000);
  auto result = message(channel, 2000000);
  EXPECT_EQ(field(result.status[1], "fault_occurrences"), "1");
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "0");
  EXPECT_EQ(field(result.status[1], "invalid_value"), "true");
  code = 0;
  channel.read(0, true, 3000000);
  result = message(channel, 3000000);
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "1");
  EXPECT_EQ(result.status[1].level, Status::OK);
  diag::HealthChannel restarted(2);
  restarted.bind(0, &code, &hardware, true, &estop);
  restarted.read(0, true, 4000000);
  EXPECT_EQ(field(message(restarted, 4000000).status[1], "fault_occurrences"), "0");
}

TEST(HealthChannel, RebindingOrMissingRegistersDoNotInventFaultClearance)
{
  diag::HealthChannel channel(2);
  double code = 4;
  channel.bind(0, &code, nullptr);
  channel.read(0, true, 1000000);
  channel.bind(0, nullptr, nullptr);
  channel.read(0, true, 2000000);
  auto result = message(channel, 2000000);
  EXPECT_EQ(field(result.status[1], "fault_occurrences"), "1");
  EXPECT_EQ(field(result.status[1], "fault_clearances"), "0");
  EXPECT_EQ(result.status[1].level, Status::WARN);
  code = 0;
  channel.bind(0, &code, nullptr);
  channel.read(0, true, 3000000);
  EXPECT_EQ(field(message(channel, 3000000).status[1], "fault_clearances"), "0");
  channel.bind(1, &code, nullptr, false);  // Not part of a received read group.
  code = 4;
  channel.read(0, true, 4000000);
  result = message(channel, 4000000);
  EXPECT_EQ(field(result.status[1], "fault_occurrences"), "2");
  EXPECT_EQ(field(result.status[2], "fault_occurrences"), "0");
}

TEST(HealthChannel, GroupFailureDoesNotInventAnIndividualCommunicationFailure)
{
  diag::HealthChannel channel(2);
  double code = 0;
  channel.bind(0, &code, nullptr);
  channel.bind(1, &code, nullptr);
  channel.read(0, true, 1000);
  code = 99;
  channel.read(-7, false, 1100);
  auto result = message(channel, 1100);
  EXPECT_EQ(result.status[0].level, Status::ERROR);
  for (std::size_t i = 1; i < 3; ++i) {
    EXPECT_EQ(result.status[i].level, Status::STALE);
    EXPECT_EQ(field(result.status[i], "error_code"), "0");
    EXPECT_EQ(field(result.status[i], "sample_fresh"), "false");
  }
}

TEST(HealthChannel, StaleMissingRegistersAndUnboundDeviceAreNotHealthy)
{
  diag::HealthChannel channel(2);
  channel.bind(0, nullptr, nullptr);
  channel.read(0, true, 1000);
  diag::HealthFrame frame;
  ASSERT_TRUE(channel.take(frame));
  auto result = diag::makeDiagnostics(frame, "mock", "bus", identities, 1000, 500);
  EXPECT_EQ(result.status[1].level, Status::WARN);
  EXPECT_EQ(result.status[2].level, Status::STALE);
  result = diag::makeDiagnostics(frame, "mock", "bus", identities, 1600, 500);
  EXPECT_EQ(result.status[1].level, Status::STALE);
}

TEST(HealthChannel, PrimingAfterFailureDoesNotClaimRecovery)
{
  diag::HealthChannel channel(2);
  double code = 0;
  channel.bind(0, &code, nullptr);
  channel.read(0, true, 1000);
  channel.read(-7, false, 1100);
  channel.read(0, false, 1200);
  auto result = message(channel, 1200);
  EXPECT_EQ(result.status[0].level, Status::ERROR);
  EXPECT_EQ(result.status[1].level, Status::STALE);
  channel.read(0, true, 1300);
  result = message(channel, 1300);
  EXPECT_EQ(result.status[1].level, Status::OK);
}

TEST(HealthChannel, StartupFailureNamesOnlyTheAttemptedDevice)
{
  diag::HealthChannel channel(2);
  channel.stage({diag::Stage::DeviceInit, 201, 21, -5}, 1000);
  channel.phase(diag::Phase::Failed, 1000);
  auto result = message(channel);
  EXPECT_EQ(result.status[0].level, Status::ERROR);
  EXPECT_EQ(result.status[1].level, Status::STALE);
  EXPECT_EQ(result.status[2].level, Status::ERROR);
  EXPECT_EQ(field(result.status[0], "target_comm_id"), "201");
  EXPECT_EQ(field(result.status[0], "stage_result"), "-5");
}

TEST(HealthChannel, InvalidRegisterAndWriteFailure)
{
  diag::HealthChannel channel(2);
  double code = std::numeric_limits<double>::quiet_NaN();
  channel.bind(0, &code, nullptr);
  channel.read(0, true, 1000);
  EXPECT_EQ(message(channel).status[1].level, Status::ERROR);
  channel.write({-6}, 1000);
  auto result = message(channel);
  EXPECT_EQ(result.status[0].level, Status::ERROR);
  EXPECT_EQ(field(result.status[0], "write_failures"), "1");
  EXPECT_THROW(diag::HealthChannel(33), std::invalid_argument);
}

TEST(LatestFrame, ConcurrentFramesAreCoherentAndFinalFrameIsDelivered)
{
  struct Payload {uint64_t sequence{0}; std::array<uint64_t, 128> words{};};
  diag::LatestFrame<Payload> mailbox;
  std::atomic<bool> done{false};
  constexpr uint64_t count = 200000;
  std::thread producer([&]() {
      Payload value;
      for (uint64_t i = 1; i <= count; ++i) {
        value.sequence = i;
        value.words.fill(i);
        mailbox.put(value);
      }
      done.store(true, std::memory_order_release);
    });
  uint64_t last = 0;
  bool coherent = true;
  bool ordered = true;
  Payload result;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (last < count && std::chrono::steady_clock::now() < deadline) {
    if (mailbox.take(result)) {
      ordered &= result.sequence > last;
      for (auto word : result.words) {
        coherent &= word == result.sequence;
      }
      last = result.sequence;
    } else if (!done.load(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
  }
  producer.join();
  EXPECT_TRUE(coherent);
  EXPECT_TRUE(ordered);
  EXPECT_EQ(last, count);
}

TEST(HealthChannel, CountersAndSdkEvidenceDistinguishPrimingFromReceivedSamples)
{
  diag::HealthChannel channel(1);
  double code = 0;
  channel.bind(0, &code, nullptr);
  channel.read(0, false, 100);
  EXPECT_EQ(channel.ownerSnapshot().devices[0].samples, 0U);
  EXPECT_FALSE(channel.ownerSnapshot().read_sdk_valid);
  channel.read(-7, false, 200, true, -3001);
  channel.read(0, false, 300);
  EXPECT_EQ(channel.ownerSnapshot().read_result, -7);
  EXPECT_EQ(channel.ownerSnapshot().devices[0].samples, 0U);
  EXPECT_FALSE(channel.ownerSnapshot().read_sdk_valid);
  channel.read(0, true, 400, true, 0);
  channel.write({-6, true, -1001}, 400);
  const auto frame = channel.ownerSnapshot();
  EXPECT_EQ(frame.devices[0].samples, 1U);
  EXPECT_EQ(frame.read_calls, 4U);
  EXPECT_EQ(frame.read_failures, 1U);
  EXPECT_EQ(frame.write_calls, 1U);
  EXPECT_TRUE(frame.read_sdk_valid);
  EXPECT_EQ(frame.read_sdk_result, 0);
  EXPECT_EQ(frame.write_sdk_result, -1001);
  EXPECT_EQ(frame.last_read_error, -7);
  EXPECT_EQ(frame.last_read_error_sdk, -3001);
  EXPECT_TRUE(frame.last_read_error_sdk_valid);
  channel.write({0, true, 0}, 500);
  EXPECT_EQ(channel.ownerSnapshot().last_write_error_sdk, -1001);
}

TEST(HealthChannel, EstopIsRetainedAcrossRecoveryAndInvalidFlagsAreRejected)
{
  diag::HealthChannel channel(2);
  double code = 0, estop = 1;
  channel.bind(0, &code, nullptr, true, &estop);
  channel.read(0, true, 1000);
  auto result = message(channel);
  EXPECT_EQ(result.status[1].level, Status::ERROR);
  EXPECT_EQ(field(result.status[1], "estop_active"), "1");
  estop = 0;
  channel.read(0, true, 1000);
  result = message(channel);
  EXPECT_EQ(result.status[1].level, Status::OK);
  EXPECT_EQ(field(result.status[1], "last_estop_active"), "1");
  EXPECT_EQ(field(result.status[1], "fault_changes"), "1");
  estop = 2;
  channel.read(0, true, 1000);
  result = message(channel);
  EXPECT_EQ(field(result.status[1], "invalid_value"), "true");
}

class RosDiagnostics : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(RosDiagnostics, PublishesActualTopicFrom1khzProducerAndBecomesStale)
{
  auto node = std::make_shared<rclcpp::Node>("diagnostics_integration_test");
  diag::HealthChannel channel(2);
  double code = 0;
  double healthy = 0;
  channel.bind(0, &code, nullptr);
  channel.bind(1, &healthy, nullptr);
  channel.setFirmwareVersion(0, 49);
  bool saw_healthy = false;
  bool saw_fault = false;
  bool saw_group_failure = false;
  bool saw_stale = false;
  std::string session;
  uint64_t publication = 0;
  auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(10),
    [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr & msg) {
      if (msg->status.size() != 3 || msg->status[0].name != "integration/bus") {return;}
      EXPECT_EQ(field(msg->status[1], "diagnostics_schema"), "2");
      EXPECT_EQ(field(msg->status[1], "firmware_version"), "49");
      EXPECT_EQ(field(msg->status[2], "firmware_version"), "MISSING");
      const auto current_session = field(msg->status[1], "producer_session");
      EXPECT_NE(current_session, "MISSING");
      if (session.empty()) {session = current_session;}
      EXPECT_EQ(session, current_session);
      const auto current_publication = std::stoull(field(msg->status[1], "publication_sequence"));
      EXPECT_GT(current_publication, publication);
      publication = current_publication;
      saw_healthy |= msg->status[1].level == Status::OK;
      saw_fault |= msg->status[1].level == Status::ERROR &&
      field(msg->status[1], "error_code") == "4" && msg->status[2].level == Status::OK;
      saw_group_failure |= field(msg->status[0], "read_dhi_result") == "-7";
      saw_stale |= msg->status[1].message == "STALE: last known values only";
    });
  diag::DiagnosticReporter reporter(node, channel, "integration", "mock_bus", identities, 5, 200);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread producer([&]() {
      channel.phase(diag::Phase::Running, diag::steadyNowNs());
      auto next = std::chrono::steady_clock::now();
      for (int i = 0; i < 3000; ++i) {
        code = (i >= 1000 && i < 1800) ? 4 : 0;
        const bool failure = i >= 1800 && i < 2500;
        channel.read(failure ? -7 : 0, !failure, diag::steadyNowNs());
        next += 1ms;
        std::this_thread::sleep_until(next);
      }
    });
  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while (std::chrono::steady_clock::now() < deadline) {executor.spin_once(20ms);}
  producer.join();
  EXPECT_TRUE(saw_healthy);
  EXPECT_TRUE(saw_fault);
  EXPECT_TRUE(saw_group_failure);
  EXPECT_TRUE(saw_stale);
}

TEST_F(RosDiagnostics, ActualDhiReportsPortFailureBeforeAnyControllerStarts)
{
  auto observer = std::make_shared<rclcpp::Node>("startup_observer_test");
  bool saw_port_failure = false;
  auto subscription = observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(1).reliable().transient_local(),
    [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr & msg) {
      if (msg->status.empty() || msg->status[0].name != "startup_test/bus") {return;}
      saw_port_failure |= msg->status[0].level == Status::ERROR &&
      field(msg->status[0], "phase") == "FAILED" &&
      field(msg->status[0], "response_evidence_enabled") == "true" &&
      field(msg->status[0], "response_evidence_supported") == "false" &&
      field(msg->status[0], "failure_origin") == "startup" &&
      field(msg->status[0], "stage") == "port" &&
      field(msg->status[0], "stage_result") == "-2" && msg->status.size() == 2 &&
      field(msg->status[1], "device_name") == "hat,hat_led";
    });
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(observer);
  hardware_interface::HardwareComponentParams params;
  params.clock = observer->get_clock();
  params.executor = executor;
  params.hardware_info.name = "startup_test";
  params.hardware_info.type = "system";
  params.hardware_info.hardware_parameters = {
    {"diagnostics_enabled", "True"}, {"diagnostics_response_evidence_enabled", "True"},
    {"number_of_joints", "0"},
    {"number_of_transmissions", "0"}, {"port_name", "/dev/dhi_diagnostics_nonexistent_test_port"},
    {"baud_rate", "1000000"}, {"dynamixel_model_folder", "/param/dxl_model"}};
  hardware_interface::ComponentInfo sensor;
  sensor.name = "hat";
  sensor.parameters = {{"ID", "201"}, {"type", "sensor"}};
  hardware_interface::ComponentInfo controller;
  controller.name = "hat_led";
  controller.parameters = {{"ID", "201"}, {"type", "controller"}};
  params.hardware_info.gpios = {sensor, controller};
  dynamixel_hardware_interface::DynamixelHardware hardware;
  EXPECT_EQ(hardware.init(params), hardware_interface::CallbackReturn::ERROR);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!saw_port_failure && std::chrono::steady_clock::now() < deadline) {
    executor->spin_once(20ms);
  }
  EXPECT_TRUE(saw_port_failure);
}

TEST_F(RosDiagnostics, RejectsInvalidReporterConfiguration)
{
  auto node = std::make_shared<rclcpp::Node>("diagnostics_configuration_test");
  diag::HealthChannel channel(2);
  EXPECT_THROW(
    diag::DiagnosticReporter(node, channel, "mock", "bus", identities, 0, 500),
    std::invalid_argument);
  EXPECT_THROW(
    diag::DiagnosticReporter(
      node, channel, "mock", "bus", identities, 5, std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
}

TEST_F(RosDiagnostics, MissingModelFileReturnsErrorWithoutExiting)
{
  auto node = std::make_shared<rclcpp::Node>("missing_model_test");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  params.hardware_info.name = "missing_model_hardware";
  params.hardware_info.type = "system";
  params.hardware_info.hardware_parameters = {
    {"diagnostics_enabled", "true"}, {"number_of_joints", "0"},
    {"number_of_transmissions", "0"}, {"port_name", "/dev/dhi_diagnostics_nonexistent_test_port"},
    {"baud_rate", "1000000"}, {"dynamixel_model_folder", "/nonexistent_diagnostic_model_dir"}};
  bool saw_failure = false;
  auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(1).reliable().transient_local(),
    [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr & msg) {
      if (msg->status.empty() || msg->status[0].name != "missing_model_hardware/bus") {return;}
      saw_failure |= msg->status[0].level == Status::ERROR &&
      field(msg->status[0], "stage") == "models" &&
      field(msg->status[0], "failure_detail").find("Cannot find DXL model list") !=
      std::string::npos;
    });
  executor->add_node(node);
  dynamixel_hardware_interface::DynamixelHardware hardware;
  EXPECT_EQ(hardware.init(params), hardware_interface::CallbackReturn::ERROR);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!saw_failure && std::chrono::steady_clock::now() < deadline) {
    executor->spin_once(20ms);
  }
  EXPECT_TRUE(saw_failure);
}

namespace
{
class JournalDirectory
{
public:
  JournalDirectory()
  : path(std::filesystem::temp_directory_path() /
      ("dhi-journal-test-" + std::to_string(diag::steadyNowNs()))) {}
  ~JournalDirectory()
  {
    std::error_code ignored;
    std::filesystem::remove_all(path, ignored);
  }
  std::filesystem::path path;
};
}  // namespace

TEST_F(RosDiagnostics, JournalReplaysDeviceFailureAfterWriterDestruction)
{
  JournalDirectory directory;
  std::filesystem::path record_path;
  {
    diag::StartupJournal journal(directory.path.string(), "run-1", "arm/left");
    record_path = journal.path();
    diag::HealthChannel channel(2);
    channel.stage({diag::Stage::DeviceInit, 201, 21, -16}, diag::steadyNowNs());
    channel.phase(diag::Phase::Failed, diag::steadyNowNs());
    journal.record(channel.ownerSnapshot(), "mock-port", identities);
  }
  const auto record = diag::readStartupRecord(record_path);
  const auto now_ns = std::stoll(field(record.status[0], "recorded_at_unix_ns")) + 1000000000;
  const auto status = diag::replayStartupRecord(record, "run-1", now_ns, 100ms);
  EXPECT_EQ(status.level, Status::ERROR);
  EXPECT_EQ(status.name, "dhi_startup/arm/left");
  EXPECT_EQ(field(status, "target_id"), "21");
  EXPECT_EQ(field(status, "target_comm_id"), "201");
  EXPECT_EQ(field(status, "stage_result"), "-16");
  EXPECT_EQ(field(status, "record_age_ms"), "1000");
  EXPECT_THROW(diag::replayStartupRecord(record, "different-run", now_ns, 1us),
    std::runtime_error);
}

TEST_F(RosDiagnostics, JournalDistinguishesIncompleteAttemptAndSuccessfulInitialization)
{
  JournalDirectory directory;
  diag::StartupJournal journal(directory.path.string(), "run-2", "arm");
  diag::HealthChannel channel(2);
  journal.record(channel.ownerSnapshot(), "mock-port", identities);
  auto record = diag::readStartupRecord(journal.path());
  const auto attempt = field(record.status[0], "attempt_id");
  const auto stamp = std::stoll(field(record.status[0], "recorded_at_unix_ns"));
  EXPECT_EQ(diag::replayStartupRecord(record, "run-2", stamp, 1us).level, Status::WARN);
  EXPECT_EQ(diag::replayStartupRecord(record, "run-2", stamp + 2000, 1us).level, Status::STALE);
  channel.phase(diag::Phase::Ready, diag::steadyNowNs());
  journal.record(channel.ownerSnapshot(), "mock-port", identities);
  record = diag::readStartupRecord(journal.path());
  auto status = diag::replayStartupRecord(record, "run-2", stamp + 2000, 1us);
  EXPECT_EQ(status.level, Status::OK);
  EXPECT_EQ(field(status, "attempt_id"), attempt);
  EXPECT_NE(field(status, "report_scope").find("not live hardware health"), std::string::npos);
  EXPECT_EQ(field(record.status[1], "sample_fresh"), "false");
  diag::StartupJournal retry(directory.path.string(), "run-2", "arm");
  channel.phase(diag::Phase::Initializing, diag::steadyNowNs());
  retry.record(channel.ownerSnapshot(), "mock-port", identities);
  record = diag::readStartupRecord(retry.path());
  EXPECT_NE(field(record.status[0], "attempt_id"), attempt);
  EXPECT_EQ(field(record.status[0], "phase"), "INITIALIZING");
}

TEST_F(RosDiagnostics, JournalRejectsInvalidPathsAndCorruptedRecords)
{
  JournalDirectory directory;
  EXPECT_THROW(diag::StartupJournal("relative", "run", "arm"), std::invalid_argument);
  EXPECT_THROW(diag::StartupJournal(directory.path.string(), "../run", "arm"),
    std::invalid_argument);
  EXPECT_THROW(diag::StartupJournal(directory.path.string(), "", "arm"), std::invalid_argument);
  diag::StartupJournal journal(directory.path.string(), "run", "arm");
  {std::ofstream corrupt(journal.path()); corrupt << "broken";}
  EXPECT_THROW(diag::readStartupRecord(journal.path()), std::exception);
  const auto blocker = directory.path / "regular-file";
  {std::ofstream file(blocker); file << "block";}
  EXPECT_THROW(diag::StartupJournal(blocker.string(), "run", "arm"),
    std::filesystem::filesystem_error);
}

TEST_F(RosDiagnostics, JournalReaderNeverSeesPartiallyReplacedFile)
{
  JournalDirectory directory;
  diag::StartupJournal journal(directory.path.string(), "run", "arm");
  diag::HealthChannel channel(2);
  journal.record(channel.ownerSnapshot(), "mock-port", identities);
  std::atomic<bool> done{false};
  std::atomic<unsigned> reads{0};
  bool coherent = true;
  std::thread reader([&]() {
      while (!done.load(std::memory_order_acquire)) {
        try {
          const auto record = diag::readStartupRecord(journal.path());
          coherent &= record.status.size() == 3 && field(record.status[0], "run_id") == "run";
          ++reads;
        } catch (...) {
          coherent = false;
        }
      }
    });
  for (int i = 0; i < 50; ++i) {
    channel.stage({diag::Stage::DeviceInit, 201, 21, -16}, diag::steadyNowNs());
    channel.phase(i % 2 ? diag::Phase::Ready : diag::Phase::Failed, diag::steadyNowNs());
    journal.record(channel.ownerSnapshot(), "mock-port", identities);
  }
  done.store(true, std::memory_order_release);
  reader.join();
  EXPECT_TRUE(coherent);
  EXPECT_GT(reads.load(), 0U);
}

TEST_F(RosDiagnostics, ActualDhiFailureSurvivesImmediateHardwareDestruction)
{
  JournalDirectory directory;
  auto node = std::make_shared<rclcpp::Node>("journal_port_failure_test");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  params.hardware_info.name = "journal_port_failure";
  params.hardware_info.type = "system";
  params.hardware_info.hardware_parameters = {
    {"diagnostics_enabled", "true"}, {"number_of_joints", "0"},
    {"number_of_transmissions", "0"}, {"port_name", "/dev/dhi_diagnostics_nonexistent_test_port"},
    {"baud_rate", "1000000"}, {"dynamixel_model_folder", "/param/dxl_model"},
    {"diagnostics_device_scope", "direct_motors"},
    {"diagnostics_startup_directory", directory.path.string()}, {"diagnostics_run_id", "run"}};
  hardware_interface::ComponentInfo gpio;
  gpio.name = "arm_motor";
  gpio.parameters = {{"ID", "1"}, {"type", "dxl"}};
  params.hardware_info.gpios.push_back(gpio);
  for (unsigned id = 1; id <= diag::kMaxDevices; ++id) {
    gpio.name = "finger_" + std::to_string(id);
    gpio.parameters = {{"ID", std::to_string(id)}, {"comm_id", "200"},
      {"type", "virtual_dxl"}, {"model_num", "6002"}};
    params.hardware_info.gpios.push_back(gpio);
  }
  {
    dynamixel_hardware_interface::DynamixelHardware hardware;
    EXPECT_EQ(hardware.init(params), hardware_interface::CallbackReturn::ERROR);
  }
  const auto record = diag::readStartupRecord(
    directory.path / "run" / diag::startupComponentFilename("journal_port_failure"));
  ASSERT_EQ(record.status.size(), 2U);
  EXPECT_EQ(field(record.status[1], "device_name"), "arm_motor");
  EXPECT_EQ(field(record.status[0], "phase"), "FAILED");
  EXPECT_EQ(field(record.status[0], "stage"), "port");
  EXPECT_EQ(field(record.status[0], "stage_result"), "-2");
}

namespace
{
diag::ResponseEvidence actualPartialReply()
{
  diag::ResponseEvidence e; e.generation = 9; e.sequence = 1; e.captured_ns = 100;
  e.sdk_result = -3002; e.received_bytes = 71; e.stored_bytes = 71; e.parser_wait_target = 155;
  e.skip_stuffing = true; e.data_length = 17; e.id_count = 7;
  const uint8_t ids[] = {31, 32, 33, 34, 35, 36, 41}; std::copy(ids, ids + 7, e.ids.begin());
  const std::string hex =
    "fffffd00fe940055001f9afdffff00000000010000a2fd1700000097520020b2000000000000"
    "00000000bb00eeffffff3bd10021a10400000000000001000091042100000098e1";
  for (std::size_t i = 0; i < 71; ++i) {
    e.bytes[i] = static_cast<uint8_t>(std::stoul(hex.substr(i * 2, 2), nullptr, 16));
  }
  return e;
}
}  // namespace
TEST(ResponseEvidence, ActualRobotPartialReplyHasBoundaryButNoFaultVerdict)
{
  auto e = actualPartialReply(); auto r = diag::decodeResponseEvidence(e);
  EXPECT_TRUE(r.valid);EXPECT_EQ(r.last_confirmed, 33);EXPECT_EQ(r.first_unconfirmed, 34);
  EXPECT_EQ(r.confirmed, (std::vector<int>{31, 32, 33}));
  EXPECT_EQ(r.unconfirmed, (std::vector<int>{34, 35, 36, 41}));
}
TEST(ResponseEvidence, CorruptionDoesNotTurnIntoMissingId)
{
  auto e = actualPartialReply(); e.bytes[70] ^= 1;
  auto r = diag::decodeResponseEvidence(e);EXPECT_FALSE(r.valid);EXPECT_EQ(r.first_unconfirmed, -1);
  EXPECT_EQ(r.validation, "prefix_crc_failed");EXPECT_EQ(r.confirmed.size(), 2u);
}
TEST(ResponseEvidence, EmptyTruncatedAndWrongOrderHaveNoBoundary)
{
  auto e = actualPartialReply();e.received_bytes = 0;e.stored_bytes = 0;
  EXPECT_EQ(diag::decodeResponseEvidence(e).kind, "no_response");
  e = actualPartialReply();e.received_bytes = 300;e.stored_bytes = 256;
  EXPECT_EQ(diag::decodeResponseEvidence(e).validation, "snapshot_truncated");
  e = actualPartialReply();e.ids[0] = 30;
  EXPECT_EQ(diag::decodeResponseEvidence(e).validation, "unexpected_id_order");
  e = actualPartialReply();e.ids[1] = 31;
  EXPECT_EQ(diag::decodeResponseEvidence(e).validation, "invalid_metadata");
  e = actualPartialReply();e.skip_stuffing = false;
  EXPECT_EQ(diag::decodeResponseEvidence(e).validation, "unsupported_layout");
}
TEST(ResponseEvidence, PublishesOnlyPairedCurrentEvidenceAndPreservesRuntimeOrigin)
{
  auto e = actualPartialReply();diag::HealthChannel channel(0);
  channel.phase(diag::Phase::Running, 100);
  channel.response(e);channel.responseState(true, true, true, 9, 1);
  channel.read(-7, false, 200, true, -3002);channel.phase(diag::Phase::Failed, 201);
  diag::HealthFrame frame;diag::ResponseEvidence snapshot;ASSERT_TRUE(channel.take(frame));
  ASSERT_TRUE(channel.takeResponse(snapshot));
  auto msg = diag::makeDiagnostics(frame, "right_leg", "port", {}, 300, 500, &snapshot);
  EXPECT_EQ(field(msg.status[0], "first_unconfirmed_response_id"), "34");
  EXPECT_EQ(field(msg.status[0], "failure_origin"), "runtime");
  EXPECT_NE(msg.status[0].message.find("Runtime"), std::string::npos);
  snapshot.generation = 8;
  msg = diag::makeDiagnostics(frame, "right_leg", "port", {}, 300, 500, &snapshot);
  EXPECT_EQ(field(msg.status[0], "response_evidence_current"), "false");
  EXPECT_EQ(field(msg.status[0], "first_unconfirmed_response_id"), "MISSING");
  snapshot.generation = 9;frame.response_evidence_current = false;
  msg = diag::makeDiagnostics(frame, "right_leg", "port", {}, 300, 500, &snapshot);
  EXPECT_EQ(field(msg.status[0], "response_evidence_current"), "false");
}
TEST(ResponseEvidence, StartupFailureKeepsStartupOrigin)
{
  diag::HealthChannel channel(0);channel.phase(diag::Phase::Failed, 10);
  diag::HealthFrame frame;ASSERT_TRUE(channel.take(frame));
  auto msg = diag::makeDiagnostics(frame, "test", "port", {}, 20, 500);
  EXPECT_EQ(field(msg.status[0], "failure_origin"), "startup");
}

TEST(ResponseEvidence, FailureSurvivesPrimingStopAndDelayedReporterUntilActualRx)
{
  const auto evidence = actualPartialReply();
  diag::HealthChannel channel(0);
  channel.phase(diag::Phase::Running, 100);
  channel.response(evidence);
  channel.responseState(true, true, true, 9, 1);
  channel.read(-7, false, 200, true, -3002);
  channel.responseState(true, true, false, 9, 1);
  channel.read(0, false, 210, false, 0);
  channel.phase(diag::Phase::Failed, 220);
  diag::HealthFrame frame;
  diag::ResponseEvidence snapshot;
  ASSERT_TRUE(channel.take(frame));
  ASSERT_TRUE(channel.takeResponse(snapshot));
  EXPECT_EQ(frame.read_result, -7);
  auto msg = diag::makeDiagnostics(frame, "leg", "port", {}, 1000, 500, &snapshot);
  EXPECT_EQ(field(msg.status[0], "response_evidence_current"), "true");
  EXPECT_EQ(field(msg.status[0], "first_unconfirmed_response_id"), "34");
  EXPECT_EQ(field(msg.status[0], "response_evidence_age_ms"), "0");
  EXPECT_EQ(msg.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  channel.phase(diag::Phase::Running, 1100);
  channel.responseState(true, true, false, 9, 1);
  channel.read(0, true, 1200, true, 0);
  ASSERT_TRUE(channel.take(frame));
  msg = diag::makeDiagnostics(frame, "leg", "port", {}, 1300, 500, &snapshot);
  EXPECT_EQ(field(msg.status[0], "response_evidence_current"), "false");
  EXPECT_EQ(field(msg.status[0], "first_unconfirmed_response_id"), "MISSING");
  EXPECT_EQ(frame.read_result, 0);
  channel.responseState(true, true, false, 9, 1);
  channel.read(0, false, 1400);
  EXPECT_FALSE(channel.ownerSnapshot().response_evidence_current);
}

TEST(ResponseEvidence, FailedDecodeDoesNotResolveEvidenceEvenWhenPacketWasReceived)
{
  diag::HealthChannel channel(0);
  channel.responseState(true, true, true, 9, 1);
  channel.responseState(true, true, false, 9, 1);
  channel.read(-7, true, 200, true, 0);
  EXPECT_TRUE(channel.ownerSnapshot().response_evidence_current);
}

TEST(ResponseEvidence, PairingResetOrDisabledCaptureCannotRetainOldEvidence)
{
  diag::HealthChannel channel(0);
  for (int reset = 0; reset < 5; ++reset) {
    channel.responseState(true, true, true, 9, 1);
    if (reset == 0) {channel.responseState(false, true, false, 9, 1);}
    if (reset == 1) {channel.responseState(true, false, false, 9, 1);}
    if (reset == 2) {channel.responseState(true, true, false, 10, 1);}
    if (reset == 3) {channel.responseState(true, true, false, 9, 0);}
    if (reset == 4) {channel.responseState(true, true, false, 9, 2);}
    channel.read(0, false, 200);
    EXPECT_FALSE(channel.ownerSnapshot().response_evidence_current) << reset;
  }
}

TEST_F(RosDiagnostics, LateSubscriberSeesStoppedFailureAndThenActualRecovery)
{
  diag::HealthChannel channel(0);
  auto evidence = actualPartialReply();
  evidence.captured_ns = diag::steadyNowNs();
  channel.phase(diag::Phase::Running, evidence.captured_ns);
  channel.response(evidence);
  channel.responseState(true, true, true, 9, 1);
  channel.read(-7, false, diag::steadyNowNs(), true, -3002);
  channel.responseState(true, true, false, 9, 1);
  channel.read(0, false, diag::steadyNowNs());
  channel.phase(diag::Phase::Failed, diag::steadyNowNs());
  auto node = std::make_shared<rclcpp::Node>("retained_response_test");
  diag::DiagnosticReporter reporter(node, channel, "retained_leg", "port", {}, 20, 50);
  std::this_thread::sleep_for(100ms);
  bool saw_failure = false;
  bool saw_recovery = false;
  auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(1).reliable().transient_local(),
    [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr & msg) {
      if (msg->status.empty() || msg->status[0].name != "retained_leg/bus") {return;}
      const auto & bus = msg->status[0];
      saw_failure |= field(bus, "phase") == "FAILED" &&
      field(bus, "response_evidence_current") == "true" &&
      field(bus, "first_unconfirmed_response_id") == "34";
      saw_recovery |= field(bus, "read_dhi_result") == "0" &&
      field(bus, "response_evidence_current") == "false" &&
      field(bus, "first_unconfirmed_response_id") == "MISSING";
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!saw_failure && std::chrono::steady_clock::now() < deadline) {executor.spin_once(20ms);}
  EXPECT_TRUE(saw_failure);
  channel.phase(diag::Phase::Running, diag::steadyNowNs());
  channel.responseState(true, true, false, 9, 1);
  channel.read(0, true, diag::steadyNowNs(), true, 0);
  deadline = std::chrono::steady_clock::now() + 2s;
  while (!saw_recovery && std::chrono::steady_clock::now() < deadline) {executor.spin_once(20ms);}
  EXPECT_TRUE(saw_recovery);
}

namespace
{
diag::ResponseEvidence capturedCorrupt110()
{
  diag::ResponseEvidence e; e.generation = 9; e.sequence = 1; e.captured_ns = 100;
  e.sdk_result = -3002; e.received_bytes = e.stored_bytes = 110;
  e.parser_wait_target = 110; e.skip_stuffing = true; e.data_length = 13; e.id_count = 6;
  e.ids = {21, 22, 23, 24, 25, 26};
  const std::string hex =
    "fffffd00fe670055001581cbffffa6ffffff000000201ccef600164d04000000000000000000"
    "1f1c9ecb00177dfdffff510000000000001f1b5c370018fa3e0000c6fefffffcff001e1cd858"
    "001971f9ffff92fcffff0600001e1bcf09ffdbafffffffbbfbffffffffffbfdffbad";
  for (std::size_t i = 0; i < 110; ++i) {
    e.bytes[i] = static_cast<uint8_t>(std::stoul(hex.substr(i * 2, 2), nullptr, 16));
  }
  return e;
}
}  // namespace
TEST(ResponseIncident, CapturedCrcFailureExposesExpectedSlotAndUntrustedWireBytes)
{
  auto e = capturedCorrupt110();
  diag::HealthChannel channel(0);
  channel.response(e); channel.responseState(true, true, true, 9, 1);
  channel.read(-7, false, 200, true, -3002);
  diag::HealthFrame frame; ASSERT_TRUE(channel.take(frame));
  auto message = diag::makeDiagnostics(frame, "leg", "udp-test", {}, 300, 1000000, &e);
  const auto & bus = message.status[0];
  EXPECT_EQ(field(bus, "response_integrity_fault_expected_id"), "26");
  EXPECT_EQ(field(bus, "response_integrity_fault_offset"), "93");
  EXPECT_EQ(field(bus, "response_wire_id_untrusted"), "219");
  EXPECT_EQ(field(bus, "response_wire_error_untrusted"), "255");
  EXPECT_EQ(field(bus, "response_received_crc"), "44539");
  EXPECT_EQ(field(bus, "response_computed_crc"), "62147");
  EXPECT_EQ(field(bus, "first_unconfirmed_response_id"), "-1");
  EXPECT_EQ(field(bus, "response_raw_hex").size(), 220U);
}

TEST(ResponseIncident, QueueRetainsFirstChangedPacketsDespiteLatestMailboxOverwrite)
{
  diag::HealthChannel channel(0);
  auto first = capturedCorrupt110(); channel.response(first); channel.read(-7, false, 100);
  auto later = first; later.sequence = 2; later.received_bytes = later.stored_bytes = 42;
  channel.response(later); channel.read(-7, false, 200);
  diag::ResponseEvidence latest, event;
  ASSERT_TRUE(channel.takeResponse(latest)); EXPECT_EQ(latest.sequence, 2U);
  ASSERT_TRUE(channel.takeResponseEvent(event)); EXPECT_EQ(event.sequence, 1U);
  EXPECT_TRUE(event.incident_start); EXPECT_EQ(event.received_bytes, 110);
  const auto first_event = event;
  ASSERT_TRUE(channel.takeResponseEvent(event)); EXPECT_EQ(event.sequence, 2U);
  EXPECT_FALSE(event.incident_start); EXPECT_EQ(event.incident, first_event.incident);
  EXPECT_FALSE(channel.takeResponseEvent(event));
  diag::HealthFrame frame; ASSERT_TRUE(channel.take(frame));
  channel.responseState(true, true, true, 9, 2); channel.read(-7, false, 300);
  ASSERT_TRUE(channel.take(frame));
  auto message = diag::makeDiagnostics(frame, "leg", "offline", {}, 400, 1000, &latest,
    &first_event);
  EXPECT_EQ(field(message.status[0], "response_first_integrity_fault_expected_id"), "26");
  EXPECT_EQ(field(message.status[0], "response_received_bytes"), "42");
  EXPECT_LE(message.status[0].values.size(), 128U);
}

TEST(ResponseIncident, OverflowNeverOverwritesAdmittedFirstAndReportsLoss)
{
  diag::HealthChannel channel(0); auto e = capturedCorrupt110();
  for (unsigned i = 1; i <= 1000; ++i) {
    e.sequence = i; channel.response(e);
                                                                            }
  channel.read(-7, false, 100);
  diag::HealthFrame frame; ASSERT_TRUE(channel.take(frame));
  EXPECT_EQ(frame.response_events_dropped, 968U);
  diag::ResponseEvidence event;
  for (unsigned i = 1; i <= 32; ++i) {
    ASSERT_TRUE(channel.takeResponseEvent(event)); EXPECT_EQ(event.sequence, i);
    EXPECT_EQ(event.bytes[94], 219);
  }
  EXPECT_FALSE(channel.takeResponseEvent(event));
  e.sequence = 1001; channel.response(e);
  ASSERT_TRUE(channel.takeResponseEvent(event)); EXPECT_EQ(event.sequence, 1001U);
}

TEST(ResponseIncident, RealRecoveryAndGenerationStartNewIncidentButPrimingDoesNot)
{
  diag::HealthChannel channel(0); auto e = capturedCorrupt110(); diag::ResponseEvidence event;
  channel.response(e); ASSERT_TRUE(channel.takeResponseEvent(event));
    const auto first = event.incident;
  channel.read(0, false, 100); ++e.sequence; channel.response(e);
  ASSERT_TRUE(channel.takeResponseEvent(event)); EXPECT_EQ(event.incident, first);
  channel.read(0, true, 200); ++e.sequence; channel.response(e);
  ASSERT_TRUE(channel.takeResponseEvent(event)); EXPECT_EQ(event.incident, first + 1);
  EXPECT_TRUE(event.incident_start);
  ++e.generation; ++e.sequence; channel.response(e);
  ASSERT_TRUE(channel.takeResponseEvent(event)); EXPECT_EQ(event.incident, first + 2);
}

TEST(ResponseIncident, ConcurrentQueueRecordsRemainCoherentAndOrdered)
{
  diag::ResponseEventQueue queue;
  std::atomic<bool> done{false};
  std::thread producer([&]() {
      for (unsigned i = 1; i <= 50000; ++i) {
        auto e = capturedCorrupt110(); e.sequence = i; e.captured_ns = i;
        queue.push(e);
      }
      done.store(true, std::memory_order_release);
    });
  uint64_t previous = 0; diag::ResponseEvidence e;
  while (!done.load(std::memory_order_acquire)) {
    if (queue.pop(e)) {
      EXPECT_GT(e.sequence, previous); EXPECT_EQ(e.captured_ns, e.sequence); previous = e.sequence;
    }
  }
  producer.join();
  while (queue.pop(e)) {EXPECT_GT(e.sequence, previous); previous = e.sequence;}
  EXPECT_GT(previous, 0U);
}

TEST_F(RosDiagnostics, CapturedFailureReachesTopicAndJournalWithFirstAndLatest)
{
  JournalDirectory directory;
  setenv("DHI_DIAGNOSTICS_RESPONSE_DIRECTORY", directory.path.c_str(), 1);
  auto node = std::make_shared<rclcpp::Node>("response_incident_replay_test");
  diag::HealthChannel channel(0);
  auto first = capturedCorrupt110(); first.captured_ns = diag::steadyNowNs();
  channel.response(first); channel.read(-7, false, first.captured_ns);
  auto later = first; later.sequence = 2; later.received_bytes = later.stored_bytes = 42;
  channel.response(later); channel.responseState(true, true, true, 9, 2);
  channel.read(-7, false, diag::steadyNowNs());
  bool observed = false;
  auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(1).reliable().transient_local(),
    [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr & msg) {
      if (msg->status.empty() || msg->status[0].name != "replayed_leg/bus") {return;}
      const auto & bus = msg->status[0];
      observed = field(bus, "response_first_integrity_fault_expected_id") == "26" &&
      field(bus, "response_received_bytes") == "42" &&
      field(bus, "first_unconfirmed_response_id") == "23";
      if (observed) {
        if (const auto output = std::getenv("DHI_TEST_EVIDENCE_OUTPUT")) {
          std::ofstream stream(output);
          for (const auto & item : bus.values) {
            stream << item.key << '\t' << item.value << '\n';
          }
        }
      }
    });
  {
    diag::DiagnosticReporter reporter(node, channel, "replayed_leg", "OFFLINE_CAPTURE_REPLAY", {},
      5, 500);
    rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(node);
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!observed && std::chrono::steady_clock::now() < deadline) {executor.spin_once(20ms);}
  }
  unsetenv("DHI_DIAGNOSTICS_RESPONSE_DIRECTORY");
  EXPECT_TRUE(observed);
  std::ifstream input(directory.path / "replayed_leg.jsonl");
  std::string a, b, extra; ASSERT_TRUE(std::getline(input, a)); ASSERT_TRUE(std::getline(input, b));
  EXPECT_FALSE(static_cast<bool>(std::getline(input, extra)));
  EXPECT_NE(a.find("\"incident_start\":true"), std::string::npos);
  EXPECT_NE(a.find("\"integrity_fault_expected_id\":26"), std::string::npos);
  EXPECT_NE(b.find("\"received_bytes\":42"), std::string::npos);
}

TEST_F(RosDiagnostics, ResponseJournalRepairsInterruptedTailBeforeNewRecord)
{
  JournalDirectory directory;
  std::filesystem::create_directories(directory.path);
  const auto path = directory.path / "tail_repair.jsonl";
  {std::ofstream stream(path); ASSERT_TRUE(stream);
    stream << "{\"previous\":true}\n{\"interrupted\":";}
  setenv("DHI_DIAGNOSTICS_RESPONSE_DIRECTORY", directory.path.c_str(), 1);
  auto node = std::make_shared<rclcpp::Node>("response_tail_repair_test");
  diag::HealthChannel channel(0); channel.response(capturedCorrupt110());
  {diag::DiagnosticReporter reporter(node, channel, "tail_repair", "OFFLINE", {}, 5, 500);}
  unsetenv("DHI_DIAGNOSTICS_RESPONSE_DIRECTORY");
  std::ifstream input(path); std::string first, second;
  ASSERT_TRUE(std::getline(input, first)); ASSERT_TRUE(std::getline(input, second));
  EXPECT_EQ(first, "{\"previous\":true}");
  EXPECT_EQ(second.find("{\"session\":"), 0U);
  EXPECT_EQ(second.find("interrupted"), std::string::npos);
}

TEST(HealthChannel, ChannelTimingCountsTransfersAndKeepsSignedArrivalOffsets)
{
  diag::HealthChannel channel(0);
  using Source = diag::HealthFrame::Estimate;
  constexpr int64_t start = 2000000000;
  channel.readTiming(start, start + 50000, start - 40000);
  channel.readTiming(start + 1000000, start + 1110000, 0);
  channel.sentTiming(start + 200000, {128, 550, Source::Learned}, 1000);
  channel.sentTiming(start + 1801000, {0, 552, Source::Learned}, 1000);
  channel.receivedGroup(start + 50000);
  diag::TimingWindow window;
  EXPECT_FALSE(channel.takeTiming(window));
  channel.readTiming(start + 1000000000, start + 1000020000, 0);
  ASSERT_TRUE(channel.takeTiming(window));
  EXPECT_EQ(window.read_duration.count, 2u);
  EXPECT_EQ(window.arrival_offset.count, 1u);
  EXPECT_EQ(window.arrival_offset.percentile(99), -40);
  EXPECT_EQ(window.tx_interval.maximum, 1601);
  EXPECT_EQ(window.tx_gaps, 1u);
  EXPECT_EQ(channel.validGroupResponses(), 1u);
  EXPECT_EQ(channel.ownerSnapshot().last_sent_rdt_us, 0);
  EXPECT_EQ(channel.ownerSnapshot().transport_estimate_us, 552);
  channel.resetTiming();
  ASSERT_TRUE(channel.takeTiming(window));
  EXPECT_EQ(window.end_ns, 0);
}
