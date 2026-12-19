// Copyright 2024 ROBOTIS CO., LTD.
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
// Authors: Hye-Jong KIM, Sungho Woo, Woojin Wie

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL_HARDWARE_INTERFACE_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL_HARDWARE_INTERFACE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <map>
#include <unordered_map>
#include <chrono>
#include <shared_mutex>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "dynamixel_hardware_interface/interface_mapping.hpp"
#include "dynamixel_hardware_interface/recovery_gate.hpp"
#include "ament_index_cpp/get_package_share_path.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include "dynamixel_hardware_interface/visibility_control.h"
#include "dynamixel_hardware_interface/diagnostics/diagnostic_reporter.hpp"
#include "dynamixel_hardware_interface/diagnostics/startup_journal.hpp"
#include "dynamixel_hardware_interface/dynamixel/dynamixel.hpp"

namespace dynamixel_hardware_interface
{
constexpr char HW_IF_HARDWARE_STATE[] = "hardware_state";
constexpr char HW_IF_TORQUE_ENABLE[] = "torque_enable";

// ros2_control hardware plugin for DYNAMIXEL devices.
class DynamixelHardware : public hardware_interface::SystemInterface
{
public:
  DynamixelHardware();

  ~DynamixelHardware();

  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;

  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  std::vector<hardware_interface::StateInterface::ConstSharedPtr>
  on_export_state_interfaces() override;

  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  std::vector<hardware_interface::CommandInterface::SharedPtr>
  on_export_command_interfaces() override;

  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state)
  override;

  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state)
  override;

  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::return_type  read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::return_type  write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct StateBinding
  {
    hardware_interface::StateInterface::SharedPtr interface;
    std::shared_ptr<double> value;
  };
  struct CommandBinding
  {
    hardware_interface::CommandInterface::SharedPtr interface;
    std::shared_ptr<double> value;
    const double * ros_value;
  };
  std::vector<StateBinding> exported_states_;
  std::vector<CommandBinding> exported_commands_;
  std::vector<std::shared_lock<std::shared_mutex>> command_read_locks_;
  bool command_snapshot_deferred_{false};
  bool publishExportedStates();
  bool publishExportedCommands();
  bool readExportedCommands();
  hardware_interface::CallbackReturn initializeHardware();
  bool prepareRecovery();
  bool recovery_enabled_{false};
  bool recovery_required_{false};
  bool recovery_prepared_{false};
  bool recovery_auto_rearm_{false};
  bool recovery_damping_active_{false};
  bool recovery_startup_mode_{false};
  bool recovery_startup_active_{false};
  double recovery_damping_gain_{3.0};
  std::shared_ptr<RecoveryGate> recovery_gate_;
  struct DampingTarget {double * position; double * goal; double * current; double * kp;
    double * kd;};
  std::vector<DampingTarget> damping_targets_;
  void bindRecoveryDamping();
  bool applyRecoveryDamping() noexcept;
  bool recoveryPermitValid() const noexcept;
  hardware_interface::CallbackReturn rearmRecoveryDamping();
  hardware_interface::CallbackReturn rearmRecoveryStartup();
  void setupDiagnostics();
  void recordStartupDiagnostics();
  void bindDiagnostics();
  void diagnosticStage(diagnostics::Stage stage, int comm_id = -1, int id = -1, int result = 0);
  DxlError readWithDiagnostics(double period_ms);
  bool diagnostics_response_evidence_enabled_{false};
  uint64_t response_last_generation_{0}, response_last_sequence_{0};
  hardware_interface::return_type readCycle(
    const rclcpp::Time & time, const rclcpp::Duration & period);
  // The channel must outlive the reporter.
  std::unique_ptr<diagnostics::HealthChannel> health_channel_;
  std::shared_ptr<diagnostics::OptimizedHoldWarnings> hold_warnings_{
    std::make_shared<diagnostics::OptimizedHoldWarnings>()};
  rclcpp::TimerBase::SharedPtr hold_warning_timer_;
  std::unique_ptr<diagnostics::DiagnosticReporter> diagnostic_reporter_;
  std::unique_ptr<diagnostics::StartupJournal> startup_journal_;
  std::vector<diagnostics::DeviceIdentity> diagnostic_devices_;

  rclcpp::Logger logger_;
  rclcpp::Clock clock_{RCL_STEADY_TIME};

  std::vector<std::pair<uint8_t, uint8_t>> torque_enabled_comm_id_id_;
  double err_timeout_ms_;
  double start_timeout_ms_;
  bool disable_runtime_error_timeout_;
  rclcpp::Duration read_error_duration_{0, 0};
  bool is_read_in_error_{false};
  bool hardware_started_{false};
  bool torque_off_unconfirmed_{false};
  bool optimized_sync_read_rx_time_valid_{false};
  bool optimized_sync_read_nominal_period_valid_{false};
  double optimized_sync_read_nominal_period_usec_{0.0};
  std::chrono::steady_clock::time_point optimized_sync_read_last_rx_time_;

  bool use_revolute_to_prismatic_{false};
  std::string conversion_dxl_name_{""};
  std::string conversion_joint_name_{""};
  double prismatic_min_{0.0};
  double prismatic_max_{0.0};
  double revolute_min_{0.0};
  double revolute_max_{0.0};
  double conversion_slope_{0.0};
  double conversion_intercept_{0.0};

  enum class StartMode : uint8_t { Activation, Recovery };
  enum class InitialRequest : uint8_t { Position, Command };
  struct StartupBudget
  {
    std::chrono::steady_clock::time_point started;
    bool require_optimized{false};
    bool retry_available{false};
  };
  hardware_interface::CallbackReturn start(StartMode mode);
  bool exchangeAtStartup(InitialRequest request, StartupBudget & budget);

  bool confirmTorqueOff();
  hardware_interface::CallbackReturn rollbackActivation(const std::string & reason);
  hardware_interface::CallbackReturn stop();

  DxlError CheckError(DxlError dxl_comm_err);

  std::string port_name_;
  std::string baud_rate_;
  std::vector<std::pair<uint8_t, uint8_t>> dxl_comm_id_id_;
  std::vector<std::pair<uint8_t, uint8_t>> virtual_dxl_comm_id_id_;

  std::vector<std::pair<uint8_t, uint8_t>> sensor_comm_id_id_;
  std::map<uint8_t /*id*/, std::string /*interface_name*/> sensor_item_;

  std::vector<std::pair<uint8_t, uint8_t>> controller_comm_id_id_;
  std::map<uint8_t /*id*/, std::string /*interface_name*/> controller_item_;

  std::vector<HandlerVarType> hdl_trans_states_;
  std::vector<HandlerVarType> hdl_trans_commands_;
  std::vector<HandlerVarType> hdl_joint_states_;
  std::vector<HandlerVarType> hdl_joint_commands_;

  std::vector<HandlerVarType> hdl_gpio_sensor_states_;
  std::vector<HandlerVarType> hdl_sensor_states_;

  std::vector<HandlerVarType> hdl_gpio_controller_states_;
  std::vector<HandlerVarType> hdl_gpio_controller_commands_;

  bool is_set_hdl_{false};

  size_t num_of_joints_;
  size_t num_of_transmissions_;
  std::vector<std::vector<double>> transmission_to_joint_matrix_;
  std::vector<std::vector<double>> joint_to_transmission_matrix_;

  bool InitItem(const hardware_interface::ComponentInfo & gpio);

  bool InitDxlReadItems(bool reuse_interfaces = false);

  bool InitDxlWriteItems(bool reuse_interfaces = false);

  bool SetMatrix();

  void CalcTransmissionToJoint();

  void CalcJointToTransmission();

  void SyncJointCommandWithStates();

  void initRevoluteToPrismaticParam();

  double revoluteToPrismatic(double revolute_value);

  double prismaticToRevolute(double prismatic_value);

  detail::TransmissionMapping state_mapping_;
  detail::TransmissionMapping command_mapping_;
  std::vector<detail::SensorBinding> sensor_bindings_;

  // Destruction order matters. Release the bus before its bound data.
  std::shared_ptr<Dynamixel> dxl_comm_;
};

inline const std::unordered_map<std::string, std::vector<std::string>> ros2_to_dxl_cmd_map = {
  {hardware_interface::HW_IF_POSITION, {"Goal Position"}},
  {hardware_interface::HW_IF_VELOCITY, {"Goal Velocity"}},
  {hardware_interface::HW_IF_EFFORT, {"Goal Current"}},
  {hardware_interface::HW_IF_PROPORTIONAL_GAIN, {"MIT P Gain"}},
  {hardware_interface::HW_IF_DERIVATIVE_GAIN, {"MIT D Gain"}},
  {hardware_interface::HW_IF_FEEDFORWARD, {"Current Offset"}}
};

inline const std::unordered_map<std::string, std::vector<std::string>> dxl_to_ros2_cmd_map = {
  {"Goal Position", {hardware_interface::HW_IF_POSITION}},
  {"Goal Velocity", {hardware_interface::HW_IF_VELOCITY}},
  {"Goal Current", {hardware_interface::HW_IF_EFFORT}},
  {"MIT P Gain", {hardware_interface::HW_IF_PROPORTIONAL_GAIN}},
  {"MIT D Gain", {hardware_interface::HW_IF_DERIVATIVE_GAIN}},
  {"Current Offset", {hardware_interface::HW_IF_FEEDFORWARD}}
};

inline const std::unordered_map<std::string, std::vector<std::string>> ros2_to_dxl_state_map = {
  {hardware_interface::HW_IF_POSITION, {"Present Position"}},
  {hardware_interface::HW_IF_VELOCITY, {"Present Velocity"}},
  {hardware_interface::HW_IF_EFFORT, {"Present Current", "Present Load"}}
};

}  // namespace dynamixel_hardware_interface

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL_HARDWARE_INTERFACE_HPP_
