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
#include <functional>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include "cyclo_core/device_configuration.hpp"
#include "dynamixel_hardware_interface/visibility_control.h"
#include "dynamixel_hardware_interface/dynamixel/dynamixel.hpp"

#include "dynamixel_interfaces/msg/dynamixel_state.hpp"
#include "dynamixel_interfaces/srv/get_data_from_dxl.hpp"
#include "dynamixel_interfaces/srv/set_data_to_dxl.hpp"
#include "dynamixel_interfaces/srv/reboot_dxl.hpp"

#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_buffer.hpp"

#include "std_srvs/srv/set_bool.hpp"


namespace dynamixel_hardware_interface
{
using cyclo_core::HandlerVarType_;
using cyclo_core::HandlerVarType;
using cyclo_core::ros2_to_dxl_cmd_map;
using cyclo_core::dxl_to_ros2_cmd_map;
using cyclo_core::ros2_to_dxl_state_map;

/**
 * @brief Constants for hardware state interface names.
 */
constexpr char HW_IF_HARDWARE_STATE[] = "hardware_state";
constexpr char HW_IF_TORQUE_ENABLE[] = "torque_enable";

/**
 * @brief Enum for Dynamixel status.
 */
typedef enum DxlStatus
{
  DXL_OK = 0,    /**< Normal status. */
  HW_ERROR = 1,  /**< Hardware error status. */
  COMM_ERROR = 2,/**< Communication error status. */
  REBOOTING = 3, /**< Rebooting status. */
} DxlStatus;

/**
 * @brief Enum for Dynamixel torque status.
 */
typedef enum DxlTorqueStatus
{
  TORQUE_ENABLED = 0,        /**< Torque is enabled. */
  TORQUE_DISABLED = 1,       /**< Torque is disabled. */
  REQUESTED_TO_ENABLE = 2,   /**< Torque enable is requested. */
  REQUESTED_TO_DISABLE = 3,  /**< Torque disable is requested. */
} DxlTorqueStatus;

/**
 * @class DynamixelHardware
 * @brief Class for interfacing with Dynamixel hardware using the ROS2 hardware interface.
 *
 * This class is responsible for initializing, reading, and writing to Dynamixel actuators.
 * It also handles errors, resets, and publishes state information using ROS2 services and topics.
 */
class DynamixelHardware : public
  hardware_interface::SystemInterface, rclcpp::Node
{
public:
  /**
   * @brief Constructor for DynamixelHardware.
   */
  DynamixelHardware();

  /**
   * @brief Destructor for DynamixelHardware.
   */
  ~DynamixelHardware();

  /**
   * @brief Initialization callback for hardware interface.
   * @param params Parameters for the hardware component interface.
   * @return Callback return indicating success or error.
   */
  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  /**
   * @brief Exports state interfaces for ROS2.
   * @return A vector of state interfaces.
   */
  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /**
   * @brief Exports command interfaces for ROS2.
   * @return A vector of command interfaces.
   */
  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /**
   * @brief Callback for activating the hardware interface.
   * @param previous_state Previous lifecycle state.
   * @return Callback return indicating success or error.
   */
  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state)
  override;

  /**
   * @brief Callback for deactivating the hardware interface.
   * @param previous_state Previous lifecycle state.
   * @return Callback return indicating success or error.
   */
  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state)
  override;

  /**
   * @brief Reads data from the hardware.
   * @param time Current time.
   * @param period Duration since the last read.
   * @return Hardware interface return type indicating success or error.
   */
  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::return_type  read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * @brief Writes data to the hardware.
   * @param time Current time.
   * @param period Duration since the last write.
   * @return Hardware interface return type indicating success or error.
   */
  DYNAMIXEL_HARDWARE_INTERFACE_PUBLIC
  hardware_interface::return_type  write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  ///// ros
  rclcpp::Logger logger_;
  rclcpp::Clock clock_;

  ///// dxl error
  DxlStatus dxl_status_;
  DxlError dxl_comm_err_;
  std::map<uint8_t /*id*/, uint8_t /*error code*/> dxl_error_code_;
  DxlTorqueStatus dxl_torque_status_;
  std::map<std::pair<uint8_t /*comm_id*/, uint8_t /*id*/>, bool /*enable*/> dxl_torque_state_;
  double err_timeout_ms_;
  rclcpp::Duration read_error_duration_{0, 0};
  rclcpp::Duration write_error_duration_{0, 0};
  bool is_read_in_error_{false};
  bool is_write_in_error_{false};

  bool use_revolute_to_prismatic_{false};
  std::string conversion_dxl_name_{""};
  std::string conversion_joint_name_{""};
  double prismatic_min_{0.0};
  double prismatic_max_{0.0};
  double revolute_min_{0.0};
  double revolute_max_{0.0};
  cyclo_core::GripperCalibration gripper_calibration_;

  /**
   * @brief Starts the hardware interface.
   * @return Callback return indicating success or error.
   */
  hardware_interface::CallbackReturn start();

  /**
   * @brief Stops the hardware interface.
   * @return Callback return indicating success or error.
   */
  hardware_interface::CallbackReturn stop();

  /**
   * @brief Checks for communication errors.
   * @param dxl_comm_err The communication error status.
   * @return The resulting error status.
   */
  DxlError CheckError(DxlError dxl_comm_err);

  /**
   * @brief Resets communication with the hardware.
   * @return True if the reset was successful, false otherwise.
   */
  bool CommReset();

  ///// dxl variable
  std::string port_name_;
  std::string baud_rate_;
  std::vector<cyclo_core::DeviceInfo> devices_;
  cyclo_core::DeviceConfiguration device_configuration_;

  std::vector<HandlerVarType> hdl_joint_states_;
  std::vector<HandlerVarType> hdl_joint_commands_;
  std::vector<HandlerVarType> hdl_sensor_states_;

  // joint <-> transmission matrix
  size_t num_of_joints_;
  size_t num_of_transmissions_;
  cyclo_core::Transmission transmission_;

  /**
   * @brief Reads sensor data.
   * @param sensor The sensor handler variable.
   */
  void ReadSensorData(const HandlerVarType & sensor);

  ///// function
  /**
   * @brief Sets up the joint-to-transmission and transmission-to-joint matrices.
   * @return True if matrices were set up successfully, false otherwise.
   */
  bool SetMatrix();

  /**
   * @brief Calculates the joint states from transmission states.
   */
  void CalcTransmissionToJoint();

  /**
   * @brief Calculates the transmission commands from joint commands.
   */
  void CalcJointToTransmission();

  /**
   * @brief Synchronizes joint commands with the joint states.
   */
  void SyncJointCommandWithStates();

  /**
   * @brief Changes the torque state of the Dynamixel.
   */
  void ChangeDxlTorqueState();

  using DynamixelStateMsg = dynamixel_interfaces::msg::DynamixelState;
  using StatePublisher = realtime_tools::RealtimePublisher<DynamixelStateMsg>;
  rclcpp::Publisher<DynamixelStateMsg>::SharedPtr dxl_state_pub_;
  std::unique_ptr<StatePublisher> dxl_state_pub_uni_ptr_;
  DynamixelStateMsg dxl_state_msg_;

  rclcpp::Service<dynamixel_interfaces::srv::GetDataFromDxl>::SharedPtr get_dxl_data_srv_;
  void get_dxl_data_srv_callback(
    const std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Request> request,
    std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Response> response);

  rclcpp::Service<dynamixel_interfaces::srv::SetDataToDxl>::SharedPtr set_dxl_data_srv_;
  void set_dxl_data_srv_callback(
    const std::shared_ptr<dynamixel_interfaces::srv::SetDataToDxl::Request> request,
    std::shared_ptr<dynamixel_interfaces::srv::SetDataToDxl::Response> response);

  rclcpp::Service<dynamixel_interfaces::srv::RebootDxl>::SharedPtr reboot_dxl_srv_;
  void reboot_dxl_srv_callback(
    const std::shared_ptr<dynamixel_interfaces::srv::RebootDxl::Request> request,
    std::shared_ptr<dynamixel_interfaces::srv::RebootDxl::Response> response);

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_dxl_torque_srv_;
  void set_dxl_torque_srv_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  rclcpp::Service<dynamixel_interfaces::srv::GetDataFromDxl>::SharedPtr get_dxl_error_summary_srv_;
  void get_dxl_error_summary_srv_callback(
    const std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Request> request,
    std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Response> response);

  void initRevoluteToPrismaticParam();

  /**
   * @brief Get a formatted error summary for a specific Dynamixel ID
   * @param id The Dynamixel ID
   * @return A string containing the error summary
   */
  std::string getErrorSummary(uint8_t id) const;

  /**
   * @brief Get error summaries for all Dynamixel IDs
   * @return A string containing error summaries for all Dynamixels
   */
  std::string getAllErrorSummaries() const;

  // Move dxl_comm_ to the end for safe destruction order
  std::shared_ptr<Dynamixel> dxl_comm_;
};

}  // namespace dynamixel_hardware_interface

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL_HARDWARE_INTERFACE_HPP_
