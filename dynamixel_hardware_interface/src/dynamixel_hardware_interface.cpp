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

#include "dynamixel_hardware_interface/dynamixel_hardware_interface.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <string>
#include <map>
#include <iomanip>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace dynamixel_hardware_interface
{

DynamixelHardware::DynamixelHardware()
: rclcpp::Node("dynamixel_hardware_interface"),
  logger_(rclcpp::get_logger("dynamixel_hardware_interface"))
{
  dxl_status_ = DXL_OK;
  dxl_torque_status_ = TORQUE_ENABLED;
  err_timeout_ms_ = 500;
  is_read_in_error_ = false;
  is_write_in_error_ = false;
  read_error_duration_ = rclcpp::Duration(0, 0);
  write_error_duration_ = rclcpp::Duration(0, 0);
}

DynamixelHardware::~DynamixelHardware()
{
  stop();

  if (rclcpp::ok()) {
    RCLCPP_INFO(logger_, "Shutting down ROS2 node...");
  }
}

hardware_interface::CallbackReturn DynamixelHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(logger_, "Failed to initialize DynamixelHardware");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.find("number_of_joints") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(
      logger_,
      "Required parameter 'number_of_joints' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.hardware_parameters.find("number_of_transmissions") ==
    info_.hardware_parameters.end())
  {
    RCLCPP_ERROR_STREAM(
      logger_,
      "Required parameter 'number_of_transmissions' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }

  num_of_joints_ = static_cast<size_t>(stoi(info_.hardware_parameters["number_of_joints"]));
  num_of_transmissions_ =
    static_cast<size_t>(stoi(info_.hardware_parameters["number_of_transmissions"]));

  if (!SetMatrix()) {
    RCLCPP_ERROR_STREAM(logger_, "Failed to set transmission matrices");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.find("port_name") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(logger_, "Required parameter 'port_name' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.hardware_parameters.find("baud_rate") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(logger_, "Required parameter 'baud_rate' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }

  port_name_ = info_.hardware_parameters["port_name"];
  baud_rate_ = info_.hardware_parameters["baud_rate"];
  if (info_.hardware_parameters.find("error_timeout_ms") != info_.hardware_parameters.end()) {
    try {
      err_timeout_ms_ = stod(info_.hardware_parameters["error_timeout_ms"]);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_, "Failed to parse error_timeout_ms parameter: %s, using default value",
        e.what());
    }
  } else {
    RCLCPP_INFO(logger_, "error_timeout_ms parameter not found, using default value of 500ms");
  }

  // Add new parameter for torque initialization
  bool disable_torque_at_init = false;
  if (info_.hardware_parameters.find("disable_torque_at_init") != info_.hardware_parameters.end()) {
    disable_torque_at_init = info_.hardware_parameters.at("disable_torque_at_init") == "true";
    if (disable_torque_at_init) {
      RCLCPP_INFO(
        logger_,
        "Torque will be disabled during initialization if it is enabled at initialization.");
    }
  } else {
    RCLCPP_INFO(
      logger_,
      "If there is a torque enabled Dynamixel, the program will be terminated. Set "
      "'disable_torque_at_init' parameter to 'true' to disable torque at initialization.");
  }

  RCLCPP_INFO_STREAM(
    logger_,
    "port_name " << port_name_.c_str() << " / baudrate " << baud_rate_.c_str());

  if (info_.hardware_parameters.find("dynamixel_model_folder") == info_.hardware_parameters.end()) {
    RCLCPP_ERROR_STREAM(
      logger_,
      "Required parameter 'dynamixel_model_folder' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::string dxl_model_folder = info_.hardware_parameters["dynamixel_model_folder"];
  dxl_comm_ = std::unique_ptr<Dynamixel>(
    new Dynamixel(
      (ament_index_cpp::get_package_share_directory("dynamixel_hardware_interface") +
      dxl_model_folder).c_str()));

  RCLCPP_INFO_STREAM(logger_, "$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$");
  RCLCPP_INFO_STREAM(logger_, "$$$$$ Init Dxl Comm Port");

  if (info_.hardware_parameters.find("use_revolute_to_prismatic_gripper") !=
    info_.hardware_parameters.end())
  {
    use_revolute_to_prismatic_ =
      std::stoi(info_.hardware_parameters.at("use_revolute_to_prismatic_gripper")) != 0;
  }

  if (use_revolute_to_prismatic_) {
    RCLCPP_INFO(logger_, "Revolute to Prismatic gripper conversion enabled.");
    initRevoluteToPrismaticParam();
  }
  devices_.clear();
  for (const auto & gpio : info_.gpios) {
    cyclo_core::DeviceInfo device{gpio.name, gpio.parameters, {}, {}};
    for (const auto & interface : gpio.state_interfaces) {
      device.state_interfaces.push_back(interface.name);
    }
    for (const auto & interface : gpio.command_interfaces) {
      device.command_interfaces.push_back(interface.name);
    }
    devices_.push_back(std::move(device));
  }
  device_configuration_.RegisterDevices(*dxl_comm_, devices_);

  if (dxl_comm_->SetupPort(port_name_, baud_rate_) != DxlError::OK) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::vector<uint8_t> reboot_dxl;
  for (const auto & gpio : devices_) {
    if (gpio.parameters.find("Reboot") != gpio.parameters.end() &&
      std::stoi(gpio.parameters.at("Reboot")) != 0)
    {
      reboot_dxl.push_back(gpio.id());
    }
  }
  for (uint8_t id : reboot_dxl) {
    for (int attempt = 0; attempt < 5; ++attempt) {
      if (dxl_comm_->Reboot(id) == DxlError::OK) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
  }

  device_configuration_.torque_enabled_comm_id_id_.clear();
  for (const auto & gpio : devices_) {
    const uint8_t id = gpio.id();
    const uint8_t comm_id = gpio.comm_id();
    const std::string & type = gpio.parameters.at("type");

    bool requires_ping = (type == "controller" || type == "dxl" || type == "sensor");
    if (requires_ping) {
      bool success = false;
      for (int attempt = 0; attempt < 10; ++attempt) {
        if (dxl_comm_->InitDxlComm(comm_id, id) == DxlError::OK) {
          success = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
      if (!success) {
        RCLCPP_ERROR_STREAM(
          logger_,
          "[comm_id:" << static_cast<int>(comm_id) <<
            "][ID:" << static_cast<int>(id) <<
            "] Cannot connect communication port! :(");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    if (type == "dxl" || type == "virtual_dxl") {
      std::vector<std::pair<uint8_t, uint8_t>> single_pair = {{comm_id, id}};
      if (dxl_comm_->InitTorqueStates(single_pair, disable_torque_at_init) != DxlError::OK) {
        RCLCPP_ERROR_STREAM(
          logger_,
          "[comm_id:" << static_cast<int>(comm_id) <<
            "][ID:" << static_cast<int>(id) << "] Error: InitTorqueStates");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    if (!device_configuration_.InitItem(*dxl_comm_, gpio)) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "[comm_id:" << static_cast<int>(comm_id) <<
          "][ID:" << static_cast<int>(id) << "] Error: InitItem");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  if (!device_configuration_.InitDxlReadItems(*dxl_comm_, devices_)) {
    RCLCPP_ERROR_STREAM(logger_, "Error: InitDxlReadItems");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!device_configuration_.InitDxlWriteItems(*dxl_comm_, devices_)) {
    RCLCPP_ERROR_STREAM(logger_, "Error: InitDxlWriteItems");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (num_of_transmissions_ != device_configuration_.hdl_trans_commands_.size() &&
    num_of_transmissions_ != device_configuration_.hdl_trans_states_.size())
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Error: number of transmission " << num_of_transmissions_ << ", " <<
        device_configuration_.hdl_trans_commands_.size() << ", " <<
        device_configuration_.hdl_trans_states_.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  dxl_status_ = DXL_OK;

  hdl_joint_states_.clear();
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    HandlerVarType temp_state{};
    temp_state.name = joint.name;

    for (auto it : joint.state_interfaces) {
      if (hardware_interface::HW_IF_POSITION != it.name &&
        hardware_interface::HW_IF_VELOCITY != it.name &&
        hardware_interface::HW_IF_ACCELERATION != it.name &&
        hardware_interface::HW_IF_EFFORT != it.name &&
        HW_IF_HARDWARE_STATE != it.name &&
        HW_IF_TORQUE_ENABLE != it.name)
      {
        RCLCPP_ERROR_STREAM(
          logger_, "Error: invalid joint state interface " << it.name);
        return hardware_interface::CallbackReturn::ERROR;
      }
      temp_state.interface_name_vec.push_back(it.name);
      temp_state.value_ptr_vec.push_back(std::make_shared<double>(0.0));
    }
    hdl_joint_states_.push_back(temp_state);
  }

  hdl_joint_commands_.clear();
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    HandlerVarType temp_cmd{};
    temp_cmd.name = joint.name;

    for (auto it : joint.command_interfaces) {
      if (hardware_interface::HW_IF_POSITION != it.name &&
        hardware_interface::HW_IF_VELOCITY != it.name &&
        hardware_interface::HW_IF_ACCELERATION != it.name &&
        hardware_interface::HW_IF_EFFORT != it.name)
      {
        RCLCPP_ERROR_STREAM(
          logger_, "Error: invalid joint command interface " << it.name);
        return hardware_interface::CallbackReturn::ERROR;
      }
      temp_cmd.interface_name_vec.push_back(it.name);
      temp_cmd.value_ptr_vec.push_back(std::make_shared<double>(0.0));
    }
    hdl_joint_commands_.push_back(temp_cmd);
  }

  if (num_of_joints_ != hdl_joint_commands_.size() &&
    num_of_joints_ != hdl_joint_states_.size())
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Error: number of joints " << num_of_joints_ << ", " <<
        hdl_joint_commands_.size() << ", " << hdl_joint_commands_.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  hdl_sensor_states_.clear();
  for (const hardware_interface::ComponentInfo & sensor : info_.sensors) {
    HandlerVarType temp_state{};
    temp_state.name = sensor.name;

    for (auto it : sensor.state_interfaces) {
      temp_state.interface_name_vec.push_back(it.name);
      temp_state.value_ptr_vec.push_back(std::make_shared<double>(0.0));
    }
    hdl_sensor_states_.push_back(temp_state);
  }

  std::string str_dxl_state_pub_name = "dynamixel_hardware_interface/dxl_state";
  if (info_.hardware_parameters.find("dynamixel_state_pub_msg_name") !=
    info_.hardware_parameters.end())
  {
    str_dxl_state_pub_name = info_.hardware_parameters["dynamixel_state_pub_msg_name"];
  }
  dxl_state_pub_ = this->create_publisher<DynamixelStateMsg>(
    str_dxl_state_pub_name, rclcpp::SystemDefaultsQoS());
  dxl_state_pub_uni_ptr_ = std::make_unique<StatePublisher>(dxl_state_pub_);

  size_t num_of_pub_data = device_configuration_.hdl_trans_states_.size();
  dxl_state_msg_.id.resize(num_of_pub_data);
  dxl_state_msg_.dxl_hw_state.resize(num_of_pub_data);
  dxl_state_msg_.torque_state.resize(num_of_pub_data);

  using namespace std::placeholders;

  // Get Dynamixel data service
  std::string str_get_dxl_data_srv_name = "dynamixel_hardware_interface/get_dxl_data";
  if (info_.hardware_parameters.find("get_dynamixel_data_srv_name") !=
    info_.hardware_parameters.end())
  {
    str_get_dxl_data_srv_name = info_.hardware_parameters["get_dynamixel_data_srv_name"];
  }
  get_dxl_data_srv_ = create_service<dynamixel_interfaces::srv::GetDataFromDxl>(
    str_get_dxl_data_srv_name,
    std::bind(&DynamixelHardware::get_dxl_data_srv_callback, this, _1, _2));

  // Set Dynamixel data service
  std::string str_set_dxl_data_srv_name = "dynamixel_hardware_interface/set_dxl_data";
  if (info_.hardware_parameters.find("set_dynamixel_data_srv_name") !=
    info_.hardware_parameters.end())
  {
    str_set_dxl_data_srv_name = info_.hardware_parameters["set_dynamixel_data_srv_name"];
  }
  set_dxl_data_srv_ = create_service<dynamixel_interfaces::srv::SetDataToDxl>(
    str_set_dxl_data_srv_name,
    std::bind(&DynamixelHardware::set_dxl_data_srv_callback, this, _1, _2));

  // Reboot Dynamixel service
  std::string str_reboot_dxl_srv_name = "dynamixel_hardware_interface/reboot_dxl";
  if (info_.hardware_parameters.find("reboot_dxl_srv_name") != info_.hardware_parameters.end()) {
    str_reboot_dxl_srv_name = info_.hardware_parameters["reboot_dxl_srv_name"];
  }
  reboot_dxl_srv_ = create_service<dynamixel_interfaces::srv::RebootDxl>(
    str_reboot_dxl_srv_name,
    std::bind(&DynamixelHardware::reboot_dxl_srv_callback, this, _1, _2));

  // Set Dynamixel torque service
  std::string str_set_dxl_torque_srv_name = "dynamixel_hardware_interface/set_dxl_torque";
  if (info_.hardware_parameters.find("set_dxl_torque_srv_name") !=
    info_.hardware_parameters.end())
  {
    str_set_dxl_torque_srv_name = info_.hardware_parameters["set_dxl_torque_srv_name"];
  }
  set_dxl_torque_srv_ = create_service<std_srvs::srv::SetBool>(
    str_set_dxl_torque_srv_name,
    std::bind(&DynamixelHardware::set_dxl_torque_srv_callback, this, _1, _2));

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
DynamixelHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  try {
    for (auto it : device_configuration_.hdl_trans_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_,
            "Interface name vector size mismatch for " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_joint_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for joint " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_sensor_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for sensor " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : device_configuration_.hdl_gpio_controller_states_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for gpio controller " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        state_interfaces.emplace_back(
          hardware_interface::StateInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(logger_, "Error in export_state_interfaces: " << e.what());
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
DynamixelHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  try {
    for (auto it : device_configuration_.hdl_trans_commands_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : hdl_joint_commands_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for joint " << it.name <<
              ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
    for (auto it : device_configuration_.hdl_gpio_controller_commands_) {
      for (size_t i = 0; i < it.value_ptr_vec.size(); i++) {
        if (i >= it.interface_name_vec.size()) {
          RCLCPP_ERROR_STREAM(
            logger_, "Interface name vector size mismatch for gpio controller " <<
              it.name << ". Expected size: " << it.value_ptr_vec.size() <<
              ", Actual size: " << it.interface_name_vec.size());
          continue;
        }
        command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
            it.name, it.interface_name_vec.at(i), it.value_ptr_vec.at(i).get()));
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(logger_, "Error in export_command_interfaces: " << e.what());
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn DynamixelHardware::on_activate(
  [[maybe_unused]] const rclcpp_lifecycle::State & previous_state)
{
  return start();
}

hardware_interface::CallbackReturn DynamixelHardware::on_deactivate(
  [[maybe_unused]] const rclcpp_lifecycle::State & previous_state)
{
  return stop();
}

hardware_interface::CallbackReturn DynamixelHardware::start()
{
  rclcpp::Time start_time = this->now();
  rclcpp::Duration error_duration(0, 0);
  while (true) {
    dxl_comm_err_ = CheckError(dxl_comm_->ReadMultiDxlData(0.0));
    if (dxl_comm_err_ == DxlError::OK) {
      break;
    }
    error_duration = this->now() - start_time;
    if (error_duration.seconds() * 1000 >= err_timeout_ms_) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Dynamixel Start Fail (Timeout: " << error_duration.seconds() * 1000 << "ms/" <<
          err_timeout_ms_ << "ms): " << Dynamixel::DxlErrorToString(dxl_comm_err_));
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  CalcTransmissionToJoint();

  SyncJointCommandWithStates();

  CalcJointToTransmission();

  dxl_comm_->WriteMultiDxlData();

  const auto & torque_enabled_comm_id_id_ = device_configuration_.torque_enabled_comm_id_id_;
  if (torque_enabled_comm_id_id_.size() > 0) {
    RCLCPP_INFO_STREAM(logger_, "Enabling torque for Dynamixels");
    for (int i = 0; i < 10; i++) {
      if (dxl_comm_->DynamixelEnable(torque_enabled_comm_id_id_) == DxlError::OK) {
        break;
      }
      RCLCPP_ERROR_STREAM(logger_, "Failed to enable torque for Dynamixels, retry...");
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  RCLCPP_INFO_STREAM(logger_, "Dynamixel Hardware Start!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DynamixelHardware::stop()
{
  if (dxl_comm_) {
    dxl_comm_->DynamixelDisable(device_configuration_.dxl_comm_id_id_);
    dxl_comm_->DynamixelDisable(device_configuration_.virtual_dxl_comm_id_id_);
  } else {
    RCLCPP_ERROR_STREAM(logger_, "Dynamixel Hardware Stop Fail : dxl_comm_ is nullptr");
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO_STREAM(logger_, "Dynamixel Hardware Stop!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DynamixelHardware::read(
  [[maybe_unused]] const rclcpp::Time & time, const rclcpp::Duration & period)
{
  double period_ms = period.seconds() * 1000;

  if (dxl_status_ == REBOOTING) {
    RCLCPP_ERROR_STREAM(logger_, "Dynamixel Read Fail : REBOOTING");
    return hardware_interface::return_type::ERROR;
  } else if (dxl_status_ == DXL_OK || dxl_status_ == COMM_ERROR || dxl_status_ == HW_ERROR) {
    dxl_comm_err_ = CheckError(dxl_comm_->ReadMultiDxlData(period_ms));
    if (dxl_comm_err_ != DxlError::OK && dxl_comm_err_ != DxlError::DXL_HARDWARE_ERROR) {
      if (!is_read_in_error_) {
        is_read_in_error_ = true;
        read_error_duration_ = rclcpp::Duration(0, 0);
      }
      read_error_duration_ = read_error_duration_ + period;

      RCLCPP_ERROR_STREAM(
        logger_,
        "Dynamixel Read Fail (Duration: " << read_error_duration_.seconds() * 1000 << "ms/" <<
          err_timeout_ms_ << "ms)");

      if (read_error_duration_.seconds() * 1000 >= err_timeout_ms_) {
        return hardware_interface::return_type::ERROR;
      }
      return hardware_interface::return_type::OK;
    }
    is_read_in_error_ = false;
    read_error_duration_ = rclcpp::Duration(0, 0);
  }

  CalcTransmissionToJoint();

  for (auto sensor : device_configuration_.hdl_gpio_sensor_states_) {
    ReadSensorData(sensor);
  }

  dxl_comm_->ReadItemBuf();

  size_t index = 0;
  if (dxl_state_pub_uni_ptr_) {
    dxl_state_msg_.header.stamp = this->now();
    dxl_state_msg_.comm_state = dxl_comm_err_;
    for (auto it : device_configuration_.hdl_trans_states_) {
      dxl_state_msg_.id.at(index) = it.id;
      dxl_state_msg_.dxl_hw_state.at(index) = device_configuration_.dxl_hw_err_[it.id];
      auto ts_it = dxl_torque_state_.find({it.comm_id, it.id});
      bool ts = (ts_it != dxl_torque_state_.end()) ? ts_it->second : false;
      dxl_state_msg_.torque_state.at(index) = ts;
      index++;
    }
    dxl_state_pub_uni_ptr_->try_publish(dxl_state_msg_);
  }

  if (rclcpp::ok()) {
    rclcpp::spin_some(this->get_node_base_interface());
  }
  return hardware_interface::return_type::OK;
}
hardware_interface::return_type DynamixelHardware::write(
  [[maybe_unused]] const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (dxl_status_ == DXL_OK || dxl_status_ == HW_ERROR) {
    dxl_comm_->WriteItemBuf();

    ChangeDxlTorqueState();

    CalcJointToTransmission();

    dxl_comm_->WriteMultiDxlData();

    is_write_in_error_ = false;
    write_error_duration_ = rclcpp::Duration(0, 0);

    return hardware_interface::return_type::OK;
  } else {
    write_error_duration_ = write_error_duration_ + period;

    RCLCPP_ERROR_STREAM(
      logger_,
      "Dynamixel Write Fail (Duration: " << write_error_duration_.seconds() * 1000 << "ms/" <<
        err_timeout_ms_ << "ms)");

    if (write_error_duration_.seconds() * 1000 >= err_timeout_ms_) {
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }
}

DxlError DynamixelHardware::CheckError(DxlError dxl_comm_err)
{
  DxlError error_state = DxlError::OK;
  dxl_status_ = DXL_OK;

  // check comm error
  if (dxl_comm_err != DxlError::OK) {
    RCLCPP_ERROR_STREAM_THROTTLE(
      logger_, clock_, 1000,
      "Communication Fail --> " << Dynamixel::DxlErrorToString(dxl_comm_err));
    dxl_status_ = COMM_ERROR;
    return dxl_comm_err;
  }

  const auto & hdl_trans_states_ = device_configuration_.hdl_trans_states_;
  auto & dxl_hw_err_ = device_configuration_.dxl_hw_err_;
  // check hardware error
  for (size_t i = 0; i < num_of_transmissions_; i++) {
    for (size_t j = 0; j < hdl_trans_states_.at(i).interface_name_vec.size(); j++) {
      if (hdl_trans_states_.at(i).interface_name_vec.at(j) == "Hardware Error Status") {
        dxl_hw_err_[hdl_trans_states_.at(i).id] =
          static_cast<uint8_t>(*hdl_trans_states_.at(i).value_ptr_vec.at(j));
        uint8_t hw_error_status = static_cast<uint8_t>(dxl_hw_err_[hdl_trans_states_.at(i).id]);
        std::string error_string = "";

        // Check each bit in the hardware error status
        for (int bit = 0; bit < 8; ++bit) {
          if (hw_error_status & (1 << bit)) {
            const HardwareErrorStatusBitInfo * bit_info = get_hardware_error_status_bit_info(bit);
            if (bit_info) {
              error_string += bit_info->label;
              error_string += " (" + std::string(bit_info->description) + ")/ ";
            } else {
              error_string += "Unknown Error Bit " + std::to_string(bit) + "/ ";
            }
          }
        }

        if (!error_string.empty()) {
          RCLCPP_ERROR_STREAM_THROTTLE(
            logger_, clock_, 1000,
            "Dynamixel Hardware Error States [ ID:" <<
              static_cast<int>(hdl_trans_states_.at(i).id) << "] --> " <<
              "0x" << std::hex << static_cast<int>(hw_error_status) << std::dec <<
              " (" << static_cast<int>(hw_error_status) << "): " << error_string);
          dxl_status_ = HW_ERROR;
          error_state = DxlError::DXL_HARDWARE_ERROR;
        }
      }
      if (hdl_trans_states_.at(i).interface_name_vec.at(j) == "Error Code") {
        dxl_error_code_[hdl_trans_states_.at(i).id] =
          static_cast<uint8_t>(*hdl_trans_states_.at(i).value_ptr_vec.at(j));
        uint8_t error_code = static_cast<uint8_t>(dxl_error_code_[hdl_trans_states_.at(i).id]);

        if (error_code != 0x00) {
          const ErrorCodeInfo * error_info = get_error_code_info(error_code);
          if (error_info) {
            RCLCPP_ERROR_STREAM_THROTTLE(
              logger_, clock_, 1000,
              "Dynamixel Error Code [ ID:" <<
                static_cast<int>(hdl_trans_states_.at(i).id) << "] --> " <<
                "0x" << std::hex << static_cast<int>(error_code) << std::dec <<
                " (" << error_info->label << "): " << error_info->description);
          } else {
            RCLCPP_ERROR_STREAM_THROTTLE(
              logger_, clock_, 1000,
              "Dynamixel Error Code [ ID:" <<
                static_cast<int>(hdl_trans_states_.at(i).id) << "] --> " <<
                "0x" << std::hex << static_cast<int>(error_code) << std::dec <<
                " (Unknown Error Code)");
          }
          dxl_status_ = HW_ERROR;
          error_state = DxlError::DXL_HARDWARE_ERROR;
        }
      }
    }
  }

  for (size_t i = 0; i < num_of_joints_; i++) {
    for (size_t j = 0; j < hdl_joint_states_.at(i).interface_name_vec.size(); j++) {
      if (hdl_joint_states_.at(i).interface_name_vec.at(j) == HW_IF_HARDWARE_STATE) {
        *hdl_joint_states_.at(i).value_ptr_vec.at(j) = error_state;
      }
    }
  }

  return error_state;
}

bool DynamixelHardware::CommReset()
{
  dxl_status_ = REBOOTING;
  stop();
  RCLCPP_INFO_STREAM(logger_, "Communication Reset Start");
  dxl_comm_->RWDataReset();

  auto start_time = this->now();
  while ((this->now() - start_time) < rclcpp::Duration(3, 0)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    RCLCPP_INFO_STREAM(logger_, "Reset Start");
    bool result = true;
    for (auto pr : device_configuration_.dxl_comm_id_id_) {
      if (dxl_comm_->Reboot(pr.first) != DxlError::OK) {
        RCLCPP_ERROR_STREAM(logger_, "Cannot reboot dynamixel! :(");
        result = false;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    if (!result) {continue;}
    // if (!InitControllerItems()) {continue;}
    // if (!InitDxlItems()) {continue;}
    if (!device_configuration_.InitDxlReadItems(*dxl_comm_, devices_)) {continue;}
    if (!device_configuration_.InitDxlWriteItems(*dxl_comm_, devices_)) {continue;}

    RCLCPP_INFO_STREAM(logger_, "RESET Success");
    std::this_thread::sleep_for(std::chrono::seconds(1));
    start();
    dxl_status_ = DXL_OK;
    return true;
  }
  RCLCPP_ERROR_STREAM(logger_, "RESET Failure");
  std::this_thread::sleep_for(std::chrono::seconds(1));
  start();
  return false;
}

void DynamixelHardware::ReadSensorData(const HandlerVarType & sensor)
{
  for (auto item : sensor.interface_name_vec) {
    for (size_t i = 0; i < hdl_sensor_states_.size(); i++) {
      for (size_t j = 0; j < hdl_sensor_states_.at(i).interface_name_vec.size(); j++) {
        if (hdl_sensor_states_.at(i).name == sensor.name &&
          hdl_sensor_states_.at(i).interface_name_vec.at(j) == item)
        {
          *hdl_sensor_states_.at(i).value_ptr_vec.at(j) = *sensor.value_ptr_vec.at(j);
        }
      }
    }
  }
}

bool DynamixelHardware::SetMatrix()
{
  return transmission_.SetMatrix(num_of_joints_, num_of_transmissions_, info_.hardware_parameters);
}

void DynamixelHardware::CalcTransmissionToJoint()
{
  transmission_.CalcTransmissionToJoint(
    hdl_joint_states_, device_configuration_.hdl_trans_states_, conversion_joint_name_,
    use_revolute_to_prismatic_ ? &gripper_calibration_ : nullptr);
}

void DynamixelHardware::CalcJointToTransmission()
{
  transmission_.CalcJointToTransmission(
    device_configuration_.hdl_trans_commands_, hdl_joint_commands_, conversion_dxl_name_,
    use_revolute_to_prismatic_ ? &gripper_calibration_ : nullptr);
}

void DynamixelHardware::SyncJointCommandWithStates()
{
  for (auto & it_states : hdl_joint_states_) {
    for (auto & it_commands : hdl_joint_commands_) {
      if (it_states.name == it_commands.name) {
        std::string pos_cmd_name = hardware_interface::HW_IF_POSITION;
        // Find index in command interfaces
        auto cmd_it = std::find(
          it_commands.interface_name_vec.begin(),
          it_commands.interface_name_vec.end(),
          pos_cmd_name);
        if (cmd_it == it_commands.interface_name_vec.end()) {
          RCLCPP_WARN_STREAM(
            logger_,
            "No position interface found in command interfaces for joint '" <<
              it_commands.name << "'. Skipping sync!");
          continue;
        }
        size_t cmd_idx = std::distance(it_commands.interface_name_vec.begin(), cmd_it);
        // Find index in state interfaces
        auto state_it = std::find(
          it_states.interface_name_vec.begin(),
          it_states.interface_name_vec.end(),
          pos_cmd_name);
        if (state_it == it_states.interface_name_vec.end()) {
          RCLCPP_WARN_STREAM(
            logger_,
            "No position interface found in state interfaces for joint '" <<
              it_states.name << "'. Skipping sync!");
          continue;
        }
        size_t state_idx = std::distance(it_states.interface_name_vec.begin(), state_it);
        // Sync the value
        *it_commands.value_ptr_vec.at(cmd_idx) = *it_states.value_ptr_vec.at(state_idx);
        RCLCPP_INFO_STREAM(
          logger_, "Sync joint state to command (joint: " << it_states.name << ", " <<
            it_commands.interface_name_vec.at(cmd_idx).c_str() << ", " <<
            *it_commands.value_ptr_vec.at(cmd_idx) << " <- " <<
            it_states.interface_name_vec.at(state_idx).c_str() << ", " <<
            *it_states.value_ptr_vec.at(state_idx));
      }
    }
  }
}

void DynamixelHardware::ChangeDxlTorqueState()
{
  if (device_configuration_.torque_enabled_comm_id_id_.size() == 0) {
    return;
  }

  if (dxl_torque_status_ == REQUESTED_TO_ENABLE) {
    RCLCPP_WARN_STREAM(logger_, "Requested to enable torque, Enabling torque for all Dynamixels");
    dxl_comm_->DynamixelEnable(device_configuration_.torque_enabled_comm_id_id_);
    SyncJointCommandWithStates();
  } else if (dxl_torque_status_ == REQUESTED_TO_DISABLE) {
    RCLCPP_WARN_STREAM(logger_, "Requested to disable torque, Disabling torque for all Dynamixels");
    dxl_comm_->DynamixelDisable(device_configuration_.torque_enabled_comm_id_id_);
    SyncJointCommandWithStates();
  }

  // Aggregate across all devices; if any OFF, report DISABLED
  auto torque_state_map = dxl_comm_->GetDxlTorqueState();
  for (const auto & single_torque_state : torque_state_map) {
    if (single_torque_state.second == TORQUE_OFF) {
      dxl_torque_status_ = TORQUE_DISABLED;
      return;
    }
  }
  dxl_torque_status_ = TORQUE_ENABLED;
}

void DynamixelHardware::get_dxl_data_srv_callback(
  const std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Request> request,
  std::shared_ptr<dynamixel_interfaces::srv::GetDataFromDxl::Response> response)
{
  uint8_t id = static_cast<uint8_t>(request->id);
  std::string name = request->item_name;

  if (dxl_comm_->InsertReadItemBuf(id, name) != DxlError::OK) {
    RCLCPP_ERROR_STREAM(logger_, "get_dxl_data_srv_callback InsertReadItemBuf");

    response->result = false;
    return;
  }
  double timeout_sec = request->timeout_sec;
  if (timeout_sec == 0.0) {
    timeout_sec = 1.0;
  }
  rclcpp::Time t_start = rclcpp::Clock().now();
  while (dxl_comm_->CheckReadItemBuf(id, name) == false) {
    if ((rclcpp::Clock().now() - t_start).seconds() > timeout_sec) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "get_dxl_data_srv_callback Timeout : " << (rclcpp::Clock().now() - t_start).seconds() );
      response->result = false;
      return;
    }
  }

  response->item_data = dxl_comm_->GetReadItemDataBuf(id, name);
  response->result = true;
}

void DynamixelHardware::set_dxl_data_srv_callback(
  const std::shared_ptr<dynamixel_interfaces::srv::SetDataToDxl::Request> request,
  std::shared_ptr<dynamixel_interfaces::srv::SetDataToDxl::Response> response)
{
  uint8_t dxl_id = static_cast<uint8_t>(request->id);
  uint32_t dxl_data = static_cast<uint32_t>(request->item_data);
  if (dxl_comm_->InsertWriteItemBuf(dxl_id, request->item_name, dxl_data) == DxlError::OK) {
    response->result = true;
  } else {
    response->result = false;
  }
}

void DynamixelHardware::reboot_dxl_srv_callback(
  [[maybe_unused]] const std::shared_ptr<dynamixel_interfaces::srv::RebootDxl::Request> request,
  std::shared_ptr<dynamixel_interfaces::srv::RebootDxl::Response> response)
{
  if (CommReset()) {
    response->result = true;
    RCLCPP_INFO_STREAM(logger_, "[reboot_dxl_srv_callback] SUCCESS");
  } else {
    response->result = false;
    RCLCPP_INFO_STREAM(logger_, "[reboot_dxl_srv_callback] FAIL");
  }
}

void DynamixelHardware::set_dxl_torque_srv_callback(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  if (request->data) {
    if (dxl_torque_status_ == TORQUE_ENABLED) {
      response->success = true;
      response->message = "Already enabled.";
      RCLCPP_INFO_STREAM(logger_, "Requested to enable torque, but already enabled.");
      return;
    } else {
      dxl_torque_status_ = REQUESTED_TO_ENABLE;
    }
  } else {
    if (dxl_torque_status_ == TORQUE_DISABLED) {
      response->success = true;
      response->message = "Already disabled.";
      RCLCPP_INFO_STREAM(logger_, "Requested to disable torque, but already disabled.");
      return;
    } else {
      dxl_torque_status_ = REQUESTED_TO_DISABLE;
    }
  }
  response->success = true;
  response->message = "Success to write request.";

  // auto start = std::chrono::steady_clock::now();
  // while (std::chrono::steady_clock::now() - start < std::chrono::seconds(1)) {
  //   if (dxl_torque_status_ == TORQUE_ENABLED) {
  //     if (request->data) {
  //       response->success = true;
  //       response->message = "Success to enable.";
  //     } else {
  //       response->success = false;
  //       response->message = "Fail to enable.";
  //     }
  //     return;
  //   } else if (dxl_torque_status_ == TORQUE_DISABLED) {
  //     if (!request->data) {
  //       response->success = true;
  //       response->message = "Success to disable.";
  //     } else {
  //       response->success = false;
  //       response->message = "Fail to disable.";
  //     }
  //     return;
  //   }
  //   // std::this_thread::sleep_for(std::chrono::milliseconds(50));
  // }
  // response->success = false;
  // response->message = "Fail to write requeset. main thread is not running.";
}

void DynamixelHardware::initRevoluteToPrismaticParam()
{
  if (info_.hardware_parameters.find("revolute_to_prismatic_dxl") !=
    info_.hardware_parameters.end())
  {
    conversion_dxl_name_ = info_.hardware_parameters.at("revolute_to_prismatic_dxl");
  }

  if (info_.hardware_parameters.find("revolute_to_prismatic_joint") !=
    info_.hardware_parameters.end())
  {
    conversion_joint_name_ = info_.hardware_parameters.at("revolute_to_prismatic_joint");
  }

  if (info_.hardware_parameters.find("prismatic_min") != info_.hardware_parameters.end()) {
    prismatic_min_ = std::stod(info_.hardware_parameters.at("prismatic_min"));
  }

  if (info_.hardware_parameters.find("prismatic_max") != info_.hardware_parameters.end()) {
    prismatic_max_ = std::stod(info_.hardware_parameters.at("prismatic_max"));
  }

  if (info_.hardware_parameters.find("revolute_min") != info_.hardware_parameters.end()) {
    revolute_min_ = std::stod(info_.hardware_parameters.at("revolute_min"));
  }

  if (info_.hardware_parameters.find("revolute_max") != info_.hardware_parameters.end()) {
    revolute_max_ = std::stod(info_.hardware_parameters.at("revolute_max"));
  }

  gripper_calibration_.initRevoluteToPrismaticParam(
    revolute_min_, revolute_max_, prismatic_min_, prismatic_max_);
}

std::string DynamixelHardware::getErrorSummary(uint8_t id) const
{
  std::ostringstream summary;
  summary << "Dynamixel ID " << static_cast<int>(id) << " Error Summary:\n";

  // Check hardware error status
  auto hw_err_it = device_configuration_.dxl_hw_err_.find(id);
  if (hw_err_it != device_configuration_.dxl_hw_err_.end() && hw_err_it->second != 0) {
    uint8_t hw_error_status = static_cast<uint8_t>(hw_err_it->second);
    summary << "  Hardware Error Status: 0x" << std::hex << static_cast<int>(hw_error_status)
            << std::dec << " (" << static_cast<int>(hw_error_status) << ")\n";

    for (int bit = 0; bit < 8; ++bit) {
      if (hw_error_status & (1 << bit)) {
        const HardwareErrorStatusBitInfo * bit_info = get_hardware_error_status_bit_info(bit);
        if (bit_info) {
          summary << "    Bit " << bit << ": " << bit_info->label
                  << " - " << bit_info->description << "\n";
        } else {
          summary << "    Bit " << bit << ": Unknown Error\n";
        }
      }
    }
  }

  // Check error code
  auto error_code_it = dxl_error_code_.find(id);
  if (error_code_it != dxl_error_code_.end() && error_code_it->second != 0x00) {
    uint8_t error_code = static_cast<uint8_t>(error_code_it->second);
    summary << "  Error Code: 0x" << std::hex << static_cast<int>(error_code)
            << std::dec << " (" << static_cast<int>(error_code) << ")\n";

    const ErrorCodeInfo * error_info = get_error_code_info(error_code);
    if (error_info) {
      summary << "    " << error_info->label << " - " << error_info->description << "\n";
    } else {
      summary << "    Unknown Error Code\n";
    }
  }

  // Check if no errors
  if ((hw_err_it == device_configuration_.dxl_hw_err_.end() || hw_err_it->second == 0) &&
    (error_code_it == dxl_error_code_.end() || error_code_it->second == 0x00))
  {
    summary << "  No errors detected\n";
  }

  return summary.str();
}

std::string DynamixelHardware::getAllErrorSummaries() const
{
  std::ostringstream all_summaries;
  all_summaries << "=== All Dynamixel Error Summaries ===\n";

  // Get all unique IDs from both error maps
  std::set<uint8_t> all_ids;
  for (const auto & pair : device_configuration_.dxl_hw_err_) {
    all_ids.insert(pair.first);
  }
  for (const auto & pair : dxl_error_code_) {
    all_ids.insert(pair.first);
  }

  if (all_ids.empty()) {
    all_summaries << "No Dynamixel IDs found in error maps.\n";
  } else {
    for (uint8_t id : all_ids) {
      all_summaries << getErrorSummary(id) << "\n";
    }
  }

  all_summaries << "=====================================\n";
  return all_summaries.str();
}

}  // namespace dynamixel_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  dynamixel_hardware_interface::DynamixelHardware,
  hardware_interface::SystemInterface
)
