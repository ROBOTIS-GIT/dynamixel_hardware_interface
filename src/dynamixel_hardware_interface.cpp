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

#include <charconv>
#include <chrono>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <string>
#include <iomanip>
#include <sstream>
#include <thread>
#include <filesystem>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace dynamixel_hardware_interface
{

DynamixelHardware::DynamixelHardware()
: logger_(rclcpp::get_logger("dynamixel_hardware_interface"))
{
  err_timeout_ms_ = 500;
  start_timeout_ms_ = 500;
  disable_runtime_error_timeout_ = false;
  is_read_in_error_ = false;
  read_error_duration_ = rclcpp::Duration(0, 0);
}

DynamixelHardware::~DynamixelHardware()
{
  stop();

  if (rclcpp::ok()) {
    RCLCPP_INFO(logger_, "Shutting down DynamixelHardware...");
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

  try {
    setupDiagnostics();
    recordStartupDiagnostics();
    const auto result = initializeHardware();
    if (health_channel_) {
      health_channel_->phase(
        result == hardware_interface::CallbackReturn::SUCCESS ?
        diagnostics::Phase::Ready : diagnostics::Phase::Failed, diagnostics::steadyNowNs());
    }
    recordStartupDiagnostics();
    return result;
  } catch (const std::exception & error) {
    if (health_channel_) {
      health_channel_->failure(error.what(), diagnostics::steadyNowNs());
    }
    try {
      recordStartupDiagnostics();
    } catch (const std::exception & journal_error) {
      RCLCPP_ERROR(logger_, "Startup diagnostics could not be saved: %s", journal_error.what());
    }
    RCLCPP_ERROR(logger_, "Hardware initialization failed: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
}

hardware_interface::CallbackReturn DynamixelHardware::initializeHardware()
{
  const auto recovery = info_.hardware_parameters.find("recovery_enabled");
  recovery_enabled_ = recovery != info_.hardware_parameters.end() &&
    (recovery->second == "true" || recovery->second == "1");
  if (health_channel_) {health_channel_->recoveryEnabled(recovery_enabled_);}
  const auto rearm = info_.hardware_parameters.find("recovery_auto_rearm");
  recovery_auto_rearm_ = recovery_enabled_ && rearm != info_.hardware_parameters.end() &&
    (rearm->second == "true" || rearm->second == "1");
  const auto mode = info_.hardware_parameters.find("recovery_rearm_mode");
  if (mode != info_.hardware_parameters.end()) {
    if (mode->second != "startup" && mode->second != "damping") {
      throw std::invalid_argument("recovery_rearm_mode must be startup or damping");
    }
    recovery_startup_mode_ = mode->second == "startup";
  }
  if (recovery_auto_rearm_) {
    if (!recovery_startup_mode_) {
      const auto gain = info_.hardware_parameters.find("recovery_damping_gain");
      if (gain == info_.hardware_parameters.end()) {
        throw std::invalid_argument("recovery_damping_gain must be explicit for auto rearm");
      }
      recovery_damping_gain_ = std::stod(gain->second);
      if (!std::isfinite(recovery_damping_gain_) || recovery_damping_gain_ <= 0 ||
        recovery_damping_gain_ > 5.0)
      {throw std::invalid_argument("recovery_damping_gain must be in (0, 5]");}
    }
    const auto topic = info_.hardware_parameters.find("recovery_permit_topic");
    recovery_gate_ = RecoveryGate::acquire(topic == info_.hardware_parameters.end() ?
        "/ai_sapiens/recovery/permit" : topic->second);
  }
  if (health_channel_) {health_channel_->recoveryState(recovery_auto_rearm_, false);}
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
  start_timeout_ms_ = err_timeout_ms_;
  if (info_.hardware_parameters.find("start_timeout_ms") != info_.hardware_parameters.end()) {
    try {
      start_timeout_ms_ = stod(info_.hardware_parameters["start_timeout_ms"]);
      if (!std::isfinite(start_timeout_ms_) || start_timeout_ms_ <= 0.0) {
        RCLCPP_ERROR_STREAM(
          logger_,
          "Invalid start_timeout_ms parameter: " << start_timeout_ms_ <<
            ", using error_timeout_ms value");
        start_timeout_ms_ = err_timeout_ms_;
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger_, "Failed to parse start_timeout_ms parameter: %s, using error_timeout_ms value",
        e.what());
      start_timeout_ms_ = err_timeout_ms_;
    }
  }
  if (info_.hardware_parameters.find("disable_runtime_error_timeout") !=
    info_.hardware_parameters.end())
  {
    const std::string & value = info_.hardware_parameters.at("disable_runtime_error_timeout");
    disable_runtime_error_timeout_ = (value == "true" || value == "1");
    if (disable_runtime_error_timeout_) {
      RCLCPP_WARN(
        logger_,
        "Runtime communication error timeout is disabled. Start timeout remains enabled.");
    }
  }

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

  const auto share =
    ament_index_cpp::get_package_share_path("dynamixel_hardware_interface").string();
  const auto legacy = info_.hardware_parameters.find("dynamixel_model_folder");
  std::vector<std::string> model_directories{
    share + (legacy == info_.hardware_parameters.end() ? "/param/dxl_model" : legacy->second)};
  const auto external = info_.hardware_parameters.find("dynamixel_model_paths");
  if (external != info_.hardware_parameters.end()) {
    std::istringstream paths(external->second);
    std::string path;
    while (std::getline(paths, path, ';')) {
      boost::trim(path);
      if (path.empty()) {throw std::invalid_argument("Empty dynamixel_model_paths entry");}
      if (path.rfind("package://", 0) == 0) {
        const auto slash = path.find('/', 10);
        if (slash == std::string::npos || slash == 10) {
          throw std::invalid_argument("Model package URI must include a package and directory");
        }
        const auto relative = std::filesystem::path(path.substr(slash + 1));
        for (const auto & part : relative) {
          if (part == "..") {throw std::invalid_argument("Parent traversal in model package URI");}
        }
        if (relative.is_absolute()) {throw std::invalid_argument("Absolute model package subpath");}
        model_directories.push_back(
          (std::filesystem::path(ament_index_cpp::get_package_share_path(
              path.substr(10, slash - 10))) / relative).string());
      } else {
        if (!std::filesystem::path(path).is_absolute()) {
          throw std::invalid_argument("Model paths must be absolute or package:// URIs");
        }
        model_directories.push_back(path);
      }
    }
  }
  diagnosticStage(diagnostics::Stage::Models);
  dxl_comm_ = std::make_unique<Dynamixel>(model_directories);
  if (health_channel_) {dxl_comm_->enableTimingDiagnostics();}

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
  dxl_comm_->EnableResponseEvidence(diagnostics_response_evidence_enabled_);
  diagnosticStage(diagnostics::Stage::Parameters);
  for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
    if (gpio.parameters.find("ID") == gpio.parameters.end()) {
      RCLCPP_ERROR_STREAM(logger_, "ID is not found in gpio parameters");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (gpio.parameters.find("type") == gpio.parameters.end()) {
      RCLCPP_ERROR_STREAM(logger_, "type is not found in gpio parameters");
      return hardware_interface::CallbackReturn::ERROR;
    }

    uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
    uint8_t comm_id = (gpio.parameters.find("comm_id") != gpio.parameters.end()) ?
      static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id"))) : id;
    const std::string & type = gpio.parameters.at("type");

    if (type == "dxl") {
      dxl_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "sensor") {
      sensor_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "controller") {
      controller_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "virtual_dxl") {
      dxl_comm_->ReadDxlModelFile(
        comm_id, id,
        static_cast<uint16_t>(stoi(gpio.parameters.at("model_num"))));
      virtual_dxl_comm_id_id_.emplace_back(comm_id, id);
    } else if (type == "virtual_sensor") {
      dxl_comm_->ReadDxlModelFile(
        comm_id, id,
        static_cast<uint16_t>(stoi(gpio.parameters.at("model_num"))));
    } else {
      RCLCPP_ERROR_STREAM(logger_, "Invalid DXL / Sensor type");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  uint32_t optimized_sync_read_return_delay_us = 0;
  const auto sync_deadline = info_.hardware_parameters.find("sync_read_rx_timeout_us");
  if (sync_deadline != info_.hardware_parameters.end()) {
    try {
      size_t parsed = 0;
      const auto deadline = std::stoul(sync_deadline->second, &parsed);
      if (parsed != sync_deadline->second.size() || deadline == 0 || deadline > 100000) {
        throw std::invalid_argument("sync read deadline out of range");
      }
      dxl_comm_->SetSyncReadRxTimeout(static_cast<uint32_t>(deadline));
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger_, "Invalid sync_read_rx_timeout_us: %s", error.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  int32_t optimized_sync_read_timeout_margin_us = 0;
  uint32_t optimized_sync_read_rx_timeout_us = 500;
  uint32_t optimized_sync_read_period_us = 0;
  if (info_.hardware_parameters.find("optimized_sync_read_return_delay_us") !=
    info_.hardware_parameters.end())
  {
    optimized_sync_read_return_delay_us = static_cast<uint32_t>(
      std::stoul(info_.hardware_parameters.at("optimized_sync_read_return_delay_us")));
  }
  if (info_.hardware_parameters.find("optimized_sync_read_timeout_margin_us") !=
    info_.hardware_parameters.end())
  {
    optimized_sync_read_timeout_margin_us = static_cast<int32_t>(
      std::stol(info_.hardware_parameters.at("optimized_sync_read_timeout_margin_us")));
  }
  if (info_.hardware_parameters.find("optimized_sync_read_rx_timeout_us") !=
    info_.hardware_parameters.end())
  {
    optimized_sync_read_rx_timeout_us = static_cast<uint32_t>(
      std::stoul(info_.hardware_parameters.at("optimized_sync_read_rx_timeout_us")));
  }
  if (info_.hardware_parameters.find("optimized_sync_read_period_us") !=
    info_.hardware_parameters.end())
  {
    optimized_sync_read_period_us = static_cast<uint32_t>(
      std::stoul(info_.hardware_parameters.at("optimized_sync_read_period_us")));
  }
  if (optimized_sync_read_period_us > 0) {
    optimized_sync_read_nominal_period_usec_ = static_cast<double>(optimized_sync_read_period_us);
    optimized_sync_read_nominal_period_valid_ = true;
  }
  const auto read_only = info_.hardware_parameters.find("optimized_read_only");
  if (read_only != info_.hardware_parameters.end() &&
    (read_only->second == "true" || read_only->second == "1"))
  {
    if (!info_.joints.empty() ||
      std::any_of(info_.gpios.begin(), info_.gpios.end(),
      [](const auto & gpio) {return !gpio.command_interfaces.empty();}))
    {
      RCLCPP_ERROR(logger_, "optimized_read_only requires a sensor-only interface");
      return hardware_interface::CallbackReturn::ERROR;
    }
    dxl_comm_->SetOptimizedReadOnly(true);
  }
  for (const auto & gpio : info_.gpios) {
    if (gpio.parameters.at("type") != "sensor" ||
      std::none_of(gpio.command_interfaces.begin(), gpio.command_interfaces.end(),
      [](const auto & command) {return command.name == "Optimized Read Dummy";}))
    {
      continue;
    }
    if (gpio.command_interfaces.size() != 1 ||
      info_.gpios.size() != 1 || !info_.joints.empty() ||
      (read_only != info_.hardware_parameters.end() &&
      (read_only->second == "true" || read_only->second == "1")))
    {
      RCLCPP_ERROR(logger_, "Unsupported command layout for sensor %s", gpio.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    dxl_comm_->EnableSensorDummyByte();
  }
  dxl_comm_->ObserveOptimizedHolds(hold_warnings_);
  if (!diagnostic_reporter_) {
    hold_warning_timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(200),
        [holds = hold_warnings_, logger = logger_, component = info_.name, port = port_name_]() {
          holds->report(logger, component, port);
      });
  }
  uint32_t transport_us = 0;
  const auto measured = info_.hardware_parameters.find("optimized_sync_read_transport_us");
  if (measured != info_.hardware_parameters.end()) {
    try {
      size_t parsed = 0;
      const auto value = std::stoul(measured->second, &parsed);
      if (parsed != measured->second.size() || value > UINT16_MAX) {
        throw std::invalid_argument("expected 0 through 65535 microseconds");
      }
      transport_us = static_cast<uint32_t>(value);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger_, "Invalid optimized_sync_read_transport_us: %s", error.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  dxl_comm_->SetOptimizedSyncReadTiming(
    optimized_sync_read_return_delay_us,
    optimized_sync_read_timeout_margin_us,
    optimized_sync_read_rx_timeout_us, transport_us);

  diagnosticStage(diagnostics::Stage::Port);
  std::optional<uint8_t> service_id;
  const auto service = info_.hardware_parameters.find("dynamixel_hub_service_id");
  if (service != info_.hardware_parameters.end()) {
    unsigned parsed{};
    const auto & text = service->second;
    const auto end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, parsed);
    if (result.ec != std::errc{} || result.ptr != end || parsed > 252) {
      RCLCPP_ERROR(logger_, "dynamixel_hub_service_id must be an integer in [0, 252]");
      return hardware_interface::CallbackReturn::ERROR;
    }
    service_id = static_cast<uint8_t>(parsed);
  }
  int busy_poll_us = Dynamixel::kDefaultBusyPollUs;
  const auto busy_poll = info_.hardware_parameters.find("busy_poll_us");
  if (busy_poll != info_.hardware_parameters.end()) {
    const auto & text = busy_poll->second;
    const auto end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, busy_poll_us);
    if (result.ec != std::errc{} || result.ptr != end || busy_poll_us < 0) {
      RCLCPP_ERROR(logger_, "busy_poll_us must be a nonnegative integer in microseconds");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  const auto port_result = dxl_comm_->SetupPort(port_name_, baud_rate_, service_id, busy_poll_us);
  if (port_result != DxlError::OK) {
    diagnosticStage(diagnostics::Stage::Port, -1, -1, port_result);
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (health_channel_) {health_channel_->baudRate(dxl_comm_->GetBaudRate());}

  std::vector<uint8_t> reboot_dxl;
  for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
    if (gpio.parameters.find("Reboot") != gpio.parameters.end() &&
      std::stoi(gpio.parameters.at("Reboot")) != 0)
    {
      reboot_dxl.push_back(static_cast<uint8_t>(stoi(gpio.parameters.at("ID"))));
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

  torque_enabled_comm_id_id_.clear();
  for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
    uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
    uint8_t comm_id = (gpio.parameters.find("comm_id") != gpio.parameters.end()) ?
      static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id"))) : id;
    const std::string & type = gpio.parameters.at("type");

    bool requires_ping = (type == "controller" || type == "dxl" || type == "sensor");
    if (requires_ping) {
      bool success = false;
      for (int attempt = 0; attempt < 10; ++attempt) {
        diagnosticStage(diagnostics::Stage::DeviceInit, comm_id, id);
        const auto init_result = dxl_comm_->InitDxlComm(comm_id, id);
        diagnosticStage(diagnostics::Stage::DeviceInit, comm_id, id, init_result);
        if (init_result == DxlError::OK) {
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
      diagnosticStage(diagnostics::Stage::TorqueInit, comm_id, id);
      const auto torque_result = dxl_comm_->InitTorqueStates(single_pair, disable_torque_at_init);
      if (torque_result != DxlError::OK) {
        diagnosticStage(diagnostics::Stage::TorqueInit, comm_id, id, torque_result);
        RCLCPP_ERROR_STREAM(
          logger_,
          "[comm_id:" << static_cast<int>(comm_id) <<
            "][ID:" << static_cast<int>(id) << "] Error: InitTorqueStates");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    diagnosticStage(diagnostics::Stage::InitItems, comm_id, id);
    if (!InitItem(gpio)) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "[comm_id:" << static_cast<int>(comm_id) <<
          "][ID:" << static_cast<int>(id) << "] Error: InitItem");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  diagnosticStage(diagnostics::Stage::ReadSetup);
  if (!InitDxlReadItems()) {
    RCLCPP_ERROR_STREAM(logger_, "Error: InitDxlReadItems");
    return hardware_interface::CallbackReturn::ERROR;
  }

  diagnosticStage(diagnostics::Stage::WriteSetup);
  if (!InitDxlWriteItems()) {
    RCLCPP_ERROR_STREAM(logger_, "Error: InitDxlWriteItems");
    return hardware_interface::CallbackReturn::ERROR;
  }

  diagnosticStage(diagnostics::Stage::Interfaces);
  if (num_of_transmissions_ != hdl_trans_commands_.size() &&
    num_of_transmissions_ != hdl_trans_states_.size())
  {
    RCLCPP_ERROR_STREAM(
      logger_, "Error: number of transmission " << num_of_transmissions_ << ", " <<
        hdl_trans_commands_.size() << ", " << hdl_trans_states_.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  hdl_joint_states_.clear();
  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    HandlerVarType temp_state;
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
    HandlerVarType temp_cmd;
    temp_cmd.name = joint.name;

    for (auto it : joint.command_interfaces) {
      if (hardware_interface::HW_IF_POSITION != it.name &&
        hardware_interface::HW_IF_VELOCITY != it.name &&
        hardware_interface::HW_IF_ACCELERATION != it.name &&
        hardware_interface::HW_IF_EFFORT != it.name &&
        hardware_interface::HW_IF_PROPORTIONAL_GAIN != it.name &&
        hardware_interface::HW_IF_DERIVATIVE_GAIN != it.name &&
        hardware_interface::HW_IF_FEEDFORWARD != it.name)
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
    HandlerVarType temp_state;
    temp_state.name = sensor.name;

    for (auto it : sensor.state_interfaces) {
      temp_state.interface_name_vec.push_back(it.name);
      temp_state.value_ptr_vec.push_back(std::make_shared<double>(0.0));
    }
    hdl_sensor_states_.push_back(temp_state);
  }

  state_mapping_.bind(
    hdl_joint_states_, hdl_trans_states_, transmission_to_joint_matrix_, ros2_to_dxl_state_map,
    use_revolute_to_prismatic_ ? conversion_joint_name_ : "", hardware_interface::HW_IF_POSITION);
  command_mapping_.bind(
    hdl_trans_commands_, hdl_joint_commands_, joint_to_transmission_matrix_, dxl_to_ros2_cmd_map,
    use_revolute_to_prismatic_ ? conversion_dxl_name_ : "", "Goal Position");
  sensor_bindings_ = detail::bindSensors(hdl_sensor_states_, hdl_gpio_sensor_states_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

void DynamixelHardware::setupDiagnostics()
{
  const auto & parameters = info_.hardware_parameters;
  const auto enabled = parameters.find("diagnostics_enabled");
  if (enabled == parameters.end()) {return;}
  auto enabled_value = enabled->second;
  std::transform(enabled_value.begin(), enabled_value.end(), enabled_value.begin(),
    [](unsigned char character) {return std::tolower(character);});
  if (enabled_value == "false" || enabled_value == "0") {
    return;
  }
  if (enabled_value != "true" && enabled_value != "1") {
    throw std::invalid_argument("diagnostics_enabled must be true/false or 1/0");
  }
  auto parameter = [&parameters](const char * key, const char * fallback) {
      const auto found = parameters.find(key);
      return found == parameters.end() ? std::string(fallback) : found->second;
    };
  auto evidence = parameter("diagnostics_response_evidence_enabled", "false");
  std::transform(evidence.begin(), evidence.end(), evidence.begin(),
    [](unsigned char character) {return std::tolower(character);});
  if (evidence != "true" && evidence != "false" && evidence != "1" && evidence != "0") {
    throw std::invalid_argument("diagnostics_response_evidence_enabled must be true/false or 1/0");
  }
  diagnostics_response_evidence_enabled_ = evidence == "true" || evidence == "1";
  const auto scope = parameter("diagnostics_device_scope", "all");
  if (scope != "all" && scope != "direct_motors") {
    throw std::invalid_argument("diagnostics_device_scope must be all or direct_motors");
  }
  diagnostic_devices_.clear();
  for (const auto & gpio : info_.gpios) {
    const auto type = gpio.parameters.find("type");
    if (scope == "direct_motors" &&
      (type == gpio.parameters.end() || type->second != "dxl"))
    {
      continue;
    }
    const auto id = std::stoi(gpio.parameters.at("ID"));
    const auto comm = gpio.parameters.find("comm_id");
    const auto comm_id = comm == gpio.parameters.end() ? id : std::stoi(comm->second);
    if (id < 0 || id > 252 || comm_id < 0 || comm_id > 252) {
      throw std::invalid_argument("diagnostics: device ID outside 0..252");
    }
    bool already_listed = false;
    for (auto & device : diagnostic_devices_) {
      if (device.comm_id == comm_id && device.id == id) {
        // A physical device can expose both sensor and controller GPIO blocks.
        device.name += "," + gpio.name;
        already_listed = true;
        break;
      }
    }
    if (!already_listed) {
      const auto joint = gpio.parameters.find("diagnostic_joint");
      diagnostic_devices_.push_back({comm_id, id, gpio.name,
          joint == gpio.parameters.end() ? "" : joint->second,
          type == gpio.parameters.end() ? "" : type->second});
    }
  }
  if (scope == "direct_motors" && diagnostic_devices_.empty()) {
    throw std::invalid_argument("direct_motors diagnostics found no dxl GPIOs");
  }
  health_channel_ = std::make_unique<diagnostics::HealthChannel>(diagnostic_devices_.size());
  health_channel_->responseState(diagnostics_response_evidence_enabled_, false, false, 0, 0);
  diagnosticStage(diagnostics::Stage::Parameters);
  diagnostic_reporter_ = std::make_unique<diagnostics::DiagnosticReporter>(
    get_node(), *health_channel_, info_.name, parameter("port_name", "unknown"),
    diagnostic_devices_,
    std::stod(parameter("diagnostics_publish_rate", "5")),
    std::stod(parameter("diagnostics_stale_timeout_ms", "500")), hold_warnings_);
  const auto env_directory = std::getenv("DHI_DIAGNOSTICS_STARTUP_DIRECTORY");
  const auto env_run = std::getenv("DHI_DIAGNOSTICS_RUN_ID");
  const auto directory = parameter(
    "diagnostics_startup_directory", env_directory ? env_directory : "");
  const auto run_id = parameter("diagnostics_run_id", env_run ? env_run : "");
  if (!directory.empty() || !run_id.empty()) {
    startup_journal_ = std::make_unique<diagnostics::StartupJournal>(directory, run_id, info_.name);
  }
}

void DynamixelHardware::recordStartupDiagnostics()
{
  if (!startup_journal_ || !health_channel_) {return;}
  const auto port = info_.hardware_parameters.find("port_name");
  startup_journal_->record(
    health_channel_->ownerSnapshot(),
    port == info_.hardware_parameters.end() ? "unknown" : port->second, diagnostic_devices_);
}

void DynamixelHardware::bindDiagnostics()
{
  if (!health_channel_) {return;}
  health_channel_->busProtocol(dxl_comm_->GetBusProtocol());
  for (std::size_t i = 0; i < diagnostic_devices_.size(); ++i) {
    const auto & identity = diagnostic_devices_[i];
    health_channel_->setFirmwareVersion(
      i, dxl_comm_->GetFirmwareVersion(identity.comm_id, identity.id));
    const double * error_code = nullptr;
    const double * hardware_error = nullptr;
    const double * estop_active = nullptr;
    const double * imu_count = nullptr, * imu_sequence = nullptr, * imu_validity = nullptr;
    const double * imu_latched = nullptr, * imu_orientation = nullptr, * imu_gyro_cal = nullptr;
    bool in_read_group = false;
    for (const auto * handlers :
      {&hdl_trans_states_, &hdl_gpio_sensor_states_, &hdl_gpio_controller_states_})
    {
      for (const auto & handler : *handlers) {
        if (handler.comm_id != identity.comm_id || handler.id != identity.id) {continue;}
        in_read_group |= !handler.interface_name_vec.empty();
        for (std::size_t j = 0; j < handler.interface_name_vec.size(); ++j) {
          if (handler.interface_name_vec[j] == "Error Code") {
            error_code = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "Hardware Error Status") {
            hardware_error = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "E-stop Active") {
            estop_active = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "IMU Sample Count") {
            imu_count = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "IMU Sequence") {
            imu_sequence = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "IMU Validity Flags") {
            imu_validity = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "IMU Latched Fault Flags") {
            imu_latched = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "Orientation Status") {
            imu_orientation = handler.value_ptr_vec[j].get();
          } else if (handler.interface_name_vec[j] == "Gyro Cal Status") {
            imu_gyro_cal = handler.value_ptr_vec[j].get();
          }
        }
      }
    }
    health_channel_->bind(i, error_code, hardware_error, in_read_group, estop_active);
    health_channel_->bindImu(
      i, imu_count, imu_sequence, imu_validity, imu_latched, imu_orientation, imu_gyro_cal);
  }
}

void DynamixelHardware::diagnosticStage(diagnostics::Stage stage, int comm_id, int id, int result)
{
  if (health_channel_) {
    health_channel_->stage({stage, comm_id, id, result}, diagnostics::steadyNowNs());
  }
}

DxlError DynamixelHardware::readWithDiagnostics(double period_ms)
{
  auto result = dxl_comm_->ReadMultiDxlData(period_ms);
  if (command_snapshot_deferred_ && dxl_comm_->OptimizedSyncReadConfigured() &&
    result == DxlError::OK && !dxl_comm_->DidReadReceive())
  {
    // An unsent command must not reset the read timeout.
    result = DxlError::OPTIMIZED_NO_TRANSFER;
  }
  if (health_channel_) {
    const auto sdk = dxl_comm_->LastReadSdkResult();
    health_channel_->busProtocol(dxl_comm_->GetBusProtocol());
    const auto now_ns = diagnostics::steadyNowNs();
    if (diagnostics_response_evidence_enabled_) {
      const auto & evidence = dxl_comm_->LastResponseEvidence();
      const bool current = dxl_comm_->ResponseEvidenceCurrent() && sdk.valid && sdk.result != 0;
      if (evidence.sequence && (evidence.sequence != response_last_sequence_ ||
        evidence.generation != response_last_generation_))
      {
        auto copy = evidence; copy.captured_ns = now_ns;
        health_channel_->response(copy);
        response_last_sequence_ = evidence.sequence;
        response_last_generation_ = evidence.generation;
      }
      health_channel_->responseState(true, dxl_comm_->ResponseEvidenceSupported(), current,
        evidence.generation, evidence.sequence);
    }
    if (result == DxlError::OPTIMIZED_NO_TRANSFER) {
      health_channel_->readWithoutTransfer(now_ns);
    } else {
      if (result == DxlError::OK && dxl_comm_->DidReadReceive()) {
        health_channel_->receivedGroup(now_ns);
      }
      health_channel_->read(result, dxl_comm_->DidReadReceive(), now_ns, sdk.valid, sdk.result);
    }
  }
  return result;
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr>
DynamixelHardware::on_export_state_interfaces()
{
  if (exported_states_.empty()) {
    for (const auto * handlers :
      {&hdl_trans_states_, &hdl_joint_states_, &hdl_sensor_states_, &hdl_gpio_controller_states_})
    {
      for (const auto & handler : *handlers) {
        if (handler.interface_name_vec.size() != handler.value_ptr_vec.size()) {
          throw std::runtime_error("State interface storage mismatch: " + handler.name);
        }
        for (size_t i = 0; i < handler.value_ptr_vec.size(); ++i) {
          auto interface = std::make_shared<hardware_interface::StateInterface>(
            handler.name, handler.interface_name_vec[i]);
          exported_states_.push_back({interface, handler.value_ptr_vec[i]});
        }
      }
    }
  }
  if (!publishExportedStates()) {throw std::runtime_error("Cannot initialize state interfaces");}
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> interfaces;
  interfaces.reserve(exported_states_.size());
  for (const auto & binding : exported_states_) {
    interfaces.push_back(binding.interface);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
DynamixelHardware::on_export_command_interfaces()
{
  if (exported_commands_.empty()) {
    struct CommandStorage
    {
      double value;
      hardware_interface::CommandInterface interface;

      CommandStorage(const std::string & name, const std::string & field, double initial_value)
      : value(initial_value), interface(name, field, &value) {}
    };

    for (const auto * handlers :
      {&hdl_trans_commands_, &hdl_joint_commands_, &hdl_gpio_controller_commands_})
    {
      for (const auto & handler : *handlers) {
        if (handler.interface_name_vec.size() != handler.value_ptr_vec.size()) {
          throw std::runtime_error("Command interface storage mismatch: " + handler.name);
        }
        for (size_t i = 0; i < handler.value_ptr_vec.size(); ++i) {
          const auto & value = handler.value_ptr_vec[i];
          auto storage = std::make_shared<CommandStorage>(
            handler.name, handler.interface_name_vec[i], *value);
          // ROS handles can outlive the hardware interface.
          hardware_interface::CommandInterface::SharedPtr interface(storage, &storage->interface);
          exported_commands_.push_back({std::move(interface), value, &storage->value});
        }
      }
    }
    command_read_locks_.reserve(exported_commands_.size());
  }
  if (!publishExportedCommands()) {
    throw std::runtime_error("Cannot initialize command interfaces");
  }
  std::vector<hardware_interface::CommandInterface::SharedPtr> interfaces;
  interfaces.reserve(exported_commands_.size());
  for (const auto & binding : exported_commands_) {
    interfaces.push_back(binding.interface);
  }
  return interfaces;
}

bool DynamixelHardware::publishExportedStates()
{
  bool all_published = true;
  for (const auto & binding : exported_states_) {
    if (!binding.interface->set_value(*binding.value)) {all_published = false;}
  }
  return all_published;
}

bool DynamixelHardware::publishExportedCommands()
{
  for (const auto & binding : exported_commands_) {
    if (!binding.interface->set_value(*binding.value)) {return false;}
  }
  return true;
}

bool DynamixelHardware::readExportedCommands()
{
  // Lock every command on the port before copying. Release all locks before bus I/O.
  using Clock = std::chrono::steady_clock;
  constexpr auto retry_window = std::chrono::microseconds(50);
  Clock::time_point deadline{};
  std::shared_mutex * busy_mutex = nullptr;
  do {
    if (busy_mutex && !std::shared_lock(*busy_mutex, std::try_to_lock).owns_lock()) {
      continue;
    }
    busy_mutex = nullptr;
    for (const auto & binding : exported_commands_) {
      auto & mutex = binding.interface->get_mutex();
      if (!command_read_locks_.emplace_back(mutex, std::try_to_lock).owns_lock()) {
        busy_mutex = &mutex;
        break;
      }
    }
    if (!busy_mutex) {
      for (const auto & binding : exported_commands_) {
        *binding.value = *binding.ros_value;
      }
    }
    command_read_locks_.clear();
    if (!busy_mutex) {return true;}

    if (deadline == Clock::time_point{}) {deadline = Clock::now() + retry_window;}
  } while (Clock::now() < deadline);
  return false;
}

hardware_interface::CallbackReturn DynamixelHardware::on_error(const rclcpp_lifecycle::State &)
{
  // The controller manager calls this with the async worker paused. Avoid blocking I/O.
  if (recovery_enabled_) {recovery_required_ = true;}
  recovery_damping_active_ = false;
  recovery_startup_active_ = false;
  recovery_prepared_ = false;
  if (health_channel_) {
    health_channel_->recoveryState(recovery_auto_rearm_, false);
    health_channel_->phase(diagnostics::Phase::Failed, diagnostics::steadyNowNs());
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DynamixelHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (recovery_enabled_) {recovery_required_ = true;}
  recovery_prepared_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DynamixelHardware::on_configure(const rclcpp_lifecycle::State &)
{
  if (!recovery_required_) {return hardware_interface::CallbackReturn::SUCCESS;}
  try {
    if (prepareRecovery()) {
      if (!publishExportedStates() || !publishExportedCommands()) {
        throw std::runtime_error("Cannot synchronize recovered interfaces");
      }
      // Jazzy 4.45.2 retains the previous async error across configure().
      prepare_for_activation();
      if (health_channel_) {
        health_channel_->phase(diagnostics::Phase::Inactive, diagnostics::steadyNowNs());
      }
      return hardware_interface::CallbackReturn::SUCCESS;
    }
  } catch (const std::exception & error) {
    if (health_channel_) {health_channel_->failure(error.what(), diagnostics::steadyNowNs());}
    RCLCPP_ERROR(logger_, "Recovery preparation failed: %s", error.what());
  }
  if (health_channel_) {
    health_channel_->phase(diagnostics::Phase::Failed, diagnostics::steadyNowNs());
  }
  return hardware_interface::CallbackReturn::FAILURE;
}

bool DynamixelHardware::prepareRecovery()
{
  recovery_prepared_ = false;
  if (!dxl_comm_ || dxl_comm_id_id_.empty() || !virtual_dxl_comm_id_id_.empty() ||
    !sensor_comm_id_id_.empty() || !controller_comm_id_id_.empty())
  {
    throw std::runtime_error("Recovery currently supports physical DXL-only components");
  }
  dxl_comm_->ResetCommunicationForRecovery();
  optimized_sync_read_rx_time_valid_ = false;
  for (const auto & device : dxl_comm_id_id_) {
    if (device.first != device.second) {
      throw std::runtime_error("Recovery requires physical DXL IDs without comm_id remapping");
    }
    diagnosticStage(diagnostics::Stage::DeviceInit, device.first, device.second);
    const auto result = dxl_comm_->InitDxlCommForRecovery(device.first, device.second);
    diagnosticStage(diagnostics::Stage::DeviceInit, device.first, device.second, result);
    if (result != DxlError::OK) {return false;}
  }
  for (const auto & device : dxl_comm_id_id_) {
    diagnosticStage(diagnostics::Stage::TorqueInit, device.first, device.second);
    auto result = dxl_comm_->InitTorqueStates({device}, true);
    uint32_t enabled = 1;
    if (result == DxlError::OK) {
      result = dxl_comm_->ReadItem(device.first, device.second, "Torque Enable", enabled);
    }
    if (result == DxlError::OK && enabled != 0) {result = DxlError::ITEM_WRITE_FAIL;}
    diagnosticStage(diagnostics::Stage::TorqueInit, device.first, device.second, result);
    if (result != DxlError::OK) {return false;}
  }
  hardware_started_ = false;
  torque_enabled_comm_id_id_.clear();
  for (const auto & gpio : info_.gpios) {
    const auto id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
    diagnosticStage(diagnostics::Stage::InitItems, id, id);
    if (!InitItem(gpio)) {return false;}
  }
  diagnosticStage(diagnostics::Stage::ReadSetup);
  if (!InitDxlReadItems(true)) {return false;}
  diagnosticStage(diagnostics::Stage::WriteSetup);
  if (!InitDxlWriteItems(true)) {return false;}
  if (recovery_auto_rearm_ && !dxl_comm_->OptimizedSyncReadConfigured()) {
    throw std::runtime_error(
        "Auto rearm denied: optimized protocol configuration was not restored");
  }
  const auto result = dxl_comm_->ReadConfiguredItemsForRecovery();
  if (health_channel_) {
    health_channel_->read(result, result == DxlError::OK, diagnostics::steadyNowNs(), false, 0);
  }
  if (CheckError(result) != DxlError::OK) {return false;}
  for (const auto & state : hdl_trans_states_) {
    bool has_fault = false;
    bool has_position = false;
    for (size_t i = 0; i < state.interface_name_vec.size(); ++i) {
      const auto & name = state.interface_name_vec[i];
      const double value = *state.value_ptr_vec[i];
      if (!std::isfinite(value)) {return false;}
      if (name == "Error Code" || name == "Hardware Error Status") {
        has_fault = true;
        if (value != 0.0) {return false;}
      }
      if (name == "Present Position") {has_position = true;}
    }
    if (!has_fault || !has_position) {
      throw std::runtime_error("Recovery requires position and fault registers for every motor");
    }
  }
  CalcTransmissionToJoint();
  for (auto & command : hdl_joint_commands_) {
    for (auto & value : command.value_ptr_vec) {
      *value = 0.0;
    }
  }
  for (auto & command : hdl_trans_commands_) {
    for (auto & value : command.value_ptr_vec) {
      *value = 0.0;
    }
  }
  SyncJointCommandWithStates();
  CalcJointToTransmission();
  if (recovery_auto_rearm_ && !recovery_startup_mode_) {bindRecoveryDamping();}
  is_read_in_error_ = false;
  read_error_duration_ = rclcpp::Duration(0, 0);
  recovery_prepared_ = true;
  return true;
}

void DynamixelHardware::bindRecoveryDamping()
{
  damping_targets_.clear();
  if (torque_enabled_comm_id_id_.size() != dxl_comm_id_id_.size()) {
    throw std::runtime_error("Auto rearm requires explicit Torque Enable for every motor");
  }
  const auto pointer = [](const HandlerVarType & handle, const std::string & name) {
      const auto it = std::find(handle.interface_name_vec.begin(), handle.interface_name_vec.end(),
        name);
      if (it == handle.interface_name_vec.end()) {
        throw std::runtime_error("Missing recovery damping interface: " + name);
      }
      return handle.value_ptr_vec.at(it - handle.interface_name_vec.begin()).get();
    };
  for (const auto & command : hdl_trans_commands_) {
    if (command.interface_name_vec.size() != 4) {
      throw std::runtime_error("Auto rearm requires all four MIT command interfaces");
    }
    const auto state = std::find_if(hdl_trans_states_.begin(), hdl_trans_states_.end(),
        [&command](const auto & h) {return h.id == command.id && h.comm_id == command.comm_id;});
    if (state == hdl_trans_states_.end()) {throw std::runtime_error("Missing motor state");}
    damping_targets_.push_back({pointer(*state, "Present Position"),
        pointer(command, "Goal Position"), pointer(command, "Current Offset"),
        pointer(command, "MIT P Gain"), pointer(command, "MIT D Gain")});
  }
}

bool DynamixelHardware::applyRecoveryDamping() noexcept
{
  if (damping_targets_.empty()) {return false;}
  for (const auto & target : damping_targets_) {
    if (!std::isfinite(*target.position)) {return false;}
    *target.goal = *target.position;
    *target.current = 0.0;
    *target.kp = 0.0;
    *target.kd = recovery_damping_gain_;
  }
  return true;
}

bool DynamixelHardware::recoveryPermitValid() const noexcept
{
  return recovery_gate_ && recovery_gate_->valid(diagnostics::steadyNowNs());
}

hardware_interface::CallbackReturn DynamixelHardware::rearmRecoveryDamping()
{
  if (!recovery_auto_rearm_ || !recovery_prepared_ || !recoveryPermitValid()) {
    RCLCPP_WARN(logger_, "Recovery activation denied: preparation/permit is missing");
    return hardware_interface::CallbackReturn::FAILURE;
  }
  diagnosticStage(diagnostics::Stage::Activation);
  const auto fail = [this](const std::string & reason) {
      RCLCPP_ERROR(logger_, "Recovery rearm failed [%s]: %s", info_.name.c_str(), reason.c_str());
      // A timed-out torque enable may have succeeded. Always send torque off on rollback.
      bool off_confirmed = true;
      dxl_comm_->ResetOptimizedSyncReadPipeline();
      for (const auto & device : dxl_comm_id_id_) {
        const auto result = dxl_comm_->WriteItem(device.first, device.second, "Torque Enable", 0);
        uint32_t enabled = 1;
        const auto read = dxl_comm_->ReadItem(device.first, device.second, "Torque Enable",
          enabled);
        off_confirmed &= result == DxlError::OK && read == DxlError::OK && enabled == 0;
      }
      recovery_prepared_ = false;
      recovery_damping_active_ = false;
      if (health_channel_) {
        health_channel_->recoveryState(recovery_auto_rearm_, false);
        const auto detail = "Recovery rearm failed: " + reason +
          (off_confirmed ? "; torque OFF confirmed" : "; torque OFF could not be confirmed");
        health_channel_->failure(detail.c_str(), diagnostics::steadyNowNs());
      }
      return hardware_interface::CallbackReturn::ERROR;
    };
  try {
    dxl_comm_->ResetOptimizedSyncReadPipeline();
    auto result = CheckError(dxl_comm_->ReadConfiguredItemsForRecovery());
    if (result != DxlError::OK) {
      return fail("state snapshot: " + Dynamixel::DxlErrorToString(result));
    }
    if (!applyRecoveryDamping()) {return fail("non-finite damping position");}
    for (const auto & device : dxl_comm_id_id_) {
      uint32_t mode = 0, torque = 1;
      result = dxl_comm_->ReadItem(device.first, device.second, "Operating Mode", mode);
      if (result != DxlError::OK || mode != 6) {
        return fail("ID " + std::to_string(device.second) + " Operating Mode=" +
          std::to_string(mode) + ": " + Dynamixel::DxlErrorToString(result));
      }
      result = dxl_comm_->ReadItem(device.first, device.second, "Torque Enable", torque);
      if (result != DxlError::OK || torque != 0) {
        return fail("ID " + std::to_string(device.second) + " Torque Enable=" +
          std::to_string(torque) + ": " + Dynamixel::DxlErrorToString(result));
      }
    }
    if (!recoveryPermitValid()) {return fail("permit expired before neutral write");}
    result = dxl_comm_->WriteConfiguredItemsForRecovery();
    if (result != DxlError::OK) {
      return fail("neutral write/readback: " + Dynamixel::DxlErrorToString(result));
    }
    // Require a fresh reply before re-enabling torque.
    result = dxl_comm_->WriteMultiDxlData();
    if (result != DxlError::OK) {
      return fail("optimized prime write: " + Dynamixel::DxlErrorToString(result));
    }
    result = CheckError(readWithDiagnostics(dxl_comm_->GetOptimizedSyncReadRxTimeoutMs()));
    if (result != DxlError::OK || !dxl_comm_->DidOptimizedSyncReadReceive()) {
      return fail("optimized response: " + Dynamixel::DxlErrorToString(result));
    }
    for (const auto & device : torque_enabled_comm_id_id_) {
      uint32_t enabled = 0;
      const auto id = "ID " + std::to_string(device.second);
      if (!recoveryPermitValid()) {return fail(id + " permit expired before Torque ON");}
      result = dxl_comm_->DynamixelEnable({device});
      if (result != DxlError::OK) {
        return fail(id + " Torque ON: " + Dynamixel::DxlErrorToString(result));
      }
      result = dxl_comm_->ReadItem(device.first, device.second, "Torque Enable", enabled);
      if (result != DxlError::OK || enabled != 1) {
        return fail(id + " Torque ON readback=" + std::to_string(enabled) + ": " +
          Dynamixel::DxlErrorToString(result));
      }
      if (!recoveryPermitValid()) {return fail(id + " permit expired after Torque ON");}
    }
    recovery_required_ = false;
    recovery_prepared_ = false;
    recovery_damping_active_ = true;
    hardware_started_ = true;
    if (health_channel_) {
      health_channel_->recoveryState(true, true);
      health_channel_->phase(diagnostics::Phase::Running, diagnostics::steadyNowNs());
    }
    RCLCPP_INFO(logger_, "Recovery active: damping latched, kp=0, feedforward=0, kd=%.3f",
      recovery_damping_gain_);
    return hardware_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger_, "Recovery rearm failed: %s", error.what());
    return fail(error.what());
  }
}

hardware_interface::CallbackReturn DynamixelHardware::rearmRecoveryStartup()
{
  if (!recovery_auto_rearm_ || !recovery_prepared_ || !recoveryPermitValid()) {
    RCLCPP_WARN(logger_, "Recovery startup denied: preparation/permit is missing");
    return hardware_interface::CallbackReturn::FAILURE;
  }
  diagnosticStage(diagnostics::Stage::Activation);
  try {
    if (start(StartMode::Recovery) != hardware_interface::CallbackReturn::SUCCESS) {
      throw std::runtime_error("startup activation failed");
    }
    for (const auto & device : torque_enabled_comm_id_id_) {
      uint32_t enabled = 0;
      if (!recoveryPermitValid() ||
        dxl_comm_->ReadItem(device.first, device.second, "Torque Enable",
          enabled) != DxlError::OK ||
        enabled != 1)
      {
        throw std::runtime_error("Torque ON/permit verification failed for ID " +
            std::to_string(device.second));
      }
    }
    if (!recoveryPermitValid()) {throw std::runtime_error("permit expired after startup");}
    recovery_required_ = false;
    recovery_prepared_ = false;
    recovery_startup_active_ = true;
    if (health_channel_) {
      health_channel_->recoveryState(true, false, true);
      health_channel_->phase(diagnostics::Phase::Running, diagnostics::steadyNowNs());
    }
    RCLCPP_INFO(logger_, "Recovery active: initial startup behavior restored; no damping latch");
    return hardware_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    // Startup may have enabled only some motors.
    bool off_confirmed = true;
    dxl_comm_->ResetOptimizedSyncReadPipeline();
    for (const auto & device : dxl_comm_id_id_) {
      const auto written = dxl_comm_->WriteItem(device.first, device.second, "Torque Enable", 0);
      uint32_t enabled = 1;
      const auto read = dxl_comm_->ReadItem(device.first, device.second, "Torque Enable", enabled);
      off_confirmed &= written == DxlError::OK && read == DxlError::OK && enabled == 0;
    }
    hardware_started_ = false;
    recovery_prepared_ = recovery_startup_active_ = false;
    const auto detail = std::string(error.what()) +
      (off_confirmed ? "; torque OFF confirmed" : "; torque OFF could not be confirmed");
    if (health_channel_) {
      health_channel_->recoveryState(recovery_auto_rearm_, false);
      health_channel_->failure(detail.c_str(), diagnostics::steadyNowNs());
    }
    RCLCPP_ERROR(logger_, "Recovery startup failed [%s]: %s", info_.name.c_str(), detail.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
}

hardware_interface::CallbackReturn DynamixelHardware::on_activate(
  [[maybe_unused]] const rclcpp_lifecycle::State & previous_state)
{
  command_snapshot_deferred_ = false;
  if (recovery_required_) {
    const auto result = recovery_startup_mode_ ? rearmRecoveryStartup() : rearmRecoveryDamping();
    if (result == hardware_interface::CallbackReturn::SUCCESS &&
      (!publishExportedStates() || !publishExportedCommands()))
    {return hardware_interface::CallbackReturn::ERROR;}
    return result;
  }
  diagnosticStage(diagnostics::Stage::Activation);
  if (health_channel_) {
    health_channel_->phase(diagnostics::Phase::Activating, diagnostics::steadyNowNs());
  }
  const auto result = start(StartMode::Activation);
  if (result == hardware_interface::CallbackReturn::SUCCESS &&
    (!publishExportedStates() || !publishExportedCommands()))
  {return hardware_interface::CallbackReturn::ERROR;}
  if (health_channel_) {
    health_channel_->phase(
      result == hardware_interface::CallbackReturn::SUCCESS ?
      diagnostics::Phase::Running : diagnostics::Phase::Failed, diagnostics::steadyNowNs());
  }
  return result;
}

hardware_interface::CallbackReturn DynamixelHardware::on_deactivate(
  [[maybe_unused]] const rclcpp_lifecycle::State & previous_state)
{
  const auto result = stop();
  if (recovery_damping_active_ || recovery_startup_active_) {
    recovery_required_ = true;
    recovery_damping_active_ = false;
    recovery_startup_active_ = false;
  }
  if (health_channel_) {
    health_channel_->recoveryState(recovery_auto_rearm_, false);
    health_channel_->phase(diagnostics::Phase::Inactive, diagnostics::steadyNowNs());
  }
  return result;
}

bool DynamixelHardware::exchangeAtStartup(InitialRequest request, StartupBudget & budget)
{
  using Clock = std::chrono::steady_clock;
  using Milliseconds = std::chrono::duration<double, std::milli>;
  const bool position = request == InitialRequest::Position;
  while (true) {
    const auto sent = position ? dxl_comm_->RequestOptimizedRead() : dxl_comm_->WriteMultiDxlData();
    if (sent != DxlError::OK) {
      RCLCPP_ERROR(logger_, "Initial request transmission failed");
      return false;
    }

    // Drain the reply from the previous write before sending a unicast torque command.
    const auto read_start = Clock::now();
    const auto result = readWithDiagnostics(0.0);
    const auto sdk = dxl_comm_->LastReadSdkResult();
    if (result == DxlError::SYNC_READ_FAIL && budget.retry_available &&
      dxl_comm_->OptimizedSyncReadConfigured() && dxl_comm_->DidOptimizedSyncReadAttempt() &&
      sdk.valid && (sdk.result == COMM_RX_TIMEOUT || sdk.result == COMM_RX_CORRUPT) &&
      (position || dxl_comm_->CanReplayInitialCommand()))
    {
      constexpr auto quiet = std::chrono::milliseconds(1);
      const auto timeout = Milliseconds(dxl_comm_->GetOptimizedSyncReadRxTimeoutMs());
      const auto deadline = budget.started + Milliseconds(start_timeout_ms_);
      if (Clock::now() + quiet + timeout < deadline) {
        budget.retry_available = false;
        RCLCPP_WARN(logger_, "Missing or corrupt initial response, retrying once before torque");
        std::this_thread::sleep_for(quiet);
        dxl_comm_->ResetOptimizedSyncReadPipeline();
        if (Clock::now() + timeout < deadline) {continue;}
      }
    }
    if (CheckError(result) != DxlError::OK) {return false;}
    if (budget.require_optimized && !dxl_comm_->OptimizedStartupStatusOk()) {return false;}
    if (!position && dxl_comm_->DidOptimizedSyncReadAttempt()) {
      optimized_sync_read_last_rx_time_ = read_start;
      optimized_sync_read_rx_time_valid_ = true;
    }
    return true;
  }
}

hardware_interface::CallbackReturn DynamixelHardware::start(StartMode mode)
{
  const bool recovering = mode == StartMode::Recovery;
  if (health_channel_) {health_channel_->resetTiming();}
  dxl_comm_->ResetByteOutputs();
  const auto start_time = std::chrono::steady_clock::now();
  const bool pipelined = mode == StartMode::Activation &&
    dxl_comm_->GetBusProtocol().write == diagnostics::GroupWrite::ReadAfterWrite;
  StartupBudget budget{start_time, recovering || dxl_comm_->OptimizedSyncReadConfigured(),
    pipelined};
  // Priming returns OK without a sample. Seed position commands from measured positions.
  const auto commands_position = [](const auto & joint) {
      const auto & names = joint.interface_name_vec;
      return std::find(names.begin(), names.end(), hardware_interface::HW_IF_POSITION) !=
             names.end();
    };
  if (pipelined &&
    std::any_of(hdl_joint_commands_.begin(), hdl_joint_commands_.end(), commands_position) &&
    !exchangeAtStartup(InitialRequest::Position, budget))
  {
    dxl_comm_->ResetOptimizedSyncReadPipeline();
    RCLCPP_ERROR(logger_, "Initial position missing, activation stopped before command write");
    return hardware_interface::CallbackReturn::ERROR;
  }
  while (!pipelined) {
    if (recovering && !recoveryPermitValid()) {return hardware_interface::CallbackReturn::ERROR;}
    const auto read_result = CheckError(readWithDiagnostics(0.0));
    if (read_result == DxlError::OK) {
      break;
    }
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start_time).count();
    if (elapsed_ms >= start_timeout_ms_) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Dynamixel Start Fail (Timeout: " << elapsed_ms << "ms/" <<
          start_timeout_ms_ << "ms): " << Dynamixel::DxlErrorToString(read_result));
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  CalcTransmissionToJoint();

  SyncJointCommandWithStates();

  CalcJointToTransmission();

  if (!exchangeAtStartup(InitialRequest::Command, budget)) {
    dxl_comm_->ResetOptimizedSyncReadPipeline();
    RCLCPP_ERROR(logger_, "Initial exchange failed, activation stopped before torque enable");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (torque_enabled_comm_id_id_.size() > 0) {
    RCLCPP_INFO_STREAM(logger_, "Enabling torque for Dynamixels");
    for (int i = 0; i < 10; i++) {
      if (recovering) {
        for (const auto & device : torque_enabled_comm_id_id_) {
          if (!recoveryPermitValid() || dxl_comm_->DynamixelEnable({device}) != DxlError::OK) {
            return hardware_interface::CallbackReturn::ERROR;
          }
        }
        break;
      } else if (dxl_comm_->DynamixelEnable(torque_enabled_comm_id_id_) == DxlError::OK) {
        break;
      }
      if (i == 9) {
        // A lost acknowledgement can leave the cached torque state stale.
        for (const auto & device : torque_enabled_comm_id_id_) {
          if (dxl_comm_->InitTorqueStates({device}, true) != DxlError::OK) {
            RCLCPP_ERROR(logger_, "Could not disable or verify torque for ID %u", device.second);
          }
        }
        RCLCPP_ERROR(logger_, "Torque enable failed; activation aborted");
        return hardware_interface::CallbackReturn::ERROR;
      }
      RCLCPP_ERROR_STREAM(logger_, "Failed to enable torque for Dynamixels, retry...");
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  hardware_started_ = true;
  RCLCPP_INFO_STREAM(logger_, "Dynamixel Hardware Start!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DynamixelHardware::stop()
{
  if (!hardware_started_) {
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  if (dxl_comm_) {
    dxl_comm_->ResetOptimizedSyncReadPipeline();
    dxl_comm_->DynamixelDisable(dxl_comm_id_id_);
    dxl_comm_->ResetOptimizedSyncReadPipeline();
    dxl_comm_->DynamixelDisable(virtual_dxl_comm_id_id_);
    dxl_comm_->ResetOptimizedSyncReadPipeline();
  } else {
    RCLCPP_ERROR_STREAM(logger_, "Dynamixel Hardware Stop Fail : dxl_comm_ is nullptr");
    return hardware_interface::CallbackReturn::ERROR;
  }

  hardware_started_ = false;
  RCLCPP_INFO_STREAM(logger_, "Dynamixel Hardware Stop!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DynamixelHardware::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!health_channel_) {return readCycle(time, period);}
  const auto start = diagnostics::steadyNowNs();
  const auto previous = health_channel_->validGroupResponses();
  const auto result = readCycle(time, period);
  const bool new_rx = previous != health_channel_->validGroupResponses() &&
    dxl_comm_->OptimizedSyncReadConfigured() && dxl_comm_->DidOptimizedSyncReadReceive();
  health_channel_->readTiming(start, diagnostics::steadyNowNs(),
    new_rx ? dxl_comm_->lastResponseArrivalNs() : 0);
  return result;
}

hardware_interface::return_type DynamixelHardware::readCycle(
  [[maybe_unused]] const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (recovery_required_) {return hardware_interface::return_type::OK;}
  double period_ms = period.seconds() * 1000;

  const auto optimized_sync_read_start_time = std::chrono::steady_clock::now();
  auto read_result = readWithDiagnostics(period_ms);
  const bool no_transfer = read_result == DxlError::OPTIMIZED_NO_TRANSFER;
  if (!no_transfer) {read_result = CheckError(read_result);}
  if (!no_transfer && read_result != DxlError::OK) {
    (void)publishExportedStates();
  }
  if ((recovery_damping_active_ || recovery_startup_active_) &&
    read_result == DxlError::DXL_HARDWARE_ERROR)
  {
    return hardware_interface::return_type::ERROR;
  }
  if (dxl_comm_->DidOptimizedSyncReadAttempt()) {
    optimized_sync_read_last_rx_time_ = optimized_sync_read_start_time;
    optimized_sync_read_rx_time_valid_ = true;
  }
  if (read_result != DxlError::OK && read_result != DxlError::DXL_HARDWARE_ERROR) {
    if (!is_read_in_error_) {
      is_read_in_error_ = true;
      read_error_duration_ = rclcpp::Duration(0, 0);
    }
    read_error_duration_ = read_error_duration_ + period;

    const double read_error_duration_ms = read_error_duration_.seconds() * 1000;
    const bool expired = !disable_runtime_error_timeout_ &&
      read_error_duration_ms >= err_timeout_ms_;
    if (no_transfer) {
      if (expired) {
        RCLCPP_ERROR(logger_, "[%s] No fresh Optimized response within %.1f ms",
          info_.name.c_str(), read_error_duration_ms);
      }
    } else if (disable_runtime_error_timeout_) {
      RCLCPP_ERROR_STREAM_THROTTLE(
        logger_, clock_, 1000,
        "[" << info_.name << "] Dynamixel Read Fail (Duration: " << read_error_duration_ms <<
          "ms/runtime timeout disabled)");
    } else {
      RCLCPP_ERROR_STREAM(
        logger_,
        "[" << info_.name << "] Dynamixel Read Fail (Duration: " << read_error_duration_ms <<
          "ms/" << err_timeout_ms_ << "ms)");
    }

    if (expired) {
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }
  is_read_in_error_ = false;
  read_error_duration_ = rclcpp::Duration(0, 0);

  CalcTransmissionToJoint();

  for (const auto & binding : sensor_bindings_) {
    *binding.output = *binding.input;
  }

  // Skip busy state handles without blocking the rest of the bus.
  (void)publishExportedStates();

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DynamixelHardware::write(
  [[maybe_unused]] const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (recovery_required_) {return hardware_interface::return_type::OK;}
  if (recovery_startup_active_ &&
    (!recoveryPermitValid() || !dxl_comm_->OptimizedSyncReadConfigured()))
  {
    return hardware_interface::return_type::ERROR;
  }
  if (recovery_damping_active_) {
    if (!recoveryPermitValid() || !dxl_comm_->OptimizedSyncReadConfigured() ||
      !applyRecoveryDamping())
    {
      return hardware_interface::return_type::ERROR;
    }
    if (!publishExportedCommands()) {return hardware_interface::return_type::ERROR;}
  } else {
    if (!readExportedCommands()) {
      if (recovery_startup_active_) {
        return hardware_interface::return_type::ERROR;
      }
      if (command_snapshot_deferred_) {
        RCLCPP_ERROR(logger_, "[%s] Command handles busy for two consecutive writes",
          info_.name.c_str());
        return hardware_interface::return_type::ERROR;
      }
      // A skipped write leaves no fresh reply for the next read.
      command_snapshot_deferred_ = true;
      return hardware_interface::return_type::OK;
    }
    command_snapshot_deferred_ = false;
    CalcJointToTransmission();
  }

  if (optimized_sync_read_rx_time_valid_) {
    const double observed_period_usec = period.seconds() * 1000000.0;
    const double rx_to_rx_usec = optimized_sync_read_nominal_period_valid_ ?
      optimized_sync_read_nominal_period_usec_ : observed_period_usec;
    if (rx_to_rx_usec > 0.0) {
      dxl_comm_->SetOptimizedSyncReadCycleReference(
        rx_to_rx_usec, optimized_sync_read_last_rx_time_);
    }
  }

  const auto write_result = dxl_comm_->WriteMultiDxlData();
  if (health_channel_) {
    if (write_result == DxlError::OK && dxl_comm_->pendingTxNs()) {
      using Estimate = diagnostics::HealthFrame::Estimate;
      const auto source = dxl_comm_->transportConfigured() ? Estimate::Configured :
        (dxl_comm_->transportLearned() ? Estimate::Learned : Estimate::Wire);
      health_channel_->sentTiming(
        dxl_comm_->pendingTxNs(),
        {dxl_comm_->lastSentRdt(), dxl_comm_->transportEstimate(), source},
        optimized_sync_read_nominal_period_valid_ ?
        optimized_sync_read_nominal_period_usec_ : period.seconds() * 1e6);
    }
    const auto sdk = dxl_comm_->LastWriteSdkResult();
    health_channel_->busProtocol(dxl_comm_->GetBusProtocol());
    if (write_result == DxlError::OPTIMIZED_NO_TRANSFER) {
      health_channel_->writeWithoutTransfer(diagnostics::steadyNowNs());
    } else {
      health_channel_->write({write_result, sdk.valid, sdk.result}, diagnostics::steadyNowNs());
    }
  }
  if ((recovery_damping_active_ || recovery_startup_active_) && write_result != DxlError::OK) {
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

DxlError DynamixelHardware::CheckError(DxlError dxl_comm_err)
{
  DxlError error_state = DxlError::OK;

  if (dxl_comm_err != DxlError::OK) {
    RCLCPP_ERROR_STREAM_THROTTLE(
      logger_, clock_, 1000,
      "Communication Fail --> " << Dynamixel::DxlErrorToString(dxl_comm_err));
    return dxl_comm_err;
  }

  for (size_t i = 0; i < num_of_transmissions_; i++) {
    for (size_t j = 0; j < hdl_trans_states_.at(i).interface_name_vec.size(); j++) {
      if (hdl_trans_states_.at(i).interface_name_vec.at(j) == "Hardware Error Status") {
        const uint8_t hw_error_status =
          static_cast<uint8_t>(*hdl_trans_states_.at(i).value_ptr_vec.at(j));
        std::string error_string = "";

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
          error_state = DxlError::DXL_HARDWARE_ERROR;
        }
      }
      if (hdl_trans_states_.at(i).interface_name_vec.at(j) == "Error Code") {
        const uint8_t error_code =
          static_cast<uint8_t>(*hdl_trans_states_.at(i).value_ptr_vec.at(j));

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

bool DynamixelHardware::InitItem(const hardware_interface::ComponentInfo & gpio)
{
  uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
  uint8_t comm_id = (gpio.parameters.find("comm_id") != gpio.parameters.end()) ?
    static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id"))) : id;

  auto unit_it = gpio.parameters.find("[unit info]");
  if (unit_it != gpio.parameters.end()) {
    std::string value = unit_it->second;
    std::vector<std::string> entries;
    {
      std::stringstream ss(value);
      std::string token;
      while (std::getline(ss, token, ';')) {
        size_t first = token.find_first_not_of(" \t\r\n");
        if (first != std::string::npos) {
          size_t last = token.find_last_not_of(" \t\r\n");
          token = token.substr(first, last - first + 1);
        } else {
          token.clear();
        }
        if (!token.empty()) {entries.push_back(token);}
      }
      if (entries.empty()) {entries.push_back(value);}
    }
    for (auto & entry : entries) {
      std::stringstream ls(entry);
      std::string line;
      while (std::getline(ls, line)) {
        size_t first = line.find_first_not_of(" \t\r\n");
        if (first != std::string::npos) {
          size_t last = line.find_last_not_of(" \t\r\n");
          line = line.substr(first, last - first + 1);
        } else {
          line.clear();
        }
        if (line.empty()) {continue;}
        std::vector<std::string> parts;
        std::stringstream ps(line);
        std::string p;
        while (std::getline(ps, p, ',')) {
          size_t p_first = p.find_first_not_of(" \t\r\n");
          if (p_first != std::string::npos) {
            size_t p_last = p.find_last_not_of(" \t\r\n");
            p = p.substr(p_first, p_last - p_first + 1);
          } else {
            p.clear();
          }
          parts.push_back(p);
        }
        if (parts.size() < 4) {continue;}
        std::string data_name = parts[0];
        double unit_multiplier = 1.0;
        try {
          unit_multiplier = std::stod(parts[1]);
        } catch (...) {
          unit_multiplier = 1.0;
        }
        bool is_signed = (parts[3] == std::string("signed"));
        double offset = 0.0;
        if (parts.size() >= 5) {
          try {
            offset = std::stod(parts[4]);
          } catch (...) {
            offset = 0.0;
          }
        }
        dxl_comm_->OverrideUnitInfo(comm_id, id, data_name, unit_multiplier, is_signed, offset);
        RCLCPP_INFO_STREAM(
          logger_,
          "[ID:" << std::to_string(id) << "] override [unit info] for '" << data_name
                 << "' = multiplier:" << unit_multiplier << ", signed:" <<
            (is_signed ? "true" : "false")
                 << ", offset:" << offset);
      }
    }
  }

  bool torque_enabled =
    (gpio.parameters.find("type") != gpio.parameters.end() &&
    (gpio.parameters.at("type") == "dxl" || gpio.parameters.at("type") == "virtual_dxl"));
  if (gpio.parameters.find("Torque Enable") != gpio.parameters.end()) {
    torque_enabled = std::stoi(gpio.parameters.at("Torque Enable")) != 0;
  }
  if (torque_enabled) {
    torque_enabled_comm_id_id_.emplace_back(comm_id, id);
  }

  for (const auto & param : gpio.parameters) {
    const std::string & param_name = param.first;
    if (param_name == "Operating Mode") {
      RCLCPP_INFO_STREAM(
        logger_,
        "[InitItem][comm_id:" << std::to_string(comm_id) << "][ID:" << std::to_string(id) <<
          "] item_name: " << param_name.c_str() << "\tdata: " <<
          param.second);
      if (dxl_comm_->WriteItem(
          comm_id, id, param_name,
          static_cast<uint32_t>(stoi(param.second))) != DxlError::OK)
      {
        return false;
      }
    }
  }

  for (const auto & param : gpio.parameters) {
    const std::string & param_name = param.first;
    if (param_name == "ID" || param_name == "type" ||
      param_name == "Torque Enable" || param_name == "Operating Mode" ||
      param_name == "model_num" || param_name == "comm_id" ||
      param_name == "diagnostic_joint" || param_name == "Reboot")
    {
      continue;
    }
    if (param_name.find("Limit") != std::string::npos) {
      RCLCPP_INFO_STREAM(
        logger_,
        "[InitItem][comm_id:" << std::to_string(comm_id) << "][ID:" << std::to_string(id) <<
          "] item_name: " << param_name.c_str() << "\tdata: " <<
          param.second);
      if (dxl_comm_->WriteItem(
          comm_id, id, param_name,
          static_cast<uint32_t>(stoi(param.second))) != DxlError::OK)
      {
        return false;
      }
    }
  }

  for (const auto & param : gpio.parameters) {
    const std::string & param_name = param.first;
    if (param_name == "ID" || param_name == "type" ||
      param_name == "Torque Enable" || param_name == "Operating Mode" ||
      param_name == "model_num" || param_name == "comm_id" ||
      param_name == "diagnostic_joint" || param_name == "Reboot" ||
      param_name == "[unit info]" ||
      param_name.find("Limit") != std::string::npos)
    {
      continue;
    }
    RCLCPP_INFO_STREAM(
      logger_,
      "[InitItem][comm_id:" << std::to_string(comm_id) << "][ID:" << std::to_string(id) <<
        "] item_name: " << param_name.c_str() << "\tdata: " <<
        param.second);
    if (dxl_comm_->WriteItem(
        comm_id, id, param_name,
        static_cast<uint32_t>(stoi(param.second))) != DxlError::OK)
    {
      return false;
    }
  }
  return true;
}

bool DynamixelHardware::InitDxlReadItems(bool reuse_interfaces)
{
  RCLCPP_INFO_STREAM(logger_, "$$$$$ Init Dxl Read Items");
  // Reconnection must preserve the addresses held by exported handles and diagnostics.
  if (!reuse_interfaces) {
    hdl_trans_states_.clear();
    hdl_gpio_sensor_states_.clear();
    hdl_gpio_controller_states_.clear();
    for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
      if (gpio.parameters.at("type") == "dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_read;
        temp_read.id = id;
        temp_read.comm_id = id;
        temp_read.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_read.interface_name_vec.push_back(it.name);
          temp_read.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_trans_states_.push_back(temp_read);
      } else if (gpio.parameters.at("type") == "sensor") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_sensor;
        temp_sensor.id = id;
        temp_sensor.comm_id = id;
        temp_sensor.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_sensor.interface_name_vec.push_back(it.name);
          temp_sensor.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_sensor_states_.push_back(temp_sensor);
      } else if (gpio.parameters.at("type") == "controller") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_controller;
        temp_controller.id = id;
        temp_controller.comm_id = id;
        temp_controller.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_controller.interface_name_vec.push_back(it.name);
          temp_controller.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_controller_states_.push_back(temp_controller);
      } else if (gpio.parameters.at("type") == "virtual_dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        uint8_t comm_id = static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id")));
        HandlerVarType temp_read;
        temp_read.id = id;
        temp_read.comm_id = comm_id;
        temp_read.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_read.interface_name_vec.push_back(it.name);
          temp_read.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_trans_states_.push_back(temp_read);
      } else if (gpio.parameters.at("type") == "virtual_sensor") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        uint8_t comm_id = static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id")));
        HandlerVarType temp_sensor;
        temp_sensor.id = id;
        temp_sensor.comm_id = comm_id;
        temp_sensor.name = gpio.name;

        for (auto it : gpio.state_interfaces) {
          temp_sensor.interface_name_vec.push_back(it.name);
          temp_sensor.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_sensor_states_.push_back(temp_sensor);
      }
    }
    is_set_hdl_ = true;
  }
  for (auto it : hdl_gpio_controller_states_) {
    if (dxl_comm_->SetDxlReadItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  for (auto it : hdl_trans_states_) {
    if (dxl_comm_->SetDxlReadItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  for (auto it : hdl_gpio_sensor_states_) {
    if (dxl_comm_->SetDxlReadItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  if (dxl_comm_->SetMultiDxlRead() != DxlError::OK) {
    return false;
  }
  bindDiagnostics();
  return true;
}

bool DynamixelHardware::InitDxlWriteItems(bool reuse_interfaces)
{
  RCLCPP_INFO_STREAM(logger_, "$$$$$ Init Dxl Write Items");
  if (!reuse_interfaces) {
    hdl_trans_commands_.clear();
    hdl_gpio_controller_commands_.clear();
    for (const hardware_interface::ComponentInfo & gpio : info_.gpios) {
      if (gpio.parameters.at("type") == "dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_write;
        temp_write.id = id;
        temp_write.comm_id = id;
        temp_write.name = gpio.name;

        for (auto it : gpio.command_interfaces) {
          temp_write.interface_name_vec.push_back(it.name);
          temp_write.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_trans_commands_.push_back(temp_write);
      } else if (gpio.parameters.at("type") == "sensor" && dxl_comm_->SensorDummyByte()) {
        HandlerVarType dummy;
        dummy.id = dummy.comm_id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        dummy.name = gpio.name;
        dummy.interface_name_vec.push_back(gpio.command_interfaces.front().name);
        dummy.value_ptr_vec.push_back(dxl_comm_->SensorDummyByte());
        hdl_gpio_controller_commands_.push_back(dummy);
      } else if (gpio.parameters.at("type") == "controller") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        HandlerVarType temp_controller;
        temp_controller.id = id;
        temp_controller.comm_id = id;
        temp_controller.name = gpio.name;

        for (auto it : gpio.command_interfaces) {
          temp_controller.interface_name_vec.push_back(it.name);
          temp_controller.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_gpio_controller_commands_.push_back(temp_controller);
      } else if (gpio.parameters.at("type") == "virtual_dxl") {
        uint8_t id = static_cast<uint8_t>(stoi(gpio.parameters.at("ID")));
        uint8_t comm_id = static_cast<uint8_t>(stoi(gpio.parameters.at("comm_id")));
        HandlerVarType temp_write;
        temp_write.id = id;
        temp_write.comm_id = comm_id;
        temp_write.name = gpio.name;

        for (auto it : gpio.command_interfaces) {
          temp_write.interface_name_vec.push_back(it.name);
          temp_write.value_ptr_vec.push_back(std::make_shared<double>(0.0));
        }
        hdl_trans_commands_.push_back(temp_write);
      }
    }
    is_set_hdl_ = true;
  }

  for (auto it : hdl_trans_commands_) {
    if (dxl_comm_->SetDxlWriteItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }

  const auto selected = info_.hardware_parameters.find("on_change_byte_gpio");
  bool found = false;
  for (const auto & it : hdl_gpio_controller_commands_) {
    if (dxl_comm_->SensorDummyByte() && it.value_ptr_vec.size() == 1 &&
      it.value_ptr_vec.front() == dxl_comm_->SensorDummyByte())
    {
      continue;
    }
    if (selected != info_.hardware_parameters.end() && selected->second == it.name) {
      if (!info_.joints.empty() || it.interface_name_vec.empty()) {return false;}
      for (size_t i = 0; i < it.interface_name_vec.size(); ++i) {
        if (dxl_comm_->AddByteOutput(it.id, it.interface_name_vec[i], it.value_ptr_vec[i]) !=
          DxlError::OK)
        {
          RCLCPP_ERROR(logger_, "Invalid byte output %s/%s", it.name.c_str(),
            it.interface_name_vec[i].c_str());
          return false;
        }
      }
      found = true;
      continue;
    }
    if (dxl_comm_->SetDxlWriteItems(
        it.comm_id, it.id, it.interface_name_vec,
        it.value_ptr_vec) != DxlError::OK)
    {
      return false;
    }
  }
  if (selected != info_.hardware_parameters.end() && !found) {
    RCLCPP_ERROR(logger_, "Unknown on_change_byte_gpio: %s", selected->second.c_str());
    return false;
  }
  dxl_comm_->ResetByteOutputs();
  const auto result = dxl_comm_->SetMultiDxlWrite();
  if (health_channel_) {health_channel_->busProtocol(dxl_comm_->GetBusProtocol());}
  return result == DxlError::OK;
}

bool DynamixelHardware::SetMatrix()
{
  std::string str;
  std::vector<double> d_vec;

  transmission_to_joint_matrix_.assign(
    num_of_joints_, std::vector<double>(num_of_transmissions_, 0.0));

  d_vec.clear();
  if (info_.hardware_parameters.find("transmission_to_joint_matrix") ==
    info_.hardware_parameters.end())
  {
    RCLCPP_WARN_STREAM(
      logger_,
      "Parameter 'transmission_to_joint_matrix' not provided. Using identity matrix by default.");
    for (size_t i = 0; i < num_of_joints_; i++) {
      for (size_t j = 0; j < num_of_transmissions_; j++) {
        transmission_to_joint_matrix_[i][j] = (i == j) ? 1.0 : 0.0;
      }
    }
  } else {
    try {
      std::stringstream ss_tj(info_.hardware_parameters["transmission_to_joint_matrix"]);
      while (std::getline(ss_tj, str, ',')) {
        d_vec.push_back(stod(str));
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Failed to parse 'transmission_to_joint_matrix': " << e.what());
      return false;
    }
    const size_t expected_tj = num_of_joints_ * num_of_transmissions_;
    if (d_vec.size() != expected_tj) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Parameter 'transmission_to_joint_matrix' has " << d_vec.size()
                                                        << " elements, expected " << expected_tj);
      return false;
    }
    for (size_t i = 0; i < num_of_joints_; i++) {
      for (size_t j = 0; j < num_of_transmissions_; j++) {
        transmission_to_joint_matrix_[i][j] = d_vec.at(i * num_of_transmissions_ + j);
      }
    }
  }

  fprintf(stderr, "transmission_to_joint_matrix_ \n");
  for (size_t i = 0; i < num_of_joints_; i++) {
    for (size_t j = 0; j < num_of_transmissions_; j++) {
      fprintf(stderr, "[%zu][%zu] %lf, ", i, j, transmission_to_joint_matrix_[i][j]);
    }
    fprintf(stderr, "\n");
  }

  joint_to_transmission_matrix_.assign(
    num_of_transmissions_, std::vector<double>(num_of_joints_, 0.0));

  d_vec.clear();
  if (info_.hardware_parameters.find("joint_to_transmission_matrix") ==
    info_.hardware_parameters.end())
  {
    RCLCPP_WARN_STREAM(
      logger_,
      "Parameter 'joint_to_transmission_matrix' not provided. Using identity matrix by default.");
    for (size_t i = 0; i < num_of_transmissions_; i++) {
      for (size_t j = 0; j < num_of_joints_; j++) {
        joint_to_transmission_matrix_[i][j] = (i == j) ? 1.0 : 0.0;
      }
    }
  } else {
    try {
      std::stringstream ss_jt(info_.hardware_parameters["joint_to_transmission_matrix"]);
      while (std::getline(ss_jt, str, ',')) {
        d_vec.push_back(stod(str));
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Failed to parse 'joint_to_transmission_matrix': " << e.what());
      return false;
    }
    const size_t expected_jt = num_of_transmissions_ * num_of_joints_;
    if (d_vec.size() != expected_jt) {
      RCLCPP_ERROR_STREAM(
        logger_,
        "Parameter 'joint_to_transmission_matrix' has " << d_vec.size()
                                                        << " elements, expected " << expected_jt);
      return false;
    }
    for (size_t i = 0; i < num_of_transmissions_; i++) {
      for (size_t j = 0; j < num_of_joints_; j++) {
        joint_to_transmission_matrix_[i][j] = d_vec.at(i * num_of_joints_ + j);
      }
    }
  }

  fprintf(stderr, "joint_to_transmission_matrix_ \n");
  for (size_t i = 0; i < num_of_transmissions_; i++) {
    for (size_t j = 0; j < num_of_joints_; j++) {
      fprintf(stderr, "[%zu][%zu] %lf, ", i, j, joint_to_transmission_matrix_[i][j]);
    }
    fprintf(stderr, "\n");
  }

  return true;
}

void DynamixelHardware::CalcTransmissionToJoint()
{
  state_mapping_.apply([this](double value) {return revoluteToPrismatic(value);});
}

void DynamixelHardware::CalcJointToTransmission()
{
  command_mapping_.apply([this](double value) {return prismaticToRevolute(value);});
}

void DynamixelHardware::SyncJointCommandWithStates()
{
  for (auto & it_states : hdl_joint_states_) {
    for (auto & it_commands : hdl_joint_commands_) {
      if (it_states.name == it_commands.name) {
        std::string pos_cmd_name = hardware_interface::HW_IF_POSITION;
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

  conversion_slope_ = (prismatic_max_ - prismatic_min_) / (revolute_max_ - revolute_min_);
  conversion_intercept_ = prismatic_min_ - conversion_slope_ * revolute_min_;
}

double DynamixelHardware::revoluteToPrismatic(double revolute_value)
{
  return conversion_slope_ * revolute_value + conversion_intercept_;
}

double DynamixelHardware::prismaticToRevolute(double prismatic_value)
{
  return (prismatic_value - conversion_intercept_) / conversion_slope_;
}

}  // namespace dynamixel_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  dynamixel_hardware_interface::DynamixelHardware,
  hardware_interface::SystemInterface
)
