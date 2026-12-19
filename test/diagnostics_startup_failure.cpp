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
// Author: Wonho Yun

#include <memory>
#include "dynamixel_hardware_interface/dynamixel_hardware_interface.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("dhi_startup_failure_fixture");
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  hardware_interface::HardwareComponentParams params;
  params.clock = node->get_clock();
  params.executor = executor;
  params.hardware_info.name = "startup_test";
  params.hardware_info.type = "system";
  params.hardware_info.hardware_parameters = {
    {"diagnostics_enabled", "true"}, {"number_of_joints", "0"},
    {"number_of_transmissions", "0"}, {"baud_rate", "1000000"},
    {"port_name", "/dev/dhi_diagnostics_nonexistent_test_port"},
    {"dynamixel_model_folder", "/param/dxl_model"}};
  bool failed;
  {
    dynamixel_hardware_interface::DynamixelHardware hardware;
    failed = hardware.init(params) == hardware_interface::CallbackReturn::ERROR;
  }
  rclcpp::shutdown();
  return failed ? 0 : 1;
}
