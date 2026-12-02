################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.14)
project(dynamixel_hardware_interface)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

################################################################################
# Find and load build settings from external packages
################################################################################
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)

find_package(ament_index_cpp REQUIRED)
find_package(cyclo_core_vendor REQUIRED)
find_package(std_srvs REQUIRED)
find_package(dynamixel_interfaces REQUIRED)

################################################################################
# Build
################################################################################
add_library(
  ${PROJECT_NAME}
  SHARED
  src/dynamixel_hardware_interface.cpp
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${hardware_interface_INCLUDE_DIRS}
  ${realtime_tools_INCLUDE_DIRS}
  ${rclcpp_lifecycle_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
  ${hardware_interface_TARGETS}
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ament_index_cpp::ament_index_cpp
  cyclo_core::cyclo_core
  ${std_srvs_TARGETS}
  ${dynamixel_interfaces_TARGETS}
  ${realtime_tools_TARGETS}
)

pluginlib_export_plugin_description_file(hardware_interface dynamixel_hardware_interface_plugin.xml)

################################################################################
# Install
################################################################################
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/create_udev_rules
  DESTINATION lib/${PROJECT_NAME}/
)

install(DIRECTORY scripts
  DESTINATION share/${PROJECT_NAME}/
)

# Keep the original package-relative paths for robot descriptions and model tools.
# Individual links leave the directory available for user-supplied models.
set(legacy_model_dir "share/${PROJECT_NAME}/param/dxl_model")
file(GLOB models CONFIGURE_DEPENDS RELATIVE "${cyclo_core_MODEL_DIR}" "${cyclo_core_MODEL_DIR}/*.model")
get_filename_component(core_share "${cyclo_core_MODEL_DIR}/../.." ABSOLUTE)
set(legacy_script_dir "share/${PROJECT_NAME}/scripts")
# If vendor and plugin share a prefix, they relocate together with --prefix.
# Otherwise the dependency remains in its own installed prefix.
file(RELATIVE_PATH core_share_dir "${CMAKE_INSTALL_PREFIX}" "${core_share}")
if(core_share_dir MATCHES "^\\.\\.(/|$)")
  set(core_share_dir "${core_share}")
endif()
configure_file(cmake/install_legacy_links.cmake.in install_legacy_links.cmake @ONLY)
install(SCRIPT "${CMAKE_CURRENT_BINARY_DIR}/install_legacy_links.cmake")

if(BUILD_TESTING)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_dhi_contract
      test/test_dhi_contract.cpp
      test/test_initialization.cpp
      test/test_protocol.cpp
      test/test_lifecycle.cpp
      test/test_services.cpp
      test/tx_failure.cpp
      WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test"
      TIMEOUT 90)
    target_compile_features(test_dhi_contract PRIVATE cxx_std_17)
    target_link_libraries(test_dhi_contract ament_index_cpp::ament_index_cpp pluginlib::pluginlib
      ${hardware_interface_TARGETS} ${dynamixel_interfaces_TARGETS} ${std_srvs_TARGETS}
      rclcpp::rclcpp ${CMAKE_DL_LIBS})
    add_dependencies(test_dhi_contract ${PROJECT_NAME})

    ament_add_gtest(test_model_files test/test_model_files.cpp
      WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test")
    target_compile_features(test_model_files PRIVATE cxx_std_17)
    target_link_libraries(test_model_files ${PROJECT_NAME} ament_index_cpp::ament_index_cpp
      ${CMAKE_DL_LIBS})
  endif()

  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  find_package(ament_cmake_cppcheck REQUIRED)
  ament_cppcheck(LIBRARIES googletest INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/include")
  ament_lint_auto_find_test_dependencies()
endif()

################################################################################
# Macro for ament package
################################################################################
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
  ament_index_cpp
  cyclo_core_vendor
  realtime_tools
  std_srvs
  dynamixel_interfaces
)

ament_package()
