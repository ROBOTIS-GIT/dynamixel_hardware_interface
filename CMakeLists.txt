################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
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
find_package(ament_index_cpp REQUIRED)
find_package(Boost REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

find_package(dynamixel_sdk 5.0.0 REQUIRED)

################################################################################
# Build
################################################################################
add_library(
  ${PROJECT_NAME}
  SHARED
  src/dynamixel_hardware_interface.cpp
  src/diagnostic_reporter.cpp
  src/startup_journal.cpp
  src/recovery_gate.cpp
  src/dynamixel/dynamixel_info.cpp
  src/dynamixel/dynamixel.cpp
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${dynamixel_sdk_INCLUDE_DIRS}
  ${hardware_interface_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${rclcpp_lifecycle_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
  ${hardware_interface_TARGETS}
  pluginlib::pluginlib
  rclcpp::rclcpp
  ament_index_cpp::ament_index_cpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${dynamixel_sdk_LIBRARIES}
  ${diagnostic_msgs_TARGETS}
  ${std_msgs_TARGETS}
  Threads::Threads
)

pluginlib_export_plugin_description_file(hardware_interface dynamixel_hardware_interface_plugin.xml)

add_executable(dhi_startup_diagnostics src/startup_diagnostics_node.cpp)
target_link_libraries(dhi_startup_diagnostics ${PROJECT_NAME})

################################################################################
# Install
################################################################################
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS dhi_startup_diagnostics DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(PROGRAMS
  scripts/create_udev_rules
  DESTINATION lib/${PROJECT_NAME}/
)

install(DIRECTORY scripts
  DESTINATION share/${PROJECT_NAME}/
)

install(
  DIRECTORY param
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_interface_mapping test/test_interface_mapping.cpp)
  target_include_directories(test_interface_mapping PRIVATE include)

  ament_add_gtest(test_model_sources test/test_model_sources.cpp src/dynamixel/dynamixel_info.cpp)
  target_include_directories(test_model_sources PRIVATE include ${Boost_INCLUDE_DIRS})

  ament_add_gtest(test_diagnostics test/test_diagnostics.cpp TIMEOUT 30)
  target_link_libraries(test_diagnostics ${PROJECT_NAME})
  ament_add_gtest(test_recovery test/test_recovery.cpp test/allocation_counter.cpp TIMEOUT 60)
  target_link_libraries(test_recovery ${PROJECT_NAME} util)
  set(pty_models "${CMAKE_CURRENT_BINARY_DIR}/test/pty_models")
  foreach(model IN ITEMS dynamixel joint sensor)
    configure_file(
      "test/fixtures/pty_models/${model}.model.in"
      "${pty_models}/${model}.model" COPYONLY
    )
  endforeach()
  target_compile_definitions(test_recovery PRIVATE
    TEST_MODEL_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/param/dxl_model"
    TEST_PTY_MODELS="${pty_models}"
  )
  if(UNIX AND NOT APPLE)
    # A sourced overlay can otherwise load a different DHI with the same SONAME.
    # Bind these tests to their own DHI and the SDK selected at configuration.
    set(_dhi_test_library_path "$<TARGET_FILE_DIR:${PROJECT_NAME}>")
    foreach(_dhi_test_sdk_library IN LISTS dynamixel_sdk_LIBRARIES)
      if(IS_ABSOLUTE "${_dhi_test_sdk_library}")
        get_filename_component(_dhi_test_sdk_directory "${_dhi_test_sdk_library}" DIRECTORY)
        string(APPEND _dhi_test_library_path ":${_dhi_test_sdk_directory}")
      endif()
    endforeach()
    set_tests_properties(test_diagnostics test_recovery PROPERTIES
      ENVIRONMENT "LD_LIBRARY_PATH=${_dhi_test_library_path}:$ENV{LD_LIBRARY_PATH}"
    )
  endif()
  add_executable(diagnostics_1khz_mock test/diagnostics_1khz_mock.cpp test/allocation_counter.cpp)
  target_link_libraries(diagnostics_1khz_mock ${PROJECT_NAME})
  add_executable(diagnostics_startup_failure test/diagnostics_startup_failure.cpp)
  target_link_libraries(diagnostics_startup_failure ${PROJECT_NAME})
  install(TARGETS diagnostics_1khz_mock diagnostics_startup_failure DESTINATION lib/${PROJECT_NAME})
  find_package(ament_lint_auto REQUIRED)
  # The analyzer needs the GoogleTest macro definitions to parse parameterized tests.
  find_package(ament_cmake_cppcheck REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  ament_cppcheck(LIBRARIES googletest INCLUDE_DIRS include)
  ament_lint_auto_find_test_dependencies()
endif()

################################################################################
# Macro for ament package
################################################################################
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ament_index_cpp
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
  dynamixel_sdk
  diagnostic_msgs
  std_msgs
  Threads
)

ament_package()
