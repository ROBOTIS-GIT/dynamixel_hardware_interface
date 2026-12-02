# Compile the standalone protocol library used by cyclo_core. Its public header
# prefix and its CMake package name can coexist with the ROS DYNAMIXEL SDK.
set(sdk_root "${dynamixel_sdk_source}/c++")
set(sdk_src "${sdk_root}/src/dynamixel_sdk")
set(sdk_include "${CMAKE_INSTALL_INCLUDEDIR}/cyclo_core_vendor")

if(WIN32)
  set(port windows)
elseif(APPLE)
  set(port mac)
else()
  set(port linux)
endif()

add_library(cyclo_dynamixel_sdk SHARED
  "${sdk_src}/group_bulk_read.cpp"
  "${sdk_src}/group_bulk_write.cpp"
  "${sdk_src}/group_fast_bulk_read.cpp"
  "${sdk_src}/group_fast_sync_read.cpp"
  "${sdk_src}/group_handler.cpp"
  "${sdk_src}/group_sync_read.cpp"
  "${sdk_src}/group_sync_write.cpp"
  "${sdk_src}/packet_handler.cpp"
  "${sdk_src}/port_handler.cpp"
  "${sdk_src}/port_handler_${port}.cpp"
  "${sdk_src}/protocol1_packet_handler.cpp"
  "${sdk_src}/protocol2_packet_handler.cpp")
add_library(cyclo_dynamixel_sdk::dynamixel_sdk ALIAS cyclo_dynamixel_sdk)
set_target_properties(cyclo_dynamixel_sdk PROPERTIES
  EXPORT_NAME dynamixel_sdk VERSION 4.1.0 SOVERSION 2)
target_compile_features(cyclo_dynamixel_sdk PUBLIC cxx_std_17)
target_include_directories(cyclo_dynamixel_sdk
  PRIVATE "${sdk_root}/include/dynamixel_sdk"
  PUBLIC
    "$<BUILD_INTERFACE:${sdk_root}/include>"
    "$<INSTALL_INTERFACE:${sdk_include}>")
if(WIN32)
  target_compile_definitions(cyclo_dynamixel_sdk PRIVATE WINDLLEXPORT)
elseif(NOT APPLE)
  target_link_libraries(cyclo_dynamixel_sdk PRIVATE rt)
endif()

install(TARGETS cyclo_dynamixel_sdk EXPORT cyclo_dynamixel_sdkTargets
  ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY "${sdk_root}/include/dynamixel_sdk" DESTINATION "${sdk_include}")
install(FILES "${dynamixel_sdk_source}/LICENSE" DESTINATION "${CMAKE_INSTALL_DATADIR}/cyclo_dynamixel_sdk")

set(config_dir "${CMAKE_INSTALL_LIBDIR}/cmake/cyclo_dynamixel_sdk")
install(EXPORT cyclo_dynamixel_sdkTargets NAMESPACE cyclo_dynamixel_sdk:: DESTINATION "${config_dir}")
configure_file(cyclo_dynamixel_sdkConfig.cmake.in cyclo_dynamixel_sdkConfig.cmake COPYONLY)
write_basic_package_version_file(cyclo_dynamixel_sdkConfigVersion.cmake
  VERSION 4.1.0 COMPATIBILITY SameMajorVersion)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/cyclo_dynamixel_sdkConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/cyclo_dynamixel_sdkConfigVersion.cmake"
  DESTINATION "${config_dir}")
