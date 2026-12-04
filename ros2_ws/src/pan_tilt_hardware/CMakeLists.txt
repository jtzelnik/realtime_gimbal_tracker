cmake_minimum_required(VERSION 3.10)
project(pan_tilt_hardware)
# writes build/pan_tilt_hardware/compile_commands.json: each compiler command with its include
# paths, which VS Code's C++ IntelliSense reads (.devcontainer/devcontainer.json)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
add_library(${PROJECT_NAME} SHARED
  src/pan_tilt_hardware.cpp
  vendor/feetech/SCS.cpp
  vendor/feetech/SCSerial.cpp
  vendor/feetech/SMS_STS.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/vendor/feetech>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/pan_tilt_hardware/vendor/feetech>
)
ament_target_dependencies(${PROJECT_NAME} rclcpp rclcpp_lifecycle hardware_interface pluginlib)
pluginlib_export_plugin_description_file(hardware_interface plugin.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY vendor/feetech/ DESTINATION include/pan_tilt_hardware/vendor/feetech FILES_MATCHING PATTERN "*.h")
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_conversions test/test_conversions.cpp)
  target_include_directories(test_conversions PRIVATE include)
  add_test(NAME test_conversions COMMAND test_conversions)
endif()
ament_package()
