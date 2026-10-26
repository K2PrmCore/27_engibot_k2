cmake_minimum_required(VERSION 3.8)
project(engibot_arm_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RawCan.msg"
)


add_library(engibot_arm_hardware_system_hardware SHARED
  src/transport/SocketCAN_FD.cpp
  src/devices/dm_motor_interface.cpp
  src/system/ros2_control_hw_interface.cpp
)

target_compile_features(engibot_arm_hardware_system_hardware PUBLIC cxx_std_17)

target_include_directories(engibot_arm_hardware_system_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(engibot_arm_hardware_system_hardware
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

target_link_libraries(engibot_arm_hardware_system_hardware
  Threads::Threads
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME}
  rosidl_typesupport_cpp
)

target_link_libraries(engibot_arm_hardware_system_hardware
  "${cpp_typesupport_target}"
)

pluginlib_export_plugin_description_file(
  hardware_interface
  engibot_arm_hardware.xml
)

install(TARGETS engibot_arm_hardware_system_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
