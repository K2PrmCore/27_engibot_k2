cmake_minimum_required(VERSION 3.8)
project(serial_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(engibot_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(serial_driver_node
  src/serial_driver.cpp
  src/native_serial_port.cpp
  src/codec.cpp
  src/codec/crc.cpp
  src/codec/vision_decoder.cpp
  src/codec/vision_encoder.cpp
)

target_include_directories(serial_driver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(serial_driver_node
  rclcpp
  engibot_interfaces
  sensor_msgs
  std_msgs
)

install(TARGETS serial_driver_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
