cmake_minimum_required(VERSION 3.8)
project(engibot_guarded_hardware_reference)
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(Threads REQUIRED)

# The staging script pins and copies only these unchanged lower-level sources.
set(base "${CMAKE_CURRENT_SOURCE_DIR}/driver_baseline")
add_library(${PROJECT_NAME} SHARED
  src/guarded_can_system.cpp src/mock_system.cpp
  "${base}/src/devices/dm_motor_interface.cpp"
  "${base}/src/transport/SocketCAN_FD.cpp")
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME} PRIVATE "${base}/include")
ament_target_dependencies(${PROJECT_NAME} hardware_interface lifecycle_msgs pluginlib rclcpp rclcpp_lifecycle)
target_link_libraries(${PROJECT_NAME} Threads::Threads)
pluginlib_export_plugin_description_file(hardware_interface plugins.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_package()
