cmake_minimum_required(VERSION 3.16)
project(engibot_gazebo_reference)

find_package(ament_cmake REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(engibot_gazebo_reference_system SHARED src/mit_sim_system.cpp)
target_compile_features(engibot_gazebo_reference_system PUBLIC cxx_std_17)
ament_target_dependencies(engibot_gazebo_reference_system
  gz_ros2_control hardware_interface pluginlib rclcpp rclcpp_lifecycle)
target_link_libraries(engibot_gazebo_reference_system ignition-gazebo6::core)
pluginlib_export_plugin_description_file(gz_ros2_control plugins.xml)

install(TARGETS engibot_gazebo_reference_system LIBRARY DESTINATION lib)
install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})
ament_package()
