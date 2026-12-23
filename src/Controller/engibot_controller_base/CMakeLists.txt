cmake_minimum_required(VERSION 3.8)
project(engibot_controller_base)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(engibot_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(
    ament_index_cpp controller_interface geometry_msgs hardware_interface
    engibot_interfaces rclcpp rclcpp_lifecycle realtime_tools std_msgs)

ament_package()
