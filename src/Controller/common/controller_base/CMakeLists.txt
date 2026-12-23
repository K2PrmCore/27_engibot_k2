cmake_minimum_required(VERSION 3.8)
project(engibot_controller_base)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(input_interface REQUIRED)
find_package(operator_command REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

install(DIRECTORY include/ DESTINATION include)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../config/mit_gains.yaml
    DESTINATION share/${PROJECT_NAME}/config)
ament_export_include_directories(include)
ament_export_dependencies(
    ament_index_cpp controller_interface hardware_interface input_interface operator_command
    rclcpp rclcpp_lifecycle)

ament_package()
