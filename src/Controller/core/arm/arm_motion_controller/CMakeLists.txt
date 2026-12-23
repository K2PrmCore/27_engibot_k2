cmake_minimum_required(VERSION 3.8)
project(arm_motion_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(engibot_controller_base REQUIRED)
find_package(engibot_control REQUIRED)
find_package(controller_interface REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(input_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(arm_mit_controller REQUIRED)
find_package(arm_dynamics REQUIRED)
find_package(operator_command REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(${PROJECT_NAME} SHARED
    src/arm_motion_controller.cpp
    src/leader_input.cpp
    src/cartesian_motion.cpp
    src/joint_trajectory_motion.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
    engibot_controller_base
    engibot_control
    controller_interface
    ament_index_cpp
    hardware_interface
    input_interface
    rclcpp
    rclcpp_lifecycle
    pluginlib
    arm_mit_controller
    arm_dynamics
    operator_command
    sensor_msgs
    realtime_tools
)

pluginlib_export_plugin_description_file(
    controller_interface
    arm_motion_controller.xml
)

install(TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
    engibot_controller_base
    engibot_control
    controller_interface
    ament_index_cpp
    hardware_interface
    input_interface
    rclcpp
    rclcpp_lifecycle
    pluginlib
    arm_mit_controller
    arm_dynamics
    operator_command
    sensor_msgs
    realtime_tools)

ament_package()
