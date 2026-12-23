cmake_minimum_required(VERSION 3.19)
project(swerve_mpc_controller)

find_package(ament_cmake REQUIRED)
find_package(engibot_controller_base REQUIRED)
find_package(engibot_control REQUIRED)
find_package(swerve_mpc_solver REQUIRED)
find_package(swerve_vehicle_mhe REQUIRED)
find_package(swerve_mit_controller REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(operator_command REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED src/swerve_mpc_controller.cpp src/vehicle_observer.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}
    engibot_controller_base
    controller_interface geometry_msgs hardware_interface pluginlib
    rclcpp rclcpp_lifecycle realtime_tools sensor_msgs
    operator_command swerve_mit_controller)
target_link_libraries(${PROJECT_NAME}
    swerve_mpc_solver::swerve_mpc_solver
    swerve_vehicle_mhe::swerve_vehicle_mhe
    Threads::Threads)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

pluginlib_export_plugin_description_file(controller_interface swerve_mpc_controller.xml)
install(TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
    engibot_controller_base
    engibot_control
    swerve_mpc_solver
    swerve_vehicle_mhe
    controller_interface
    geometry_msgs
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    realtime_tools
    sensor_msgs
    operator_command
    swerve_mit_controller)

ament_package()
