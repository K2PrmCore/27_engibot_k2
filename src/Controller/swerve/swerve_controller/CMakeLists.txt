cmake_minimum_required(VERSION 3.19)
project(swerve_controller)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(engibot_controller_base REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(engibot_interfaces REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(swerve_mpc_solver REQUIRED)
find_package(swerve_vehicle_mhe REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED
    src/swerve_controller.cpp
    src/internal/vehicle_observer.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}
    controller_interface
    std_msgs
    engibot_controller_base
    geometry_msgs
    hardware_interface
    engibot_interfaces
    pluginlib
    rclcpp
    rclcpp_lifecycle
    realtime_tools
    sensor_msgs)
target_link_libraries(${PROJECT_NAME}
    swerve_mpc_solver::swerve_mpc_solver
    swerve_vehicle_mhe::swerve_vehicle_mhe
    Threads::Threads)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

pluginlib_export_plugin_description_file(controller_interface swerve_controller.xml)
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
    controller_interface
    std_msgs
    engibot_controller_base
    geometry_msgs
    hardware_interface
    engibot_interfaces
    pluginlib
    rclcpp
    rclcpp_lifecycle
    realtime_tools
    sensor_msgs
    swerve_mpc_solver
    swerve_vehicle_mhe)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_vehicle_observer test/test_vehicle_observer.cpp)
    target_link_libraries(test_vehicle_observer ${PROJECT_NAME})
endif()

ament_package()
