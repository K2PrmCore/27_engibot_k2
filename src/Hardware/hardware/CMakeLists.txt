cmake_minimum_required(VERSION 3.8)
project(hardware)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)

set(hardware_library engibot_hardware_system_hardware)

add_library(${hardware_library} SHARED
    src/transport/SocketCAN_FD.cpp
    src/devices/dm_motor_interface.cpp
    src/system/ros2_control_hw_interface.cpp
)

target_compile_features(${hardware_library} PRIVATE cxx_std_17)
target_include_directories(${hardware_library} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${hardware_library} PRIVATE -Wall -Wextra -Wpedantic)
endif()

ament_target_dependencies(${hardware_library}
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    lifecycle_msgs
)

pluginlib_export_plugin_description_file(hardware_interface engibot_hardware.xml)

install(TARGETS ${hardware_library}
    LIBRARY DESTINATION lib
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_dm_motor test/test_dm_motor.cpp
        ENV "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=91")
    if(TARGET test_dm_motor)
        target_compile_features(test_dm_motor PRIVATE cxx_std_17)
        target_include_directories(test_dm_motor PRIVATE include)
        ament_target_dependencies(test_dm_motor hardware_interface rclcpp)
        target_link_libraries(test_dm_motor ${hardware_library})
    endif()

    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()
