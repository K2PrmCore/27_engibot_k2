cmake_minimum_required(VERSION 3.8)
project(chassis_imu)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(engibot_interfaces REQUIRED)

add_executable(chassis_imu_node
    src/chassis_imu_node.cpp
    vendor/serial.cc
    vendor/unix.cc
    vendor/yesense_decoder.cpp
    vendor/yesense_std_out_decoder.cpp
)
target_compile_features(chassis_imu_node PRIVATE cxx_std_17)
target_include_directories(chassis_imu_node PRIVATE vendor vendor/yesense)
ament_target_dependencies(chassis_imu_node rclcpp sensor_msgs engibot_interfaces)
target_link_libraries(chassis_imu_node rt pthread)
install(TARGETS chassis_imu_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
