cmake_minimum_required(VERSION 3.8)
project(gimbal_mit_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(engibot_controller_base REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(operator_command REQUIRED)

add_library(${PROJECT_NAME} SHARED src/gimbal_mit_controller.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
    engibot_controller_base
    controller_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    operator_command
)

pluginlib_export_plugin_description_file(controller_interface gimbal_mit_controller.xml)

install(TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# 上层只使用共享槽位名与时钟表示。
ament_export_include_directories(include)
ament_export_dependencies(engibot_controller_base)
ament_package()
