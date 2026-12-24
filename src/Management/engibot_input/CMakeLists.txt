cmake_minimum_required(VERSION 3.8)
project(engibot_input)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(engibot_interfaces REQUIRED)
find_package(Threads REQUIRED)

add_library(engibot_input_core STATIC
    et08/src/et08_decoder.cpp
    et08/src/native_serial_port.cpp
    keyboard/src/keyboard_mapper.cpp
    gamepad/src/gamepad_protocol.cpp
)
target_compile_features(engibot_input_core PUBLIC cxx_std_17)
target_include_directories(engibot_input_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/et08/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/gamepad/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/keyboard/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(engibot_input_core PUBLIC Threads::Threads)

add_executable(et08_input et08/src/et08_node.cpp)
target_link_libraries(et08_input engibot_input_core)
ament_target_dependencies(et08_input
    geometry_msgs
    rclcpp
    std_msgs
    engibot_interfaces
)

add_executable(keyboard_input keyboard/src/keyboard_node.cpp)
target_link_libraries(keyboard_input engibot_input_core)
ament_target_dependencies(keyboard_input
    geometry_msgs
    rclcpp
    std_msgs
    engibot_interfaces
)

add_executable(gamepad_input gamepad/src/gamepad_node.cpp)
target_link_libraries(gamepad_input engibot_input_core)
ament_target_dependencies(gamepad_input
    geometry_msgs
    rclcpp
    std_msgs
    engibot_interfaces
)

install(TARGETS engibot_input_core et08_input keyboard_input gamepad_input
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY et08/include/ gamepad/include/ keyboard/include/
    DESTINATION include
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# 输入端独立测试工具：采集器（joydev -> EGPB UDP）与监视器（InputState 可视化）
install(FILES gamepad/tools/gamepad_protocol.py
    DESTINATION share/${PROJECT_NAME}/gamepad_tools)
install(PROGRAMS gamepad/tools/gamepad_capture_linux.py gamepad/tools/gamepad_monitor.py
    DESTINATION share/${PROJECT_NAME}/gamepad_tools)

ament_package()
