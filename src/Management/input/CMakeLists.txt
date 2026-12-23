cmake_minimum_required(VERSION 3.8)
project(engibot_input)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(input_interface REQUIRED)
find_package(Threads REQUIRED)

add_library(engibot_input_core STATIC
    et08/src/et08_decoder.cpp
    et08/src/native_serial_port.cpp
    keyboard/src/keyboard_mapper.cpp
    gamepad/src/gamepad_protocol.cpp
)
target_compile_features(engibot_input_core PUBLIC cxx_std_17)
target_include_directories(engibot_input_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/et08/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/gamepad/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/keyboard/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(engibot_input_core PUBLIC Threads::Threads)

add_executable(et08_input et08/src/et08_node.cpp)
target_link_libraries(et08_input engibot_input_core)
ament_target_dependencies(et08_input
    ament_index_cpp
    rclcpp
    std_msgs
    input_interface
)

add_executable(keyboard_input keyboard/src/keyboard_node.cpp)
target_link_libraries(keyboard_input engibot_input_core)
ament_target_dependencies(keyboard_input
    ament_index_cpp
    rclcpp
    std_msgs
    input_interface
)

add_executable(gamepad_input gamepad/src/gamepad_node.cpp)
target_link_libraries(gamepad_input engibot_input_core)
ament_target_dependencies(gamepad_input
    ament_index_cpp
    rclcpp
    std_msgs
    input_interface
)

install(TARGETS engibot_input_core et08_input keyboard_input gamepad_input
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ et08/include/ gamepad/include/ keyboard/include/
    DESTINATION include
)

ament_package()
