cmake_minimum_required(VERSION 3.8)
project(engibot_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(input_interface REQUIRED)

add_library(engibot_manager_core STATIC
    src/manager_core.cpp
)
target_compile_features(engibot_manager_core PUBLIC cxx_std_17)
target_include_directories(engibot_manager_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${input_interface_INCLUDE_DIRS}
)

add_executable(engibot_manager_node src/manager_node.cpp)
target_link_libraries(engibot_manager_node engibot_manager_core)
ament_target_dependencies(engibot_manager_node
    ament_index_cpp
    rclcpp
    geometry_msgs
    std_msgs
    input_interface
)

install(TARGETS engibot_manager_core engibot_manager_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
    DESTINATION include
)

ament_package()
