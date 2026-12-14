cmake_minimum_required(VERSION 3.8)
project(arm_motion_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(engibot_arm_controller_interface REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/arm_motion_controller.cpp
  src/strategies/follow_strategy.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  controller_interface
  ament_index_cpp
  realtime_tools
  sensor_msgs
  urdf
  rclcpp
  rclcpp_lifecycle
  pluginlib
  engibot_arm_controller_interface
)

pluginlib_export_plugin_description_file(
  controller_interface
  arm_motion_controller.xml
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(hardware_interface REQUIRED)

    ament_add_gtest(test_follow_strategy test/test_follow_strategy.cpp)
    if(TARGET test_follow_strategy)
        target_link_libraries(test_follow_strategy ${PROJECT_NAME})
    endif()

    ament_add_gtest(test_arm_controllers test/test_arm_controllers.cpp
        ENV "ROS_LOCALHOST_ONLY=1")
    if(TARGET test_arm_controllers)
        target_compile_features(test_arm_controllers PRIVATE cxx_std_17)
        ament_target_dependencies(test_arm_controllers
            controller_interface engibot_arm_controller_interface hardware_interface
            pluginlib rclcpp rclcpp_lifecycle sensor_msgs)
    endif()
endif()

ament_package()
