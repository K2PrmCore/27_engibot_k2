cmake_minimum_required(VERSION 3.8)
project(engibot_operator_reference)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/OperatorCommand.msg" "msg/ControlStatus.msg"
  DEPENDENCIES geometry_msgs std_msgs)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(et08_operator src/et08_operator.cpp)
target_compile_features(et08_operator PRIVATE cxx_std_17)
ament_target_dependencies(et08_operator rclcpp robot_interface)
target_link_libraries(et08_operator "${cpp_typesupport}")

# Materialized by the staging script from the verified local ref.
set(receiver "${CMAKE_CURRENT_SOURCE_DIR}/receiver_baseline")
add_executable(et08_receiver src/et08_receiver.cpp
  "${receiver}/src/native_serial_port.cpp"
  "${receiver}/src/codec/et08_decoder.cpp")
target_compile_features(et08_receiver PRIVATE cxx_std_17)
target_include_directories(et08_receiver PRIVATE "${receiver}/include")
ament_target_dependencies(et08_receiver rclcpp robot_interface)
target_link_libraries(et08_receiver Threads::Threads)

install(TARGETS et08_operator et08_receiver DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
