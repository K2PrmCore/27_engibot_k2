cmake_minimum_required(VERSION 3.8)
project(input_interface)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/Et08Input.msg"
    "msg/GamepadInput.msg"
    "msg/KeyboardInput.msg"
    "msg/OperatorCommand.msg"
    "msg/EnableCommand.msg"
    DEPENDENCIES geometry_msgs std_msgs
)

install(FILES config/timeouts.yaml DESTINATION share/${PROJECT_NAME}/config)

install(DIRECTORY include/
    DESTINATION include/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime ament_index_cpp rclcpp)
ament_package()
