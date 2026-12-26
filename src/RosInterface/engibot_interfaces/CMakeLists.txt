cmake_minimum_required(VERSION 3.8)
project(engibot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/InputState.msg"
    "msg/ControlCommand.msg"
    "msg/KeyboardInput.msg"
    "msg/VisionAim.msg"
    "msg/VisionToGimbal.msg"
    DEPENDENCIES geometry_msgs std_msgs
)

# ROS2 消息包导出的 include 根目录是 include/${PROJECT_NAME}（rosidl 生成头所在根），
# 自定义公共头必须安装到 include/${PROJECT_NAME} 下，消费者才能通过
# "engibot_interfaces/xxx.hpp" 正常包含；不要再额外导出同样名为 include 的根目录。
install(DIRECTORY include/
    DESTINATION include/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime geometry_msgs std_msgs)
ament_package()
