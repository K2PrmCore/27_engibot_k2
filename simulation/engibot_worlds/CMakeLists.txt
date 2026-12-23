cmake_minimum_required(VERSION 3.16)
project(engibot_worlds)

find_package(ament_cmake REQUIRED)

install(DIRECTORY scenes DESTINATION share/${PROJECT_NAME})

ament_package()
