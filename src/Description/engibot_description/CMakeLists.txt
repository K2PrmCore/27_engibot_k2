cmake_minimum_required(VERSION 3.8)
project(engibot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

set(arm_urdf ${CMAKE_CURRENT_BINARY_DIR}/engibot_arm_dynamic.urdf)
set(arm_xacro ${CMAKE_CURRENT_SOURCE_DIR}/urdf/engibot_arm_dynamic.urdf.xacro)
add_custom_command(
    OUTPUT ${arm_urdf}
    COMMAND xacro ${arm_xacro} -o ${arm_urdf}
    DEPENDS ${arm_xacro} ${CMAKE_CURRENT_SOURCE_DIR}/urdf/geometry/arm.xacro
    VERBATIM
)
add_custom_target(arm_dynamic_urdf ALL DEPENDS ${arm_urdf})
install(FILES ${arm_urdf} DESTINATION share/${PROJECT_NAME}/urdf)

install(
  DIRECTORY urdf meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
