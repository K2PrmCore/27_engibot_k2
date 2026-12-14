cmake_minimum_required(VERSION 3.16)
project(engibot_mujoco LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

set(ENGIBOT_MUJOCO_ROOT "$ENV{HOME}/myk/mujoco/mujoco-4.1.0"
    CACHE PATH "Root of the standalone MuJoCo 4.1.0 SDK")
set(sdk_header "${ENGIBOT_MUJOCO_ROOT}/include/mujoco/mujoco.h")
set(sdk_libdir "${ENGIBOT_MUJOCO_ROOT}/lib")
set(sdk_library "${sdk_libdir}/libmujoco.so.4.1.0")
if(NOT EXISTS "${sdk_header}" OR NOT EXISTS "${sdk_library}")
    message(FATAL_ERROR "Set ENGIBOT_MUJOCO_ROOT to a standalone MuJoCo 4.1.0 SDK")
endif()
file(STRINGS "${sdk_header}" sdk_version REGEX "^#define mjVERSION_HEADER +4001000$")
if(NOT sdk_version)
    message(FATAL_ERROR "Expected mjVERSION_HEADER 4001000 in ${sdk_header}")
endif()
message(STATUS "Engibot MuJoCo SDK: ${sdk_library}")

add_library(${PROJECT_NAME} SHARED src/model.cpp src/mujoco_system.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
    geometry_msgs hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs)
target_include_directories(${PROJECT_NAME} BEFORE PRIVATE "${ENGIBOT_MUJOCO_ROOT}/include")
target_link_libraries(${PROJECT_NAME} PRIVATE "${sdk_library}" tinyxml2::tinyxml2)
# Prefer this SDK even when another ROS overlay has a MuJoCo library on LD_LIBRARY_PATH.
target_link_options(${PROJECT_NAME} PRIVATE "-Wl,--disable-new-dtags")
set_target_properties(${PROJECT_NAME} PROPERTIES
    BUILD_RPATH "${sdk_libdir}"
    INSTALL_RPATH "${sdk_libdir}")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

pluginlib_export_plugin_description_file(hardware_interface engibot_mujoco.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(engibot_description REQUIRED)
    find_package(xacro REQUIRED)
    ament_add_gtest(test_mujoco_system test/test_mujoco_system.cpp
        ENV "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=91")
    if(TARGET test_mujoco_system)
        set(urdf_dir "${engibot_description_DIR}/../urdf")
        file(GLOB_RECURSE inputs CONFIGURE_DEPENDS "${urdf_dir}/*.xacro" "${urdf_dir}/*.yaml")
        add_custom_command(
            OUTPUT robot.urdf arm.urdf
            COMMAND xacro "${urdf_dir}/engobot_urdf.xacro" backend:=mujoco -o robot.urdf
            COMMAND xacro "${urdf_dir}/engibot_arm_mujoco.urdf.xacro" -o arm.urdf
            DEPENDS ${inputs}
            VERBATIM)
        add_custom_target(test_descriptions DEPENDS robot.urdf arm.urdf)
        add_dependencies(test_mujoco_system test_descriptions ${PROJECT_NAME})
        target_compile_features(test_mujoco_system PRIVATE cxx_std_17)
        target_include_directories(test_mujoco_system PRIVATE src)
        target_compile_definitions(test_mujoco_system PRIVATE
            TEST_URDF_DIR="${CMAKE_CURRENT_BINARY_DIR}")
        ament_target_dependencies(test_mujoco_system
            geometry_msgs hardware_interface pluginlib rclcpp rclcpp_lifecycle sensor_msgs)
    endif()
endif()

ament_package()
