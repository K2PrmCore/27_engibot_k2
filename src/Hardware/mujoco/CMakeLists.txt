cmake_minimum_required(VERSION 3.16)
project(engibot_mujoco LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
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

function(configure_mujoco_target target)
    target_compile_features(${target} PRIVATE cxx_std_17)
    target_include_directories(${target} BEFORE PRIVATE "${ENGIBOT_MUJOCO_ROOT}/include")
    get_target_property(kind ${target} TYPE)
    if(NOT kind STREQUAL "STATIC_LIBRARY")
        # Prefer this SDK even when another overlay has a MuJoCo library.
        target_link_options(${target} PRIVATE "-Wl,--disable-new-dtags")
        set_target_properties(${target} PROPERTIES
            BUILD_RPATH "${sdk_libdir}"
            INSTALL_RPATH "${sdk_libdir}")
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

add_library(robot_model STATIC src/robot_model.cpp)
set_target_properties(robot_model PROPERTIES POSITION_INDEPENDENT_CODE ON)
configure_mujoco_target(robot_model)
target_link_libraries(robot_model PUBLIC "${sdk_library}")

add_library(${PROJECT_NAME} SHARED src/model.cpp src/mujoco_system.cpp)
configure_mujoco_target(${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME} PUBLIC
    geometry_msgs hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs std_msgs)
target_link_libraries(${PROJECT_NAME} PRIVATE robot_model tinyxml2::tinyxml2)

option(ENGIBOT_MUJOCO_VIEWER "Build the native viewer when GLFW is available" ON)
if(ENGIBOT_MUJOCO_VIEWER)
    find_package(glfw3 3.3 QUIET)
    if(NOT TARGET glfw)
        message(WARNING "GLFW 3.3 not found. Building headless. For the viewer install libglfw3-dev.")
    endif()
endif()

# The scene and snapshot tests never link GLFW or require a display.
if(BUILD_TESTING OR (ENGIBOT_MUJOCO_VIEWER AND TARGET glfw))
    add_library(viewer_model STATIC src/viewer_model.cpp)
    configure_mujoco_target(viewer_model)
    ament_target_dependencies(viewer_model PUBLIC ament_index_cpp)
    target_link_libraries(viewer_model PUBLIC robot_model tinyxml2::tinyxml2)
endif()

if(ENGIBOT_MUJOCO_VIEWER AND TARGET glfw)
    add_executable(mujoco_viewer src/viewer.cpp)
    configure_mujoco_target(mujoco_viewer)
    ament_target_dependencies(mujoco_viewer PUBLIC hardware_interface rclcpp std_msgs)
    target_link_libraries(mujoco_viewer PRIVATE viewer_model glfw)
    install(TARGETS mujoco_viewer DESTINATION lib/${PROJECT_NAME})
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
        configure_mujoco_target(test_mujoco_system)
        target_include_directories(test_mujoco_system PRIVATE src)
        target_compile_definitions(test_mujoco_system PRIVATE
            TEST_URDF_DIR="${CMAKE_CURRENT_BINARY_DIR}")
        ament_target_dependencies(test_mujoco_system
            geometry_msgs hardware_interface pluginlib rclcpp rclcpp_lifecycle sensor_msgs std_msgs)
        target_link_libraries(test_mujoco_system robot_model)

        ament_add_gtest(test_viewer test/test_viewer.cpp TIMEOUT 180)
        if(TARGET test_viewer)
            add_dependencies(test_viewer test_descriptions)
            configure_mujoco_target(test_viewer)
            target_include_directories(test_viewer PRIVATE src)
            target_compile_definitions(test_viewer PRIVATE
                TEST_URDF_DIR="${CMAKE_CURRENT_BINARY_DIR}")
            ament_target_dependencies(test_viewer std_msgs)
            target_link_libraries(test_viewer viewer_model)
        endif()
    endif()
endif()

ament_package()
