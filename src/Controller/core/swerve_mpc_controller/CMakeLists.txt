cmake_minimum_required(VERSION 3.19)
project(swerve_mpc_controller LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

set(ACADOS_SOURCE_DIR "$ENV{ACADOS_SOURCE_DIR}" CACHE PATH "acados installation root")
if(NOT EXISTS "${ACADOS_SOURCE_DIR}/include/acados_c/ocp_nlp_interface.h")
    message(FATAL_ERROR "Set ACADOS_SOURCE_DIR to the acados installation root")
endif()
foreach(lib acados hpipm blasfeo)
    find_library(${lib}_library NAMES ${lib} PATHS "${ACADOS_SOURCE_DIR}/lib"
        NO_DEFAULT_PATH REQUIRED)
endforeach()

set(model swerve_predictive_allocator)
set(generated "${CMAKE_CURRENT_SOURCE_DIR}/generated/${model}")
set(ocp_json "${generated}/acados_ocp_${model}.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${ocp_json}")
file(READ "${ocp_json}" ocp)
string(JSON solver_name GET "${ocp}" name)
string(TOUPPER "${solver_name}" solver_prefix)

# Only MODEL_SRC and OCP_SRC from the generated Makefile belong in the library.
set(dynamics "${generated}/${model}_model/${model}_dyn_disc_phi")
set(constraints "${generated}/${model}_constraints/${model}_constr_h")
set(cost "${generated}/${model}_cost/${model}_cost_y")
add_library(swerve_mpc_solver STATIC
    src/swerve_mpc_solver.cpp
    ${generated}/acados_solver_${solver_name}.c
    ${dynamics}_fun.c
    ${dynamics}_fun_jac.c
    ${constraints}_0_fun.c
    ${constraints}_0_fun_jac_uxt_zt.c
    ${constraints}_fun.c
    ${constraints}_fun_jac_uxt_zt.c
    ${cost}_0_fun.c
    ${cost}_0_fun_jac_ut_xt.c
    ${cost}_0_hess.c
    ${cost}_fun.c
    ${cost}_fun_jac_ut_xt.c
    ${cost}_hess.c
    ${cost}_e_fun.c
    ${cost}_e_fun_jac_ut_xt.c
    ${cost}_e_hess.c
)
set_target_properties(swerve_mpc_solver PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(swerve_mpc_solver PUBLIC cxx_std_17 PRIVATE c_std_99)
target_compile_definitions(swerve_mpc_solver PRIVATE
    SWERVE_SOLVER_HEADER="acados_solver_${solver_name}.h"
    SWERVE_SOLVER_NAME=${solver_name}
    SWERVE_SOLVER_PREFIX=${solver_prefix}
)
target_include_directories(swerve_mpc_solver PUBLIC include PRIVATE "${generated}")
target_include_directories(swerve_mpc_solver SYSTEM PRIVATE
    "${ACADOS_SOURCE_DIR}/include"
    "${ACADOS_SOURCE_DIR}/include/acados"
    "${ACADOS_SOURCE_DIR}/include/blasfeo/include"
    "${ACADOS_SOURCE_DIR}/include/hpipm/include"
)
target_link_libraries(swerve_mpc_solver PRIVATE
    ${acados_library} ${hpipm_library} ${blasfeo_library} m)

add_library(${PROJECT_NAME} SHARED src/swerve_mpc_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}
    controller_interface geometry_msgs hardware_interface pluginlib
    rclcpp rclcpp_lifecycle realtime_tools sensor_msgs)
target_link_libraries(${PROJECT_NAME} swerve_mpc_solver Threads::Threads)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(swerve_mpc_solver PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic>")
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

pluginlib_export_plugin_description_file(controller_interface swerve_mpc_controller.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_swerve_mpc_solver test/test_swerve_mpc_solver.cpp)
    if(TARGET test_swerve_mpc_solver)
        target_link_libraries(test_swerve_mpc_solver swerve_mpc_solver)
    endif()

    ament_add_gtest(test_swerve_mpc_controller test/test_swerve_mpc_controller.cpp
        ENV "ROS_LOCALHOST_ONLY=1")
    if(TARGET test_swerve_mpc_controller)
        target_compile_features(test_swerve_mpc_controller PRIVATE cxx_std_17)
        ament_target_dependencies(test_swerve_mpc_controller
            controller_interface geometry_msgs hardware_interface pluginlib
            rclcpp rclcpp_lifecycle sensor_msgs)
    endif()
endif()

ament_package()
