cmake_minimum_required(VERSION 3.19)
project(swerve_mpc_solver LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(engibot_control REQUIRED)
find_package(swerve_vehicle_mhe REQUIRED)
find_package(Threads REQUIRED)

set(ACADOS_SOURCE_DIR "$ENV{ACADOS_SOURCE_DIR}" CACHE PATH "acados installation root")
if(NOT EXISTS "${ACADOS_SOURCE_DIR}/include/acados_c/ocp_nlp_interface.h")
    message(FATAL_ERROR "将 ACADOS_SOURCE_DIR 设置为 acados 安装根目录")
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

# 只将生成 Makefile 中的 MODEL_SRC 与 OCP_SRC 编入库中。
set(dynamics "${generated}/${model}_model/${model}_dyn_disc_phi")
set(constraints "${generated}/${model}_constraints/${model}_constr_h")
set(cost "${generated}/${model}_cost/${model}_cost_y")
add_library(${PROJECT_NAME} SHARED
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
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17 PRIVATE c_std_99)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    SWERVE_SOLVER_HEADER="acados_solver_${solver_name}.h"
    SWERVE_SOLVER_NAME=${solver_name}
    SWERVE_SOLVER_PREFIX=${solver_prefix}
)
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    PRIVATE "${generated}"
)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
    "${ACADOS_SOURCE_DIR}/include"
    "${ACADOS_SOURCE_DIR}/include/acados"
    "${ACADOS_SOURCE_DIR}/include/blasfeo/include"
    "${ACADOS_SOURCE_DIR}/include/hpipm/include"
)
target_link_libraries(${PROJECT_NAME} PUBLIC
    engibot_control::engibot_control
    swerve_vehicle_mhe::swerve_vehicle_mhe
    PRIVATE
    ${acados_library} ${hpipm_library} ${blasfeo_library} m
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${PROJECT_NAME} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic>")
endif()

install(TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(engibot_control swerve_vehicle_mhe)

ament_package()
