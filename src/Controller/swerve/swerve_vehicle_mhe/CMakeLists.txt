cmake_minimum_required(VERSION 3.19)
project(swerve_vehicle_mhe LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

set(ACADOS_SOURCE_DIR "$ENV{ACADOS_SOURCE_DIR}" CACHE PATH "acados installation root")
if(NOT EXISTS "${ACADOS_SOURCE_DIR}/include/acados_c/ocp_nlp_interface.h")
    message(FATAL_ERROR "将 ACADOS_SOURCE_DIR 设置为 acados 安装根目录")
endif()
foreach(lib acados hpipm blasfeo)
    find_library(${lib}_library NAMES ${lib} PATHS "${ACADOS_SOURCE_DIR}/lib"
        NO_DEFAULT_PATH REQUIRED)
endforeach()

set(generated "${CMAKE_CURRENT_SOURCE_DIR}/generated/${PROJECT_NAME}")
set(dynamics "${generated}/${PROJECT_NAME}_model/${PROJECT_NAME}_dyn_disc_phi")
set(cost "${generated}/${PROJECT_NAME}_cost/${PROJECT_NAME}_cost_y")
add_library(${PROJECT_NAME} SHARED
    src/swerve_vehicle_mhe.cpp
    ${generated}/acados_solver_${PROJECT_NAME}.c
    ${dynamics}_fun.c
    ${dynamics}_fun_jac.c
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
target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/generated>
    $<INSTALL_INTERFACE:include>
    PRIVATE "${generated}")
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
    "${ACADOS_SOURCE_DIR}/include"
    "${ACADOS_SOURCE_DIR}/include/acados"
    "${ACADOS_SOURCE_DIR}/include/blasfeo/include"
    "${ACADOS_SOURCE_DIR}/include/hpipm/include"
)
target_link_libraries(${PROJECT_NAME} PRIVATE Eigen3::Eigen Threads::Threads
    ${acados_library} ${hpipm_library} ${blasfeo_library} m)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(FILES "${generated}/model.hpp" DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_parameter_bounds test/test_parameter_bounds.cpp)
    target_link_libraries(test_parameter_bounds ${PROJECT_NAME})
endif()

ament_package()
