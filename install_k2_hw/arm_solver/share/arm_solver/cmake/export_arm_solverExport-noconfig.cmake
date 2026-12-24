#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "arm_solver::arm_solver" for configuration ""
set_property(TARGET arm_solver::arm_solver APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(arm_solver::arm_solver PROPERTIES
  IMPORTED_LINK_DEPENDENT_LIBRARIES_NOCONFIG "yaml-cpp"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libarm_solver.so"
  IMPORTED_SONAME_NOCONFIG "libarm_solver.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS arm_solver::arm_solver )
list(APPEND _IMPORT_CHECK_FILES_FOR_arm_solver::arm_solver "${_IMPORT_PREFIX}/lib/libarm_solver.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
