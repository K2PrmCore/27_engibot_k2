#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "swerve_mpc_solver::swerve_mpc_solver" for configuration ""
set_property(TARGET swerve_mpc_solver::swerve_mpc_solver APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(swerve_mpc_solver::swerve_mpc_solver PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libswerve_mpc_solver.so"
  IMPORTED_SONAME_NOCONFIG "libswerve_mpc_solver.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS swerve_mpc_solver::swerve_mpc_solver )
list(APPEND _IMPORT_CHECK_FILES_FOR_swerve_mpc_solver::swerve_mpc_solver "${_IMPORT_PREFIX}/lib/libswerve_mpc_solver.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
