#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "swerve_mpc_controller::swerve_mpc_controller" for configuration ""
set_property(TARGET swerve_mpc_controller::swerve_mpc_controller APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(swerve_mpc_controller::swerve_mpc_controller PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libswerve_mpc_controller.so"
  IMPORTED_SONAME_NOCONFIG "libswerve_mpc_controller.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS swerve_mpc_controller::swerve_mpc_controller )
list(APPEND _IMPORT_CHECK_FILES_FOR_swerve_mpc_controller::swerve_mpc_controller "${_IMPORT_PREFIX}/lib/libswerve_mpc_controller.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
