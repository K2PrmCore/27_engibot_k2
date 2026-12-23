#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "swerve_vehicle_mhe::swerve_vehicle_mhe" for configuration ""
set_property(TARGET swerve_vehicle_mhe::swerve_vehicle_mhe APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(swerve_vehicle_mhe::swerve_vehicle_mhe PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libswerve_vehicle_mhe.so"
  IMPORTED_SONAME_NOCONFIG "libswerve_vehicle_mhe.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS swerve_vehicle_mhe::swerve_vehicle_mhe )
list(APPEND _IMPORT_CHECK_FILES_FOR_swerve_vehicle_mhe::swerve_vehicle_mhe "${_IMPORT_PREFIX}/lib/libswerve_vehicle_mhe.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
