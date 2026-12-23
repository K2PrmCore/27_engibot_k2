#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "arm_dynamics::arm_dynamics" for configuration ""
set_property(TARGET arm_dynamics::arm_dynamics APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(arm_dynamics::arm_dynamics PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libarm_dynamics.so"
  IMPORTED_SONAME_NOCONFIG "libarm_dynamics.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS arm_dynamics::arm_dynamics )
list(APPEND _IMPORT_CHECK_FILES_FOR_arm_dynamics::arm_dynamics "${_IMPORT_PREFIX}/lib/libarm_dynamics.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
