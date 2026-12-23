#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "arm_motion_controller::arm_motion_controller" for configuration ""
set_property(TARGET arm_motion_controller::arm_motion_controller APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(arm_motion_controller::arm_motion_controller PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libarm_motion_controller.so"
  IMPORTED_SONAME_NOCONFIG "libarm_motion_controller.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS arm_motion_controller::arm_motion_controller )
list(APPEND _IMPORT_CHECK_FILES_FOR_arm_motion_controller::arm_motion_controller "${_IMPORT_PREFIX}/lib/libarm_motion_controller.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
