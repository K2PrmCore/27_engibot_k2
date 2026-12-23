#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "arm_model::arm_model" for configuration ""
set_property(TARGET arm_model::arm_model APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(arm_model::arm_model PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libarm_model.so"
  IMPORTED_SONAME_NOCONFIG "libarm_model.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS arm_model::arm_model )
list(APPEND _IMPORT_CHECK_FILES_FOR_arm_model::arm_model "${_IMPORT_PREFIX}/lib/libarm_model.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
