#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "operator_command::operator_command" for configuration ""
set_property(TARGET operator_command::operator_command APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(operator_command::operator_command PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/liboperator_command.so"
  IMPORTED_SONAME_NOCONFIG "liboperator_command.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS operator_command::operator_command )
list(APPEND _IMPORT_CHECK_FILES_FOR_operator_command::operator_command "${_IMPORT_PREFIX}/lib/liboperator_command.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
