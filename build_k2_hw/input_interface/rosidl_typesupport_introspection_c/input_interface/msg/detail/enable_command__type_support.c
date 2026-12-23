// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from input_interface:msg/EnableCommand.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "input_interface/msg/detail/enable_command__rosidl_typesupport_introspection_c.h"
#include "input_interface/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "input_interface/msg/detail/enable_command__functions.h"
#include "input_interface/msg/detail/enable_command__struct.h"


#ifdef __cplusplus
extern "C"
{
#endif

void input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  input_interface__msg__EnableCommand__init(message_memory);
}

void input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_fini_function(void * message_memory)
{
  input_interface__msg__EnableCommand__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_member_array[6] = {
  {
    "session",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(input_interface__msg__EnableCommand, session),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "sequence",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(input_interface__msg__EnableCommand, sequence),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "swerve_epoch",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(input_interface__msg__EnableCommand, swerve_epoch),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "gimbal_epoch",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(input_interface__msg__EnableCommand, gimbal_epoch),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "arm_epoch",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(input_interface__msg__EnableCommand, arm_epoch),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "gantry_epoch",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT64,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(input_interface__msg__EnableCommand, gantry_epoch),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_members = {
  "input_interface__msg",  // message namespace
  "EnableCommand",  // message name
  6,  // number of fields
  sizeof(input_interface__msg__EnableCommand),
  input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_member_array,  // message members
  input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_init_function,  // function to initialize message memory (memory has to be allocated)
  input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_type_support_handle = {
  0,
  &input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_input_interface
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, input_interface, msg, EnableCommand)() {
  if (!input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_type_support_handle.typesupport_identifier) {
    input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &input_interface__msg__EnableCommand__rosidl_typesupport_introspection_c__EnableCommand_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
