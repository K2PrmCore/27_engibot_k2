// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from input_interface:msg/EnableCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__STRUCT_H_
#define INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/EnableCommand in the package input_interface.
/**
  * Manager authorization stream for the four MIT lower controllers.
  * Contains no motion, control mode or gamepad information.
  * session is the positive Manager session; sequence increases per tick.
  * An epoch of 0 revokes that channel; nonzero epochs are exact uint64 values
  * in [1, 2^53-1] assigned independently per channel.
 */
typedef struct input_interface__msg__EnableCommand
{
  uint64_t session;
  uint64_t sequence;
  uint64_t swerve_epoch;
  uint64_t gimbal_epoch;
  uint64_t arm_epoch;
  uint64_t gantry_epoch;
} input_interface__msg__EnableCommand;

// Struct for a sequence of input_interface__msg__EnableCommand.
typedef struct input_interface__msg__EnableCommand__Sequence
{
  input_interface__msg__EnableCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} input_interface__msg__EnableCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__STRUCT_H_
