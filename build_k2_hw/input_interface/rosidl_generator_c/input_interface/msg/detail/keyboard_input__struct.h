// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from input_interface:msg/KeyboardInput.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__KEYBOARD_INPUT__STRUCT_H_
#define INPUT_INTERFACE__MSG__DETAIL__KEYBOARD_INPUT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"

/// Struct defined in msg/KeyboardInput in the package input_interface.
typedef struct input_interface__msg__KeyboardInput
{
  std_msgs__msg__Header header;
  bool is_online;
  bool enabled;
  uint8_t sa;
  uint8_t sc;
  /// Legacy names map to internal right/left stick X/Y raw counts.
  int16_t rocker_r;
  int16_t rocker_r1;
  int16_t rocker_l;
  int16_t rocker_l1;
  uint64_t operation_seq;
  uint64_t disable_seq;
  uint64_t enable_seq;
} input_interface__msg__KeyboardInput;

// Struct for a sequence of input_interface__msg__KeyboardInput.
typedef struct input_interface__msg__KeyboardInput__Sequence
{
  input_interface__msg__KeyboardInput * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} input_interface__msg__KeyboardInput__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // INPUT_INTERFACE__MSG__DETAIL__KEYBOARD_INPUT__STRUCT_H_
