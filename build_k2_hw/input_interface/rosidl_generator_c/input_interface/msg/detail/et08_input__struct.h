// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from input_interface:msg/Et08Input.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__STRUCT_H_
#define INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__STRUCT_H_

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

/// Struct defined in msg/Et08Input in the package input_interface.
typedef struct input_interface__msg__Et08Input
{
  std_msgs__msg__Header header;
  /// Legacy field names kept for ROS compatibility. Raw ET08 SBUS stick counts:
  /// rocker_r = right_stick_x, rocker_r1 = right_stick_y,
  /// rocker_l = left_stick_x, rocker_l1 = left_stick_y.
  int16_t rocker_r;
  int16_t rocker_r1;
  int16_t rocker_l;
  int16_t rocker_l1;
  uint8_t sa;
  uint8_t sb;
  uint8_t sc;
  uint8_t sd;
  bool is_online;
  /// Additive source state (old endpoints without these fields are incompatible):
  /// receiver_session is nonzero and changes on node start and device reset/reopen;
  /// disable_seq increments once on each usable -> disabled/offline edge.
  uint64_t receiver_session;
  uint64_t disable_seq;
} input_interface__msg__Et08Input;

// Struct for a sequence of input_interface__msg__Et08Input.
typedef struct input_interface__msg__Et08Input__Sequence
{
  input_interface__msg__Et08Input * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} input_interface__msg__Et08Input__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__STRUCT_H_
