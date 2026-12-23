// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from input_interface:msg/GamepadInput.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__STRUCT_H_
#define INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'DPAD_UP'.
enum
{
  input_interface__msg__GamepadInput__DPAD_UP = 1
};

/// Constant 'DPAD_DOWN'.
enum
{
  input_interface__msg__GamepadInput__DPAD_DOWN = 2
};

/// Constant 'DPAD_LEFT'.
enum
{
  input_interface__msg__GamepadInput__DPAD_LEFT = 4
};

/// Constant 'DPAD_RIGHT'.
enum
{
  input_interface__msg__GamepadInput__DPAD_RIGHT = 8
};

/// Constant 'START'.
enum
{
  input_interface__msg__GamepadInput__START = 16
};

/// Constant 'BACK'.
enum
{
  input_interface__msg__GamepadInput__BACK = 32
};

/// Constant 'LEFT_THUMB'.
enum
{
  input_interface__msg__GamepadInput__LEFT_THUMB = 64
};

/// Constant 'RIGHT_THUMB'.
enum
{
  input_interface__msg__GamepadInput__RIGHT_THUMB = 128
};

/// Constant 'LEFT_SHOULDER'.
enum
{
  input_interface__msg__GamepadInput__LEFT_SHOULDER = 256
};

/// Constant 'RIGHT_SHOULDER'.
enum
{
  input_interface__msg__GamepadInput__RIGHT_SHOULDER = 512
};

/// Constant 'A'.
enum
{
  input_interface__msg__GamepadInput__A = 4096
};

/// Constant 'B'.
enum
{
  input_interface__msg__GamepadInput__B = 8192
};

/// Constant 'X'.
enum
{
  input_interface__msg__GamepadInput__X = 16384
};

/// Constant 'Y'.
enum
{
  input_interface__msg__GamepadInput__Y = 32768
};

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"

/// Struct defined in msg/GamepadInput in the package input_interface.
typedef struct input_interface__msg__GamepadInput
{
  std_msgs__msg__Header header;
  bool is_online;
  uint64_t receiver_session;
  uint64_t session;
  uint64_t sequence;
  uint64_t disable_seq;
  uint16_t buttons;
  uint8_t left_trigger;
  uint8_t right_trigger;
  int16_t left_stick_x;
  int16_t left_stick_y;
  int16_t right_stick_x;
  int16_t right_stick_y;
} input_interface__msg__GamepadInput;

// Struct for a sequence of input_interface__msg__GamepadInput.
typedef struct input_interface__msg__GamepadInput__Sequence
{
  input_interface__msg__GamepadInput * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} input_interface__msg__GamepadInput__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__STRUCT_H_
