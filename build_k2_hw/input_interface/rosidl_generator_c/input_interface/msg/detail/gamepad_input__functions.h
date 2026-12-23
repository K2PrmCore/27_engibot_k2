// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from input_interface:msg/GamepadInput.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__FUNCTIONS_H_
#define INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "input_interface/msg/rosidl_generator_c__visibility_control.h"

#include "input_interface/msg/detail/gamepad_input__struct.h"

/// Initialize msg/GamepadInput message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * input_interface__msg__GamepadInput
 * )) before or use
 * input_interface__msg__GamepadInput__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
bool
input_interface__msg__GamepadInput__init(input_interface__msg__GamepadInput * msg);

/// Finalize msg/GamepadInput message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
void
input_interface__msg__GamepadInput__fini(input_interface__msg__GamepadInput * msg);

/// Create msg/GamepadInput message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * input_interface__msg__GamepadInput__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
input_interface__msg__GamepadInput *
input_interface__msg__GamepadInput__create();

/// Destroy msg/GamepadInput message.
/**
 * It calls
 * input_interface__msg__GamepadInput__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
void
input_interface__msg__GamepadInput__destroy(input_interface__msg__GamepadInput * msg);

/// Check for msg/GamepadInput message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
bool
input_interface__msg__GamepadInput__are_equal(const input_interface__msg__GamepadInput * lhs, const input_interface__msg__GamepadInput * rhs);

/// Copy a msg/GamepadInput message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
bool
input_interface__msg__GamepadInput__copy(
  const input_interface__msg__GamepadInput * input,
  input_interface__msg__GamepadInput * output);

/// Initialize array of msg/GamepadInput messages.
/**
 * It allocates the memory for the number of elements and calls
 * input_interface__msg__GamepadInput__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
bool
input_interface__msg__GamepadInput__Sequence__init(input_interface__msg__GamepadInput__Sequence * array, size_t size);

/// Finalize array of msg/GamepadInput messages.
/**
 * It calls
 * input_interface__msg__GamepadInput__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
void
input_interface__msg__GamepadInput__Sequence__fini(input_interface__msg__GamepadInput__Sequence * array);

/// Create array of msg/GamepadInput messages.
/**
 * It allocates the memory for the array and calls
 * input_interface__msg__GamepadInput__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
input_interface__msg__GamepadInput__Sequence *
input_interface__msg__GamepadInput__Sequence__create(size_t size);

/// Destroy array of msg/GamepadInput messages.
/**
 * It calls
 * input_interface__msg__GamepadInput__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
void
input_interface__msg__GamepadInput__Sequence__destroy(input_interface__msg__GamepadInput__Sequence * array);

/// Check for msg/GamepadInput message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
bool
input_interface__msg__GamepadInput__Sequence__are_equal(const input_interface__msg__GamepadInput__Sequence * lhs, const input_interface__msg__GamepadInput__Sequence * rhs);

/// Copy an array of msg/GamepadInput messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_input_interface
bool
input_interface__msg__GamepadInput__Sequence__copy(
  const input_interface__msg__GamepadInput__Sequence * input,
  input_interface__msg__GamepadInput__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__FUNCTIONS_H_
