// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from engibot_interfaces:msg/InputState.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__FUNCTIONS_H_
#define ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "engibot_interfaces/msg/rosidl_generator_c__visibility_control.h"

#include "engibot_interfaces/msg/detail/input_state__struct.h"

/// Initialize msg/InputState message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * engibot_interfaces__msg__InputState
 * )) before or use
 * engibot_interfaces__msg__InputState__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
bool
engibot_interfaces__msg__InputState__init(engibot_interfaces__msg__InputState * msg);

/// Finalize msg/InputState message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
void
engibot_interfaces__msg__InputState__fini(engibot_interfaces__msg__InputState * msg);

/// Create msg/InputState message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * engibot_interfaces__msg__InputState__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
engibot_interfaces__msg__InputState *
engibot_interfaces__msg__InputState__create();

/// Destroy msg/InputState message.
/**
 * It calls
 * engibot_interfaces__msg__InputState__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
void
engibot_interfaces__msg__InputState__destroy(engibot_interfaces__msg__InputState * msg);

/// Check for msg/InputState message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
bool
engibot_interfaces__msg__InputState__are_equal(const engibot_interfaces__msg__InputState * lhs, const engibot_interfaces__msg__InputState * rhs);

/// Copy a msg/InputState message.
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
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
bool
engibot_interfaces__msg__InputState__copy(
  const engibot_interfaces__msg__InputState * input,
  engibot_interfaces__msg__InputState * output);

/// Initialize array of msg/InputState messages.
/**
 * It allocates the memory for the number of elements and calls
 * engibot_interfaces__msg__InputState__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
bool
engibot_interfaces__msg__InputState__Sequence__init(engibot_interfaces__msg__InputState__Sequence * array, size_t size);

/// Finalize array of msg/InputState messages.
/**
 * It calls
 * engibot_interfaces__msg__InputState__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
void
engibot_interfaces__msg__InputState__Sequence__fini(engibot_interfaces__msg__InputState__Sequence * array);

/// Create array of msg/InputState messages.
/**
 * It allocates the memory for the array and calls
 * engibot_interfaces__msg__InputState__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
engibot_interfaces__msg__InputState__Sequence *
engibot_interfaces__msg__InputState__Sequence__create(size_t size);

/// Destroy array of msg/InputState messages.
/**
 * It calls
 * engibot_interfaces__msg__InputState__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
void
engibot_interfaces__msg__InputState__Sequence__destroy(engibot_interfaces__msg__InputState__Sequence * array);

/// Check for msg/InputState message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
bool
engibot_interfaces__msg__InputState__Sequence__are_equal(const engibot_interfaces__msg__InputState__Sequence * lhs, const engibot_interfaces__msg__InputState__Sequence * rhs);

/// Copy an array of msg/InputState messages.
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
ROSIDL_GENERATOR_C_PUBLIC_engibot_interfaces
bool
engibot_interfaces__msg__InputState__Sequence__copy(
  const engibot_interfaces__msg__InputState__Sequence * input,
  engibot_interfaces__msg__InputState__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__FUNCTIONS_H_
