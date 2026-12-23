// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from input_interface:msg/GamepadInput.idl
// generated code does not contain a copyright notice
#include "input_interface/msg/detail/gamepad_input__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
input_interface__msg__GamepadInput__init(input_interface__msg__GamepadInput * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    input_interface__msg__GamepadInput__fini(msg);
    return false;
  }
  // is_online
  // receiver_session
  // session
  // sequence
  // disable_seq
  // buttons
  // left_trigger
  // right_trigger
  // left_stick_x
  // left_stick_y
  // right_stick_x
  // right_stick_y
  return true;
}

void
input_interface__msg__GamepadInput__fini(input_interface__msg__GamepadInput * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // is_online
  // receiver_session
  // session
  // sequence
  // disable_seq
  // buttons
  // left_trigger
  // right_trigger
  // left_stick_x
  // left_stick_y
  // right_stick_x
  // right_stick_y
}

bool
input_interface__msg__GamepadInput__are_equal(const input_interface__msg__GamepadInput * lhs, const input_interface__msg__GamepadInput * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // is_online
  if (lhs->is_online != rhs->is_online) {
    return false;
  }
  // receiver_session
  if (lhs->receiver_session != rhs->receiver_session) {
    return false;
  }
  // session
  if (lhs->session != rhs->session) {
    return false;
  }
  // sequence
  if (lhs->sequence != rhs->sequence) {
    return false;
  }
  // disable_seq
  if (lhs->disable_seq != rhs->disable_seq) {
    return false;
  }
  // buttons
  if (lhs->buttons != rhs->buttons) {
    return false;
  }
  // left_trigger
  if (lhs->left_trigger != rhs->left_trigger) {
    return false;
  }
  // right_trigger
  if (lhs->right_trigger != rhs->right_trigger) {
    return false;
  }
  // left_stick_x
  if (lhs->left_stick_x != rhs->left_stick_x) {
    return false;
  }
  // left_stick_y
  if (lhs->left_stick_y != rhs->left_stick_y) {
    return false;
  }
  // right_stick_x
  if (lhs->right_stick_x != rhs->right_stick_x) {
    return false;
  }
  // right_stick_y
  if (lhs->right_stick_y != rhs->right_stick_y) {
    return false;
  }
  return true;
}

bool
input_interface__msg__GamepadInput__copy(
  const input_interface__msg__GamepadInput * input,
  input_interface__msg__GamepadInput * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // is_online
  output->is_online = input->is_online;
  // receiver_session
  output->receiver_session = input->receiver_session;
  // session
  output->session = input->session;
  // sequence
  output->sequence = input->sequence;
  // disable_seq
  output->disable_seq = input->disable_seq;
  // buttons
  output->buttons = input->buttons;
  // left_trigger
  output->left_trigger = input->left_trigger;
  // right_trigger
  output->right_trigger = input->right_trigger;
  // left_stick_x
  output->left_stick_x = input->left_stick_x;
  // left_stick_y
  output->left_stick_y = input->left_stick_y;
  // right_stick_x
  output->right_stick_x = input->right_stick_x;
  // right_stick_y
  output->right_stick_y = input->right_stick_y;
  return true;
}

input_interface__msg__GamepadInput *
input_interface__msg__GamepadInput__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__GamepadInput * msg = (input_interface__msg__GamepadInput *)allocator.allocate(sizeof(input_interface__msg__GamepadInput), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(input_interface__msg__GamepadInput));
  bool success = input_interface__msg__GamepadInput__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
input_interface__msg__GamepadInput__destroy(input_interface__msg__GamepadInput * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    input_interface__msg__GamepadInput__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
input_interface__msg__GamepadInput__Sequence__init(input_interface__msg__GamepadInput__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__GamepadInput * data = NULL;

  if (size) {
    data = (input_interface__msg__GamepadInput *)allocator.zero_allocate(size, sizeof(input_interface__msg__GamepadInput), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = input_interface__msg__GamepadInput__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        input_interface__msg__GamepadInput__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
input_interface__msg__GamepadInput__Sequence__fini(input_interface__msg__GamepadInput__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      input_interface__msg__GamepadInput__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

input_interface__msg__GamepadInput__Sequence *
input_interface__msg__GamepadInput__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__GamepadInput__Sequence * array = (input_interface__msg__GamepadInput__Sequence *)allocator.allocate(sizeof(input_interface__msg__GamepadInput__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = input_interface__msg__GamepadInput__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
input_interface__msg__GamepadInput__Sequence__destroy(input_interface__msg__GamepadInput__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    input_interface__msg__GamepadInput__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
input_interface__msg__GamepadInput__Sequence__are_equal(const input_interface__msg__GamepadInput__Sequence * lhs, const input_interface__msg__GamepadInput__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!input_interface__msg__GamepadInput__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
input_interface__msg__GamepadInput__Sequence__copy(
  const input_interface__msg__GamepadInput__Sequence * input,
  input_interface__msg__GamepadInput__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(input_interface__msg__GamepadInput);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    input_interface__msg__GamepadInput * data =
      (input_interface__msg__GamepadInput *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!input_interface__msg__GamepadInput__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          input_interface__msg__GamepadInput__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!input_interface__msg__GamepadInput__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
