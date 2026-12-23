// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from engibot_interfaces:msg/KeyboardInput.idl
// generated code does not contain a copyright notice
#include "engibot_interfaces/msg/detail/keyboard_input__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
engibot_interfaces__msg__KeyboardInput__init(engibot_interfaces__msg__KeyboardInput * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    engibot_interfaces__msg__KeyboardInput__fini(msg);
    return false;
  }
  // is_online
  // enabled
  // sa
  // sc
  // rocker_r
  // rocker_r1
  // rocker_l
  // rocker_l1
  // operation_seq
  // disable_seq
  // enable_seq
  return true;
}

void
engibot_interfaces__msg__KeyboardInput__fini(engibot_interfaces__msg__KeyboardInput * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // is_online
  // enabled
  // sa
  // sc
  // rocker_r
  // rocker_r1
  // rocker_l
  // rocker_l1
  // operation_seq
  // disable_seq
  // enable_seq
}

bool
engibot_interfaces__msg__KeyboardInput__are_equal(const engibot_interfaces__msg__KeyboardInput * lhs, const engibot_interfaces__msg__KeyboardInput * rhs)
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
  // enabled
  if (lhs->enabled != rhs->enabled) {
    return false;
  }
  // sa
  if (lhs->sa != rhs->sa) {
    return false;
  }
  // sc
  if (lhs->sc != rhs->sc) {
    return false;
  }
  // rocker_r
  if (lhs->rocker_r != rhs->rocker_r) {
    return false;
  }
  // rocker_r1
  if (lhs->rocker_r1 != rhs->rocker_r1) {
    return false;
  }
  // rocker_l
  if (lhs->rocker_l != rhs->rocker_l) {
    return false;
  }
  // rocker_l1
  if (lhs->rocker_l1 != rhs->rocker_l1) {
    return false;
  }
  // operation_seq
  if (lhs->operation_seq != rhs->operation_seq) {
    return false;
  }
  // disable_seq
  if (lhs->disable_seq != rhs->disable_seq) {
    return false;
  }
  // enable_seq
  if (lhs->enable_seq != rhs->enable_seq) {
    return false;
  }
  return true;
}

bool
engibot_interfaces__msg__KeyboardInput__copy(
  const engibot_interfaces__msg__KeyboardInput * input,
  engibot_interfaces__msg__KeyboardInput * output)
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
  // enabled
  output->enabled = input->enabled;
  // sa
  output->sa = input->sa;
  // sc
  output->sc = input->sc;
  // rocker_r
  output->rocker_r = input->rocker_r;
  // rocker_r1
  output->rocker_r1 = input->rocker_r1;
  // rocker_l
  output->rocker_l = input->rocker_l;
  // rocker_l1
  output->rocker_l1 = input->rocker_l1;
  // operation_seq
  output->operation_seq = input->operation_seq;
  // disable_seq
  output->disable_seq = input->disable_seq;
  // enable_seq
  output->enable_seq = input->enable_seq;
  return true;
}

engibot_interfaces__msg__KeyboardInput *
engibot_interfaces__msg__KeyboardInput__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__KeyboardInput * msg = (engibot_interfaces__msg__KeyboardInput *)allocator.allocate(sizeof(engibot_interfaces__msg__KeyboardInput), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(engibot_interfaces__msg__KeyboardInput));
  bool success = engibot_interfaces__msg__KeyboardInput__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
engibot_interfaces__msg__KeyboardInput__destroy(engibot_interfaces__msg__KeyboardInput * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    engibot_interfaces__msg__KeyboardInput__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
engibot_interfaces__msg__KeyboardInput__Sequence__init(engibot_interfaces__msg__KeyboardInput__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__KeyboardInput * data = NULL;

  if (size) {
    data = (engibot_interfaces__msg__KeyboardInput *)allocator.zero_allocate(size, sizeof(engibot_interfaces__msg__KeyboardInput), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = engibot_interfaces__msg__KeyboardInput__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        engibot_interfaces__msg__KeyboardInput__fini(&data[i - 1]);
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
engibot_interfaces__msg__KeyboardInput__Sequence__fini(engibot_interfaces__msg__KeyboardInput__Sequence * array)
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
      engibot_interfaces__msg__KeyboardInput__fini(&array->data[i]);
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

engibot_interfaces__msg__KeyboardInput__Sequence *
engibot_interfaces__msg__KeyboardInput__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__KeyboardInput__Sequence * array = (engibot_interfaces__msg__KeyboardInput__Sequence *)allocator.allocate(sizeof(engibot_interfaces__msg__KeyboardInput__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = engibot_interfaces__msg__KeyboardInput__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
engibot_interfaces__msg__KeyboardInput__Sequence__destroy(engibot_interfaces__msg__KeyboardInput__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    engibot_interfaces__msg__KeyboardInput__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
engibot_interfaces__msg__KeyboardInput__Sequence__are_equal(const engibot_interfaces__msg__KeyboardInput__Sequence * lhs, const engibot_interfaces__msg__KeyboardInput__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!engibot_interfaces__msg__KeyboardInput__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
engibot_interfaces__msg__KeyboardInput__Sequence__copy(
  const engibot_interfaces__msg__KeyboardInput__Sequence * input,
  engibot_interfaces__msg__KeyboardInput__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(engibot_interfaces__msg__KeyboardInput);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    engibot_interfaces__msg__KeyboardInput * data =
      (engibot_interfaces__msg__KeyboardInput *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!engibot_interfaces__msg__KeyboardInput__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          engibot_interfaces__msg__KeyboardInput__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!engibot_interfaces__msg__KeyboardInput__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
