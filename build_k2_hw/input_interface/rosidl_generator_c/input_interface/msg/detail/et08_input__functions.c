// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from input_interface:msg/Et08Input.idl
// generated code does not contain a copyright notice
#include "input_interface/msg/detail/et08_input__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
input_interface__msg__Et08Input__init(input_interface__msg__Et08Input * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    input_interface__msg__Et08Input__fini(msg);
    return false;
  }
  // rocker_r
  // rocker_r1
  // rocker_l
  // rocker_l1
  // sa
  // sb
  // sc
  // sd
  // is_online
  // receiver_session
  // disable_seq
  return true;
}

void
input_interface__msg__Et08Input__fini(input_interface__msg__Et08Input * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // rocker_r
  // rocker_r1
  // rocker_l
  // rocker_l1
  // sa
  // sb
  // sc
  // sd
  // is_online
  // receiver_session
  // disable_seq
}

bool
input_interface__msg__Et08Input__are_equal(const input_interface__msg__Et08Input * lhs, const input_interface__msg__Et08Input * rhs)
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
  // sa
  if (lhs->sa != rhs->sa) {
    return false;
  }
  // sb
  if (lhs->sb != rhs->sb) {
    return false;
  }
  // sc
  if (lhs->sc != rhs->sc) {
    return false;
  }
  // sd
  if (lhs->sd != rhs->sd) {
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
  // disable_seq
  if (lhs->disable_seq != rhs->disable_seq) {
    return false;
  }
  return true;
}

bool
input_interface__msg__Et08Input__copy(
  const input_interface__msg__Et08Input * input,
  input_interface__msg__Et08Input * output)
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
  // rocker_r
  output->rocker_r = input->rocker_r;
  // rocker_r1
  output->rocker_r1 = input->rocker_r1;
  // rocker_l
  output->rocker_l = input->rocker_l;
  // rocker_l1
  output->rocker_l1 = input->rocker_l1;
  // sa
  output->sa = input->sa;
  // sb
  output->sb = input->sb;
  // sc
  output->sc = input->sc;
  // sd
  output->sd = input->sd;
  // is_online
  output->is_online = input->is_online;
  // receiver_session
  output->receiver_session = input->receiver_session;
  // disable_seq
  output->disable_seq = input->disable_seq;
  return true;
}

input_interface__msg__Et08Input *
input_interface__msg__Et08Input__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__Et08Input * msg = (input_interface__msg__Et08Input *)allocator.allocate(sizeof(input_interface__msg__Et08Input), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(input_interface__msg__Et08Input));
  bool success = input_interface__msg__Et08Input__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
input_interface__msg__Et08Input__destroy(input_interface__msg__Et08Input * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    input_interface__msg__Et08Input__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
input_interface__msg__Et08Input__Sequence__init(input_interface__msg__Et08Input__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__Et08Input * data = NULL;

  if (size) {
    data = (input_interface__msg__Et08Input *)allocator.zero_allocate(size, sizeof(input_interface__msg__Et08Input), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = input_interface__msg__Et08Input__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        input_interface__msg__Et08Input__fini(&data[i - 1]);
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
input_interface__msg__Et08Input__Sequence__fini(input_interface__msg__Et08Input__Sequence * array)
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
      input_interface__msg__Et08Input__fini(&array->data[i]);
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

input_interface__msg__Et08Input__Sequence *
input_interface__msg__Et08Input__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__Et08Input__Sequence * array = (input_interface__msg__Et08Input__Sequence *)allocator.allocate(sizeof(input_interface__msg__Et08Input__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = input_interface__msg__Et08Input__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
input_interface__msg__Et08Input__Sequence__destroy(input_interface__msg__Et08Input__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    input_interface__msg__Et08Input__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
input_interface__msg__Et08Input__Sequence__are_equal(const input_interface__msg__Et08Input__Sequence * lhs, const input_interface__msg__Et08Input__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!input_interface__msg__Et08Input__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
input_interface__msg__Et08Input__Sequence__copy(
  const input_interface__msg__Et08Input__Sequence * input,
  input_interface__msg__Et08Input__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(input_interface__msg__Et08Input);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    input_interface__msg__Et08Input * data =
      (input_interface__msg__Et08Input *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!input_interface__msg__Et08Input__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          input_interface__msg__Et08Input__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!input_interface__msg__Et08Input__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
