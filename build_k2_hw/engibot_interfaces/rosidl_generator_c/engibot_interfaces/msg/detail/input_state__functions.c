// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from engibot_interfaces:msg/InputState.idl
// generated code does not contain a copyright notice
#include "engibot_interfaces/msg/detail/input_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `source`
#include "rosidl_runtime_c/string_functions.h"

bool
engibot_interfaces__msg__InputState__init(engibot_interfaces__msg__InputState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    engibot_interfaces__msg__InputState__fini(msg);
    return false;
  }
  // source
  if (!rosidl_runtime_c__String__init(&msg->source)) {
    engibot_interfaces__msg__InputState__fini(msg);
    return false;
  }
  // is_online
  // stream_session
  // packet_sequence
  // disconnect_seq
  // buttons
  // left_trigger
  // right_trigger
  // left_stick_x
  // left_stick_y
  // right_stick_x
  // right_stick_y
  // sa
  // sb
  // sc
  // sd
  return true;
}

void
engibot_interfaces__msg__InputState__fini(engibot_interfaces__msg__InputState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // source
  rosidl_runtime_c__String__fini(&msg->source);
  // is_online
  // stream_session
  // packet_sequence
  // disconnect_seq
  // buttons
  // left_trigger
  // right_trigger
  // left_stick_x
  // left_stick_y
  // right_stick_x
  // right_stick_y
  // sa
  // sb
  // sc
  // sd
}

bool
engibot_interfaces__msg__InputState__are_equal(const engibot_interfaces__msg__InputState * lhs, const engibot_interfaces__msg__InputState * rhs)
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
  // source
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->source), &(rhs->source)))
  {
    return false;
  }
  // is_online
  if (lhs->is_online != rhs->is_online) {
    return false;
  }
  // stream_session
  if (lhs->stream_session != rhs->stream_session) {
    return false;
  }
  // packet_sequence
  if (lhs->packet_sequence != rhs->packet_sequence) {
    return false;
  }
  // disconnect_seq
  if (lhs->disconnect_seq != rhs->disconnect_seq) {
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
  return true;
}

bool
engibot_interfaces__msg__InputState__copy(
  const engibot_interfaces__msg__InputState * input,
  engibot_interfaces__msg__InputState * output)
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
  // source
  if (!rosidl_runtime_c__String__copy(
      &(input->source), &(output->source)))
  {
    return false;
  }
  // is_online
  output->is_online = input->is_online;
  // stream_session
  output->stream_session = input->stream_session;
  // packet_sequence
  output->packet_sequence = input->packet_sequence;
  // disconnect_seq
  output->disconnect_seq = input->disconnect_seq;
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
  // sa
  output->sa = input->sa;
  // sb
  output->sb = input->sb;
  // sc
  output->sc = input->sc;
  // sd
  output->sd = input->sd;
  return true;
}

engibot_interfaces__msg__InputState *
engibot_interfaces__msg__InputState__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__InputState * msg = (engibot_interfaces__msg__InputState *)allocator.allocate(sizeof(engibot_interfaces__msg__InputState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(engibot_interfaces__msg__InputState));
  bool success = engibot_interfaces__msg__InputState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
engibot_interfaces__msg__InputState__destroy(engibot_interfaces__msg__InputState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    engibot_interfaces__msg__InputState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
engibot_interfaces__msg__InputState__Sequence__init(engibot_interfaces__msg__InputState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__InputState * data = NULL;

  if (size) {
    data = (engibot_interfaces__msg__InputState *)allocator.zero_allocate(size, sizeof(engibot_interfaces__msg__InputState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = engibot_interfaces__msg__InputState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        engibot_interfaces__msg__InputState__fini(&data[i - 1]);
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
engibot_interfaces__msg__InputState__Sequence__fini(engibot_interfaces__msg__InputState__Sequence * array)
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
      engibot_interfaces__msg__InputState__fini(&array->data[i]);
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

engibot_interfaces__msg__InputState__Sequence *
engibot_interfaces__msg__InputState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__InputState__Sequence * array = (engibot_interfaces__msg__InputState__Sequence *)allocator.allocate(sizeof(engibot_interfaces__msg__InputState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = engibot_interfaces__msg__InputState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
engibot_interfaces__msg__InputState__Sequence__destroy(engibot_interfaces__msg__InputState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    engibot_interfaces__msg__InputState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
engibot_interfaces__msg__InputState__Sequence__are_equal(const engibot_interfaces__msg__InputState__Sequence * lhs, const engibot_interfaces__msg__InputState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!engibot_interfaces__msg__InputState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
engibot_interfaces__msg__InputState__Sequence__copy(
  const engibot_interfaces__msg__InputState__Sequence * input,
  engibot_interfaces__msg__InputState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(engibot_interfaces__msg__InputState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    engibot_interfaces__msg__InputState * data =
      (engibot_interfaces__msg__InputState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!engibot_interfaces__msg__InputState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          engibot_interfaces__msg__InputState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!engibot_interfaces__msg__InputState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
