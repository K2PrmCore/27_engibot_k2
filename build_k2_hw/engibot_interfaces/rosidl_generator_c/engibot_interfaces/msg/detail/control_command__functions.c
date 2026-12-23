// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from engibot_interfaces:msg/ControlCommand.idl
// generated code does not contain a copyright notice
#include "engibot_interfaces/msg/detail/control_command__functions.h"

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
// Member `chassis_twist`
// Member `arm_twist`
#include "geometry_msgs/msg/detail/twist__functions.h"

bool
engibot_interfaces__msg__ControlCommand__init(engibot_interfaces__msg__ControlCommand * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    engibot_interfaces__msg__ControlCommand__fini(msg);
    return false;
  }
  // manager_session
  // sequence
  // authorization_generation
  // source
  if (!rosidl_runtime_c__String__init(&msg->source)) {
    engibot_interfaces__msg__ControlCommand__fini(msg);
    return false;
  }
  // swerve_mode
  // chassis_twist
  if (!geometry_msgs__msg__Twist__init(&msg->chassis_twist)) {
    engibot_interfaces__msg__ControlCommand__fini(msg);
    return false;
  }
  // gimbal_mode
  // gimbal_yaw_rate
  // arm_mode
  // arm_twist
  if (!geometry_msgs__msg__Twist__init(&msg->arm_twist)) {
    engibot_interfaces__msg__ControlCommand__fini(msg);
    return false;
  }
  // gantry_mode
  // gantry_vx
  // gantry_vy
  return true;
}

void
engibot_interfaces__msg__ControlCommand__fini(engibot_interfaces__msg__ControlCommand * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // manager_session
  // sequence
  // authorization_generation
  // source
  rosidl_runtime_c__String__fini(&msg->source);
  // swerve_mode
  // chassis_twist
  geometry_msgs__msg__Twist__fini(&msg->chassis_twist);
  // gimbal_mode
  // gimbal_yaw_rate
  // arm_mode
  // arm_twist
  geometry_msgs__msg__Twist__fini(&msg->arm_twist);
  // gantry_mode
  // gantry_vx
  // gantry_vy
}

bool
engibot_interfaces__msg__ControlCommand__are_equal(const engibot_interfaces__msg__ControlCommand * lhs, const engibot_interfaces__msg__ControlCommand * rhs)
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
  // manager_session
  if (lhs->manager_session != rhs->manager_session) {
    return false;
  }
  // sequence
  if (lhs->sequence != rhs->sequence) {
    return false;
  }
  // authorization_generation
  if (lhs->authorization_generation != rhs->authorization_generation) {
    return false;
  }
  // source
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->source), &(rhs->source)))
  {
    return false;
  }
  // swerve_mode
  if (lhs->swerve_mode != rhs->swerve_mode) {
    return false;
  }
  // chassis_twist
  if (!geometry_msgs__msg__Twist__are_equal(
      &(lhs->chassis_twist), &(rhs->chassis_twist)))
  {
    return false;
  }
  // gimbal_mode
  if (lhs->gimbal_mode != rhs->gimbal_mode) {
    return false;
  }
  // gimbal_yaw_rate
  if (lhs->gimbal_yaw_rate != rhs->gimbal_yaw_rate) {
    return false;
  }
  // arm_mode
  if (lhs->arm_mode != rhs->arm_mode) {
    return false;
  }
  // arm_twist
  if (!geometry_msgs__msg__Twist__are_equal(
      &(lhs->arm_twist), &(rhs->arm_twist)))
  {
    return false;
  }
  // gantry_mode
  if (lhs->gantry_mode != rhs->gantry_mode) {
    return false;
  }
  // gantry_vx
  if (lhs->gantry_vx != rhs->gantry_vx) {
    return false;
  }
  // gantry_vy
  if (lhs->gantry_vy != rhs->gantry_vy) {
    return false;
  }
  return true;
}

bool
engibot_interfaces__msg__ControlCommand__copy(
  const engibot_interfaces__msg__ControlCommand * input,
  engibot_interfaces__msg__ControlCommand * output)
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
  // manager_session
  output->manager_session = input->manager_session;
  // sequence
  output->sequence = input->sequence;
  // authorization_generation
  output->authorization_generation = input->authorization_generation;
  // source
  if (!rosidl_runtime_c__String__copy(
      &(input->source), &(output->source)))
  {
    return false;
  }
  // swerve_mode
  output->swerve_mode = input->swerve_mode;
  // chassis_twist
  if (!geometry_msgs__msg__Twist__copy(
      &(input->chassis_twist), &(output->chassis_twist)))
  {
    return false;
  }
  // gimbal_mode
  output->gimbal_mode = input->gimbal_mode;
  // gimbal_yaw_rate
  output->gimbal_yaw_rate = input->gimbal_yaw_rate;
  // arm_mode
  output->arm_mode = input->arm_mode;
  // arm_twist
  if (!geometry_msgs__msg__Twist__copy(
      &(input->arm_twist), &(output->arm_twist)))
  {
    return false;
  }
  // gantry_mode
  output->gantry_mode = input->gantry_mode;
  // gantry_vx
  output->gantry_vx = input->gantry_vx;
  // gantry_vy
  output->gantry_vy = input->gantry_vy;
  return true;
}

engibot_interfaces__msg__ControlCommand *
engibot_interfaces__msg__ControlCommand__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__ControlCommand * msg = (engibot_interfaces__msg__ControlCommand *)allocator.allocate(sizeof(engibot_interfaces__msg__ControlCommand), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(engibot_interfaces__msg__ControlCommand));
  bool success = engibot_interfaces__msg__ControlCommand__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
engibot_interfaces__msg__ControlCommand__destroy(engibot_interfaces__msg__ControlCommand * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    engibot_interfaces__msg__ControlCommand__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
engibot_interfaces__msg__ControlCommand__Sequence__init(engibot_interfaces__msg__ControlCommand__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__ControlCommand * data = NULL;

  if (size) {
    data = (engibot_interfaces__msg__ControlCommand *)allocator.zero_allocate(size, sizeof(engibot_interfaces__msg__ControlCommand), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = engibot_interfaces__msg__ControlCommand__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        engibot_interfaces__msg__ControlCommand__fini(&data[i - 1]);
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
engibot_interfaces__msg__ControlCommand__Sequence__fini(engibot_interfaces__msg__ControlCommand__Sequence * array)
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
      engibot_interfaces__msg__ControlCommand__fini(&array->data[i]);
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

engibot_interfaces__msg__ControlCommand__Sequence *
engibot_interfaces__msg__ControlCommand__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  engibot_interfaces__msg__ControlCommand__Sequence * array = (engibot_interfaces__msg__ControlCommand__Sequence *)allocator.allocate(sizeof(engibot_interfaces__msg__ControlCommand__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = engibot_interfaces__msg__ControlCommand__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
engibot_interfaces__msg__ControlCommand__Sequence__destroy(engibot_interfaces__msg__ControlCommand__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    engibot_interfaces__msg__ControlCommand__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
engibot_interfaces__msg__ControlCommand__Sequence__are_equal(const engibot_interfaces__msg__ControlCommand__Sequence * lhs, const engibot_interfaces__msg__ControlCommand__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!engibot_interfaces__msg__ControlCommand__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
engibot_interfaces__msg__ControlCommand__Sequence__copy(
  const engibot_interfaces__msg__ControlCommand__Sequence * input,
  engibot_interfaces__msg__ControlCommand__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(engibot_interfaces__msg__ControlCommand);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    engibot_interfaces__msg__ControlCommand * data =
      (engibot_interfaces__msg__ControlCommand *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!engibot_interfaces__msg__ControlCommand__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          engibot_interfaces__msg__ControlCommand__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!engibot_interfaces__msg__ControlCommand__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
