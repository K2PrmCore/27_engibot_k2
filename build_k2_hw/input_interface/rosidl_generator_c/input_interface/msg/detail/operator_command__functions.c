// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from input_interface:msg/OperatorCommand.idl
// generated code does not contain a copyright notice
#include "input_interface/msg/detail/operator_command__functions.h"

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
#include "geometry_msgs/msg/detail/twist_stamped__functions.h"

bool
input_interface__msg__OperatorCommand__init(input_interface__msg__OperatorCommand * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    input_interface__msg__OperatorCommand__fini(msg);
    return false;
  }
  // source
  if (!rosidl_runtime_c__String__init(&msg->source)) {
    input_interface__msg__OperatorCommand__fini(msg);
    return false;
  }
  // swerve_manual_control
  // gimbal_manual_control
  // arm_manual_control
  // gantry_manual_control
  // arm_mode
  // chassis_twist
  if (!geometry_msgs__msg__TwistStamped__init(&msg->chassis_twist)) {
    input_interface__msg__OperatorCommand__fini(msg);
    return false;
  }
  // arm_twist
  if (!geometry_msgs__msg__TwistStamped__init(&msg->arm_twist)) {
    input_interface__msg__OperatorCommand__fini(msg);
    return false;
  }
  // gimbal_yaw_rate
  // gantry_vx_ratio
  // gantry_vy_ratio
  // sequence
  // swerve_epoch
  // gimbal_epoch
  // arm_epoch
  // gantry_epoch
  return true;
}

void
input_interface__msg__OperatorCommand__fini(input_interface__msg__OperatorCommand * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // source
  rosidl_runtime_c__String__fini(&msg->source);
  // swerve_manual_control
  // gimbal_manual_control
  // arm_manual_control
  // gantry_manual_control
  // arm_mode
  // chassis_twist
  geometry_msgs__msg__TwistStamped__fini(&msg->chassis_twist);
  // arm_twist
  geometry_msgs__msg__TwistStamped__fini(&msg->arm_twist);
  // gimbal_yaw_rate
  // gantry_vx_ratio
  // gantry_vy_ratio
  // sequence
  // swerve_epoch
  // gimbal_epoch
  // arm_epoch
  // gantry_epoch
}

bool
input_interface__msg__OperatorCommand__are_equal(const input_interface__msg__OperatorCommand * lhs, const input_interface__msg__OperatorCommand * rhs)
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
  // swerve_manual_control
  if (lhs->swerve_manual_control != rhs->swerve_manual_control) {
    return false;
  }
  // gimbal_manual_control
  if (lhs->gimbal_manual_control != rhs->gimbal_manual_control) {
    return false;
  }
  // arm_manual_control
  if (lhs->arm_manual_control != rhs->arm_manual_control) {
    return false;
  }
  // gantry_manual_control
  if (lhs->gantry_manual_control != rhs->gantry_manual_control) {
    return false;
  }
  // arm_mode
  if (lhs->arm_mode != rhs->arm_mode) {
    return false;
  }
  // chassis_twist
  if (!geometry_msgs__msg__TwistStamped__are_equal(
      &(lhs->chassis_twist), &(rhs->chassis_twist)))
  {
    return false;
  }
  // arm_twist
  if (!geometry_msgs__msg__TwistStamped__are_equal(
      &(lhs->arm_twist), &(rhs->arm_twist)))
  {
    return false;
  }
  // gimbal_yaw_rate
  if (lhs->gimbal_yaw_rate != rhs->gimbal_yaw_rate) {
    return false;
  }
  // gantry_vx_ratio
  if (lhs->gantry_vx_ratio != rhs->gantry_vx_ratio) {
    return false;
  }
  // gantry_vy_ratio
  if (lhs->gantry_vy_ratio != rhs->gantry_vy_ratio) {
    return false;
  }
  // sequence
  if (lhs->sequence != rhs->sequence) {
    return false;
  }
  // swerve_epoch
  if (lhs->swerve_epoch != rhs->swerve_epoch) {
    return false;
  }
  // gimbal_epoch
  if (lhs->gimbal_epoch != rhs->gimbal_epoch) {
    return false;
  }
  // arm_epoch
  if (lhs->arm_epoch != rhs->arm_epoch) {
    return false;
  }
  // gantry_epoch
  if (lhs->gantry_epoch != rhs->gantry_epoch) {
    return false;
  }
  return true;
}

bool
input_interface__msg__OperatorCommand__copy(
  const input_interface__msg__OperatorCommand * input,
  input_interface__msg__OperatorCommand * output)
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
  // swerve_manual_control
  output->swerve_manual_control = input->swerve_manual_control;
  // gimbal_manual_control
  output->gimbal_manual_control = input->gimbal_manual_control;
  // arm_manual_control
  output->arm_manual_control = input->arm_manual_control;
  // gantry_manual_control
  output->gantry_manual_control = input->gantry_manual_control;
  // arm_mode
  output->arm_mode = input->arm_mode;
  // chassis_twist
  if (!geometry_msgs__msg__TwistStamped__copy(
      &(input->chassis_twist), &(output->chassis_twist)))
  {
    return false;
  }
  // arm_twist
  if (!geometry_msgs__msg__TwistStamped__copy(
      &(input->arm_twist), &(output->arm_twist)))
  {
    return false;
  }
  // gimbal_yaw_rate
  output->gimbal_yaw_rate = input->gimbal_yaw_rate;
  // gantry_vx_ratio
  output->gantry_vx_ratio = input->gantry_vx_ratio;
  // gantry_vy_ratio
  output->gantry_vy_ratio = input->gantry_vy_ratio;
  // sequence
  output->sequence = input->sequence;
  // swerve_epoch
  output->swerve_epoch = input->swerve_epoch;
  // gimbal_epoch
  output->gimbal_epoch = input->gimbal_epoch;
  // arm_epoch
  output->arm_epoch = input->arm_epoch;
  // gantry_epoch
  output->gantry_epoch = input->gantry_epoch;
  return true;
}

input_interface__msg__OperatorCommand *
input_interface__msg__OperatorCommand__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__OperatorCommand * msg = (input_interface__msg__OperatorCommand *)allocator.allocate(sizeof(input_interface__msg__OperatorCommand), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(input_interface__msg__OperatorCommand));
  bool success = input_interface__msg__OperatorCommand__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
input_interface__msg__OperatorCommand__destroy(input_interface__msg__OperatorCommand * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    input_interface__msg__OperatorCommand__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
input_interface__msg__OperatorCommand__Sequence__init(input_interface__msg__OperatorCommand__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__OperatorCommand * data = NULL;

  if (size) {
    data = (input_interface__msg__OperatorCommand *)allocator.zero_allocate(size, sizeof(input_interface__msg__OperatorCommand), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = input_interface__msg__OperatorCommand__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        input_interface__msg__OperatorCommand__fini(&data[i - 1]);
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
input_interface__msg__OperatorCommand__Sequence__fini(input_interface__msg__OperatorCommand__Sequence * array)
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
      input_interface__msg__OperatorCommand__fini(&array->data[i]);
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

input_interface__msg__OperatorCommand__Sequence *
input_interface__msg__OperatorCommand__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  input_interface__msg__OperatorCommand__Sequence * array = (input_interface__msg__OperatorCommand__Sequence *)allocator.allocate(sizeof(input_interface__msg__OperatorCommand__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = input_interface__msg__OperatorCommand__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
input_interface__msg__OperatorCommand__Sequence__destroy(input_interface__msg__OperatorCommand__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    input_interface__msg__OperatorCommand__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
input_interface__msg__OperatorCommand__Sequence__are_equal(const input_interface__msg__OperatorCommand__Sequence * lhs, const input_interface__msg__OperatorCommand__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!input_interface__msg__OperatorCommand__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
input_interface__msg__OperatorCommand__Sequence__copy(
  const input_interface__msg__OperatorCommand__Sequence * input,
  input_interface__msg__OperatorCommand__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(input_interface__msg__OperatorCommand);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    input_interface__msg__OperatorCommand * data =
      (input_interface__msg__OperatorCommand *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!input_interface__msg__OperatorCommand__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          input_interface__msg__OperatorCommand__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!input_interface__msg__OperatorCommand__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
