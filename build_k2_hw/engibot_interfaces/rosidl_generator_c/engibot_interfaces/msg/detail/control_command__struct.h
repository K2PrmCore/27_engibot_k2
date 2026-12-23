// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from engibot_interfaces:msg/ControlCommand.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__STRUCT_H_
#define ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'MODE_DISABLED'.
/**
  * 共享机构模式常量；各机构只接受自身允许的模式集合。
 */
enum
{
  engibot_interfaces__msg__ControlCommand__MODE_DISABLED = 0
};

/// Constant 'MODE_HOLD'.
enum
{
  engibot_interfaces__msg__ControlCommand__MODE_HOLD = 1
};

/// Constant 'MODE_VELOCITY'.
enum
{
  engibot_interfaces__msg__ControlCommand__MODE_VELOCITY = 2
};

/// Constant 'MODE_GRAVITY'.
enum
{
  engibot_interfaces__msg__ControlCommand__MODE_GRAVITY = 3
};

/// Constant 'MODE_TELEOP'.
enum
{
  engibot_interfaces__msg__ControlCommand__MODE_TELEOP = 4
};

/// Constant 'MODE_JOINT_FOLLOW'.
enum
{
  engibot_interfaces__msg__ControlCommand__MODE_JOINT_FOLLOW = 5
};

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'source'
#include "rosidl_runtime_c/string.h"
// Member 'chassis_twist'
// Member 'arm_twist'
#include "geometry_msgs/msg/detail/twist__struct.h"

/// Struct defined in msg/ControlCommand in the package engibot_interfaces.
typedef struct engibot_interfaces__msg__ControlCommand
{
  std_msgs__msg__Header header;
  /// Manager 同拍发布的唯一原子控制命令：身份 + 授权代次 + 每机构显式模式/物理量。
  uint64_t manager_session;
  uint64_t sequence;
  uint64_t authorization_generation;
  rosidl_runtime_c__String source;
  /// Swerve：MODE_VELOCITY 时有效；车体系 dummy_link，m/s、rad/s。
  uint8_t swerve_mode;
  geometry_msgs__msg__Twist chassis_twist;
  /// Gimbal：MODE_HOLD 锁存实测 yaw；MODE_VELOCITY 使用 yaw_rate（rad/s）。
  uint8_t gimbal_mode;
  double gimbal_yaw_rate;
  /// Arm：MODE_HOLD/GRAVITY/TELEOP/JOINT_FOLLOW；base_link，m/s、rad/s。
  uint8_t arm_mode;
  geometry_msgs__msg__Twist arm_twist;
  /// Gantry：MODE_HOLD 锁存实测位置；MODE_VELOCITY 使用物理速度（对应龙门轴坐标/秒）。
  uint8_t gantry_mode;
  double gantry_vx;
  double gantry_vy;
} engibot_interfaces__msg__ControlCommand;

// Struct for a sequence of engibot_interfaces__msg__ControlCommand.
typedef struct engibot_interfaces__msg__ControlCommand__Sequence
{
  engibot_interfaces__msg__ControlCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} engibot_interfaces__msg__ControlCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__STRUCT_H_
