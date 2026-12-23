// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from input_interface:msg/OperatorCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__STRUCT_H_
#define INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'ARM_LOCK'.
/**
  * Operator intent codes. The C++ values are maintained once in
  * input_interface/command_constants.hpp and checked against these
  * message constants at compile time.
  * OperatorCommand arm_mode is operator intent, not an arm execution mode. The
  * upper arm controller maps arm_manual_control and arm_mode to the shared robot
  * chain execution_mode:
  *   arm_manual_control=false -> execution mode 3 (Hold)，与手动锁姿共用
  *   ARM_LOCK=0 with arm_manual_control=true -> execution mode 3 (manual lock)
  *   ARM_GRAVITY=1 with arm_manual_control=true -> execution mode 1 (gravity)
  *   ARM_TELEOP=2 with arm_manual_control=true -> execution mode 2 (tracking)
  * arm_epoch=0 means no executable upper reference for the arm. The upper arm
  * controller clears its chain reference slots to NaN and sends no new
  * execution_mode; execution mode 0 (release) is only an explicit encoding in
  * the shared reference constants, not a frame guaranteed to be sent. Under a
  * valid authorization, a missing or expired upper reference follows the lower
  * arm state machine; lower motor revocation comes only from /robot/enable.
 */
enum
{
  input_interface__msg__OperatorCommand__ARM_LOCK = 0
};

/// Constant 'ARM_GRAVITY'.
enum
{
  input_interface__msg__OperatorCommand__ARM_GRAVITY = 1
};

/// Constant 'ARM_TELEOP'.
enum
{
  input_interface__msg__OperatorCommand__ARM_TELEOP = 2
};

/// Constant 'ARM_JOINT_FOLLOW'.
/**
  * 绝对关节跟随同样使用下层 Tracking=2，关节数据独立来自 JointState。
 */
enum
{
  input_interface__msg__OperatorCommand__ARM_JOINT_FOLLOW = 3
};

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'source'
#include "rosidl_runtime_c/string.h"
// Member 'chassis_twist'
// Member 'arm_twist'
#include "geometry_msgs/msg/detail/twist_stamped__struct.h"

/// Struct defined in msg/OperatorCommand in the package input_interface.
/**
  * header.frame_id is engibot_manager/<manager session>.
 */
typedef struct input_interface__msg__OperatorCommand
{
  std_msgs__msg__Header header;
  rosidl_runtime_c__String source;
  /// Channel epochs identify which Manager authorization generation each channel
  /// belongs to. Zero means no executable reference or authorization for that
  /// channel. Arm 清空参考槽，Gimbal 连续发零帧，Swerve 退出时发一次零帧。
  /// 电机授权独立读取 /robot/enable。
  /// ET08 right-stick ratios for Gantry are dimensionless in [-1, 1] with the
  /// original ET08 normalization/deadband: right_stick.y -> gantry_vx_ratio,
  /// right_stick.x -> gantry_vy_ratio, positive sign like the arm mapping. The
  /// left stick is not mapped to Gantry. No physical velocity limit or unit is
  /// defined here: the upper Gantry controller multiplies each ratio by that axis'
  /// physical velocity limit. With a valid nonzero gantry_epoch and
  /// gantry_manual_control=false the Gantry resolver selects Lock (position hold);
  /// with gantry_manual_control=true it selects Velocity. gantry_epoch=0 disables
  /// the channel.
  /// Validation contract: ratios are finite in [-1, 1]; arm_manual_control and
  /// gantry_manual_control are mutually exclusive; non-manual Gantry ratios must
  /// be zero and non-manual arm twist must be zero.
  bool swerve_manual_control;
  bool gimbal_manual_control;
  bool arm_manual_control;
  bool gantry_manual_control;
  uint8_t arm_mode;
  /// dummy_link 车体系，vx、vy 单位 m/s，wz 单位 rad/s。
  geometry_msgs__msg__TwistStamped chassis_twist;
  geometry_msgs__msg__TwistStamped arm_twist;
  double gimbal_yaw_rate;
  double gantry_vx_ratio;
  double gantry_vy_ratio;
  uint64_t sequence;
  uint64_t swerve_epoch;
  uint64_t gimbal_epoch;
  uint64_t arm_epoch;
  uint64_t gantry_epoch;
} input_interface__msg__OperatorCommand;

// Struct for a sequence of input_interface__msg__OperatorCommand.
typedef struct input_interface__msg__OperatorCommand__Sequence
{
  input_interface__msg__OperatorCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} input_interface__msg__OperatorCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__STRUCT_H_
