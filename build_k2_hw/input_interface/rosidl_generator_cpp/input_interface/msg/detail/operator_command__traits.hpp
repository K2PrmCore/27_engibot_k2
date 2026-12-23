// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from input_interface:msg/OperatorCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__TRAITS_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "input_interface/msg/detail/operator_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'chassis_twist'
// Member 'arm_twist'
#include "geometry_msgs/msg/detail/twist_stamped__traits.hpp"

namespace input_interface
{

namespace msg
{

inline void to_flow_style_yaml(
  const OperatorCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: source
  {
    out << "source: ";
    rosidl_generator_traits::value_to_yaml(msg.source, out);
    out << ", ";
  }

  // member: swerve_manual_control
  {
    out << "swerve_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.swerve_manual_control, out);
    out << ", ";
  }

  // member: gimbal_manual_control
  {
    out << "gimbal_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_manual_control, out);
    out << ", ";
  }

  // member: arm_manual_control
  {
    out << "arm_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_manual_control, out);
    out << ", ";
  }

  // member: gantry_manual_control
  {
    out << "gantry_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_manual_control, out);
    out << ", ";
  }

  // member: arm_mode
  {
    out << "arm_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_mode, out);
    out << ", ";
  }

  // member: chassis_twist
  {
    out << "chassis_twist: ";
    to_flow_style_yaml(msg.chassis_twist, out);
    out << ", ";
  }

  // member: arm_twist
  {
    out << "arm_twist: ";
    to_flow_style_yaml(msg.arm_twist, out);
    out << ", ";
  }

  // member: gimbal_yaw_rate
  {
    out << "gimbal_yaw_rate: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_yaw_rate, out);
    out << ", ";
  }

  // member: gantry_vx_ratio
  {
    out << "gantry_vx_ratio: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vx_ratio, out);
    out << ", ";
  }

  // member: gantry_vy_ratio
  {
    out << "gantry_vy_ratio: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vy_ratio, out);
    out << ", ";
  }

  // member: sequence
  {
    out << "sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.sequence, out);
    out << ", ";
  }

  // member: swerve_epoch
  {
    out << "swerve_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.swerve_epoch, out);
    out << ", ";
  }

  // member: gimbal_epoch
  {
    out << "gimbal_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_epoch, out);
    out << ", ";
  }

  // member: arm_epoch
  {
    out << "arm_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_epoch, out);
    out << ", ";
  }

  // member: gantry_epoch
  {
    out << "gantry_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_epoch, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const OperatorCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: source
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "source: ";
    rosidl_generator_traits::value_to_yaml(msg.source, out);
    out << "\n";
  }

  // member: swerve_manual_control
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "swerve_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.swerve_manual_control, out);
    out << "\n";
  }

  // member: gimbal_manual_control
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gimbal_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_manual_control, out);
    out << "\n";
  }

  // member: arm_manual_control
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "arm_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_manual_control, out);
    out << "\n";
  }

  // member: gantry_manual_control
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gantry_manual_control: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_manual_control, out);
    out << "\n";
  }

  // member: arm_mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "arm_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_mode, out);
    out << "\n";
  }

  // member: chassis_twist
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "chassis_twist:\n";
    to_block_style_yaml(msg.chassis_twist, out, indentation + 2);
  }

  // member: arm_twist
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "arm_twist:\n";
    to_block_style_yaml(msg.arm_twist, out, indentation + 2);
  }

  // member: gimbal_yaw_rate
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gimbal_yaw_rate: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_yaw_rate, out);
    out << "\n";
  }

  // member: gantry_vx_ratio
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gantry_vx_ratio: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vx_ratio, out);
    out << "\n";
  }

  // member: gantry_vy_ratio
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gantry_vy_ratio: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vy_ratio, out);
    out << "\n";
  }

  // member: sequence
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.sequence, out);
    out << "\n";
  }

  // member: swerve_epoch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "swerve_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.swerve_epoch, out);
    out << "\n";
  }

  // member: gimbal_epoch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gimbal_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_epoch, out);
    out << "\n";
  }

  // member: arm_epoch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "arm_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_epoch, out);
    out << "\n";
  }

  // member: gantry_epoch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gantry_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_epoch, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const OperatorCommand & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace input_interface

namespace rosidl_generator_traits
{

[[deprecated("use input_interface::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const input_interface::msg::OperatorCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  input_interface::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use input_interface::msg::to_yaml() instead")]]
inline std::string to_yaml(const input_interface::msg::OperatorCommand & msg)
{
  return input_interface::msg::to_yaml(msg);
}

template<>
inline const char * data_type<input_interface::msg::OperatorCommand>()
{
  return "input_interface::msg::OperatorCommand";
}

template<>
inline const char * name<input_interface::msg::OperatorCommand>()
{
  return "input_interface/msg/OperatorCommand";
}

template<>
struct has_fixed_size<input_interface::msg::OperatorCommand>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<input_interface::msg::OperatorCommand>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<input_interface::msg::OperatorCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // INPUT_INTERFACE__MSG__DETAIL__OPERATOR_COMMAND__TRAITS_HPP_
