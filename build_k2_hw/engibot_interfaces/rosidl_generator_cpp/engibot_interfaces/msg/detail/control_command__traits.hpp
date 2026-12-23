// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from engibot_interfaces:msg/ControlCommand.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__TRAITS_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "engibot_interfaces/msg/detail/control_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'chassis_twist'
// Member 'arm_twist'
#include "geometry_msgs/msg/detail/twist__traits.hpp"

namespace engibot_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const ControlCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: manager_session
  {
    out << "manager_session: ";
    rosidl_generator_traits::value_to_yaml(msg.manager_session, out);
    out << ", ";
  }

  // member: sequence
  {
    out << "sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.sequence, out);
    out << ", ";
  }

  // member: authorization_generation
  {
    out << "authorization_generation: ";
    rosidl_generator_traits::value_to_yaml(msg.authorization_generation, out);
    out << ", ";
  }

  // member: source
  {
    out << "source: ";
    rosidl_generator_traits::value_to_yaml(msg.source, out);
    out << ", ";
  }

  // member: swerve_mode
  {
    out << "swerve_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.swerve_mode, out);
    out << ", ";
  }

  // member: chassis_twist
  {
    out << "chassis_twist: ";
    to_flow_style_yaml(msg.chassis_twist, out);
    out << ", ";
  }

  // member: gimbal_mode
  {
    out << "gimbal_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_mode, out);
    out << ", ";
  }

  // member: gimbal_yaw_rate
  {
    out << "gimbal_yaw_rate: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_yaw_rate, out);
    out << ", ";
  }

  // member: arm_mode
  {
    out << "arm_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_mode, out);
    out << ", ";
  }

  // member: arm_twist
  {
    out << "arm_twist: ";
    to_flow_style_yaml(msg.arm_twist, out);
    out << ", ";
  }

  // member: gantry_mode
  {
    out << "gantry_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_mode, out);
    out << ", ";
  }

  // member: gantry_vx
  {
    out << "gantry_vx: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vx, out);
    out << ", ";
  }

  // member: gantry_vy
  {
    out << "gantry_vy: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vy, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ControlCommand & msg,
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

  // member: manager_session
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "manager_session: ";
    rosidl_generator_traits::value_to_yaml(msg.manager_session, out);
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

  // member: authorization_generation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "authorization_generation: ";
    rosidl_generator_traits::value_to_yaml(msg.authorization_generation, out);
    out << "\n";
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

  // member: swerve_mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "swerve_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.swerve_mode, out);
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

  // member: gimbal_mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gimbal_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.gimbal_mode, out);
    out << "\n";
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

  // member: arm_mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "arm_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.arm_mode, out);
    out << "\n";
  }

  // member: arm_twist
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "arm_twist:\n";
    to_block_style_yaml(msg.arm_twist, out, indentation + 2);
  }

  // member: gantry_mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gantry_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_mode, out);
    out << "\n";
  }

  // member: gantry_vx
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gantry_vx: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vx, out);
    out << "\n";
  }

  // member: gantry_vy
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gantry_vy: ";
    rosidl_generator_traits::value_to_yaml(msg.gantry_vy, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ControlCommand & msg, bool use_flow_style = false)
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

}  // namespace engibot_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use engibot_interfaces::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const engibot_interfaces::msg::ControlCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  engibot_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use engibot_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const engibot_interfaces::msg::ControlCommand & msg)
{
  return engibot_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<engibot_interfaces::msg::ControlCommand>()
{
  return "engibot_interfaces::msg::ControlCommand";
}

template<>
inline const char * name<engibot_interfaces::msg::ControlCommand>()
{
  return "engibot_interfaces/msg/ControlCommand";
}

template<>
struct has_fixed_size<engibot_interfaces::msg::ControlCommand>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<engibot_interfaces::msg::ControlCommand>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<engibot_interfaces::msg::ControlCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__CONTROL_COMMAND__TRAITS_HPP_
