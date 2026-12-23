// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from input_interface:msg/EnableCommand.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__TRAITS_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "input_interface/msg/detail/enable_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace input_interface
{

namespace msg
{

inline void to_flow_style_yaml(
  const EnableCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: session
  {
    out << "session: ";
    rosidl_generator_traits::value_to_yaml(msg.session, out);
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
  const EnableCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: session
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "session: ";
    rosidl_generator_traits::value_to_yaml(msg.session, out);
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

inline std::string to_yaml(const EnableCommand & msg, bool use_flow_style = false)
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
  const input_interface::msg::EnableCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  input_interface::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use input_interface::msg::to_yaml() instead")]]
inline std::string to_yaml(const input_interface::msg::EnableCommand & msg)
{
  return input_interface::msg::to_yaml(msg);
}

template<>
inline const char * data_type<input_interface::msg::EnableCommand>()
{
  return "input_interface::msg::EnableCommand";
}

template<>
inline const char * name<input_interface::msg::EnableCommand>()
{
  return "input_interface/msg/EnableCommand";
}

template<>
struct has_fixed_size<input_interface::msg::EnableCommand>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<input_interface::msg::EnableCommand>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<input_interface::msg::EnableCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // INPUT_INTERFACE__MSG__DETAIL__ENABLE_COMMAND__TRAITS_HPP_
