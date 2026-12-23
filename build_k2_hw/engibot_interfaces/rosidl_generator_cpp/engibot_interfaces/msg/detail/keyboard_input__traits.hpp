// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from engibot_interfaces:msg/KeyboardInput.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__TRAITS_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "engibot_interfaces/msg/detail/keyboard_input__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace engibot_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const KeyboardInput & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: is_online
  {
    out << "is_online: ";
    rosidl_generator_traits::value_to_yaml(msg.is_online, out);
    out << ", ";
  }

  // member: enabled
  {
    out << "enabled: ";
    rosidl_generator_traits::value_to_yaml(msg.enabled, out);
    out << ", ";
  }

  // member: sa
  {
    out << "sa: ";
    rosidl_generator_traits::value_to_yaml(msg.sa, out);
    out << ", ";
  }

  // member: sc
  {
    out << "sc: ";
    rosidl_generator_traits::value_to_yaml(msg.sc, out);
    out << ", ";
  }

  // member: rocker_r
  {
    out << "rocker_r: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_r, out);
    out << ", ";
  }

  // member: rocker_r1
  {
    out << "rocker_r1: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_r1, out);
    out << ", ";
  }

  // member: rocker_l
  {
    out << "rocker_l: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_l, out);
    out << ", ";
  }

  // member: rocker_l1
  {
    out << "rocker_l1: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_l1, out);
    out << ", ";
  }

  // member: operation_seq
  {
    out << "operation_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.operation_seq, out);
    out << ", ";
  }

  // member: disable_seq
  {
    out << "disable_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.disable_seq, out);
    out << ", ";
  }

  // member: enable_seq
  {
    out << "enable_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.enable_seq, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const KeyboardInput & msg,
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

  // member: is_online
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "is_online: ";
    rosidl_generator_traits::value_to_yaml(msg.is_online, out);
    out << "\n";
  }

  // member: enabled
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "enabled: ";
    rosidl_generator_traits::value_to_yaml(msg.enabled, out);
    out << "\n";
  }

  // member: sa
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sa: ";
    rosidl_generator_traits::value_to_yaml(msg.sa, out);
    out << "\n";
  }

  // member: sc
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sc: ";
    rosidl_generator_traits::value_to_yaml(msg.sc, out);
    out << "\n";
  }

  // member: rocker_r
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rocker_r: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_r, out);
    out << "\n";
  }

  // member: rocker_r1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rocker_r1: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_r1, out);
    out << "\n";
  }

  // member: rocker_l
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rocker_l: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_l, out);
    out << "\n";
  }

  // member: rocker_l1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rocker_l1: ";
    rosidl_generator_traits::value_to_yaml(msg.rocker_l1, out);
    out << "\n";
  }

  // member: operation_seq
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "operation_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.operation_seq, out);
    out << "\n";
  }

  // member: disable_seq
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "disable_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.disable_seq, out);
    out << "\n";
  }

  // member: enable_seq
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "enable_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.enable_seq, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const KeyboardInput & msg, bool use_flow_style = false)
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
  const engibot_interfaces::msg::KeyboardInput & msg,
  std::ostream & out, size_t indentation = 0)
{
  engibot_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use engibot_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const engibot_interfaces::msg::KeyboardInput & msg)
{
  return engibot_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<engibot_interfaces::msg::KeyboardInput>()
{
  return "engibot_interfaces::msg::KeyboardInput";
}

template<>
inline const char * name<engibot_interfaces::msg::KeyboardInput>()
{
  return "engibot_interfaces/msg/KeyboardInput";
}

template<>
struct has_fixed_size<engibot_interfaces::msg::KeyboardInput>
  : std::integral_constant<bool, has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<engibot_interfaces::msg::KeyboardInput>
  : std::integral_constant<bool, has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<engibot_interfaces::msg::KeyboardInput>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__KEYBOARD_INPUT__TRAITS_HPP_
