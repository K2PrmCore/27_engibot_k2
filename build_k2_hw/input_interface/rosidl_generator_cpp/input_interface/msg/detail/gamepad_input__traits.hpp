// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from input_interface:msg/GamepadInput.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__TRAITS_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "input_interface/msg/detail/gamepad_input__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace input_interface
{

namespace msg
{

inline void to_flow_style_yaml(
  const GamepadInput & msg,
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

  // member: receiver_session
  {
    out << "receiver_session: ";
    rosidl_generator_traits::value_to_yaml(msg.receiver_session, out);
    out << ", ";
  }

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

  // member: disable_seq
  {
    out << "disable_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.disable_seq, out);
    out << ", ";
  }

  // member: buttons
  {
    out << "buttons: ";
    rosidl_generator_traits::value_to_yaml(msg.buttons, out);
    out << ", ";
  }

  // member: left_trigger
  {
    out << "left_trigger: ";
    rosidl_generator_traits::value_to_yaml(msg.left_trigger, out);
    out << ", ";
  }

  // member: right_trigger
  {
    out << "right_trigger: ";
    rosidl_generator_traits::value_to_yaml(msg.right_trigger, out);
    out << ", ";
  }

  // member: left_stick_x
  {
    out << "left_stick_x: ";
    rosidl_generator_traits::value_to_yaml(msg.left_stick_x, out);
    out << ", ";
  }

  // member: left_stick_y
  {
    out << "left_stick_y: ";
    rosidl_generator_traits::value_to_yaml(msg.left_stick_y, out);
    out << ", ";
  }

  // member: right_stick_x
  {
    out << "right_stick_x: ";
    rosidl_generator_traits::value_to_yaml(msg.right_stick_x, out);
    out << ", ";
  }

  // member: right_stick_y
  {
    out << "right_stick_y: ";
    rosidl_generator_traits::value_to_yaml(msg.right_stick_y, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const GamepadInput & msg,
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

  // member: receiver_session
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "receiver_session: ";
    rosidl_generator_traits::value_to_yaml(msg.receiver_session, out);
    out << "\n";
  }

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

  // member: disable_seq
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "disable_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.disable_seq, out);
    out << "\n";
  }

  // member: buttons
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "buttons: ";
    rosidl_generator_traits::value_to_yaml(msg.buttons, out);
    out << "\n";
  }

  // member: left_trigger
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_trigger: ";
    rosidl_generator_traits::value_to_yaml(msg.left_trigger, out);
    out << "\n";
  }

  // member: right_trigger
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_trigger: ";
    rosidl_generator_traits::value_to_yaml(msg.right_trigger, out);
    out << "\n";
  }

  // member: left_stick_x
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_stick_x: ";
    rosidl_generator_traits::value_to_yaml(msg.left_stick_x, out);
    out << "\n";
  }

  // member: left_stick_y
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_stick_y: ";
    rosidl_generator_traits::value_to_yaml(msg.left_stick_y, out);
    out << "\n";
  }

  // member: right_stick_x
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_stick_x: ";
    rosidl_generator_traits::value_to_yaml(msg.right_stick_x, out);
    out << "\n";
  }

  // member: right_stick_y
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_stick_y: ";
    rosidl_generator_traits::value_to_yaml(msg.right_stick_y, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const GamepadInput & msg, bool use_flow_style = false)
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
  const input_interface::msg::GamepadInput & msg,
  std::ostream & out, size_t indentation = 0)
{
  input_interface::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use input_interface::msg::to_yaml() instead")]]
inline std::string to_yaml(const input_interface::msg::GamepadInput & msg)
{
  return input_interface::msg::to_yaml(msg);
}

template<>
inline const char * data_type<input_interface::msg::GamepadInput>()
{
  return "input_interface::msg::GamepadInput";
}

template<>
inline const char * name<input_interface::msg::GamepadInput>()
{
  return "input_interface/msg/GamepadInput";
}

template<>
struct has_fixed_size<input_interface::msg::GamepadInput>
  : std::integral_constant<bool, has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<input_interface::msg::GamepadInput>
  : std::integral_constant<bool, has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<input_interface::msg::GamepadInput>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__TRAITS_HPP_
