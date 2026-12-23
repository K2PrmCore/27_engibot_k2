// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from engibot_interfaces:msg/InputState.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__TRAITS_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "engibot_interfaces/msg/detail/input_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace engibot_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const InputState & msg,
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

  // member: is_online
  {
    out << "is_online: ";
    rosidl_generator_traits::value_to_yaml(msg.is_online, out);
    out << ", ";
  }

  // member: stream_session
  {
    out << "stream_session: ";
    rosidl_generator_traits::value_to_yaml(msg.stream_session, out);
    out << ", ";
  }

  // member: packet_sequence
  {
    out << "packet_sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.packet_sequence, out);
    out << ", ";
  }

  // member: disconnect_seq
  {
    out << "disconnect_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.disconnect_seq, out);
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
    out << ", ";
  }

  // member: sa
  {
    out << "sa: ";
    rosidl_generator_traits::value_to_yaml(msg.sa, out);
    out << ", ";
  }

  // member: sb
  {
    out << "sb: ";
    rosidl_generator_traits::value_to_yaml(msg.sb, out);
    out << ", ";
  }

  // member: sc
  {
    out << "sc: ";
    rosidl_generator_traits::value_to_yaml(msg.sc, out);
    out << ", ";
  }

  // member: sd
  {
    out << "sd: ";
    rosidl_generator_traits::value_to_yaml(msg.sd, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const InputState & msg,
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

  // member: is_online
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "is_online: ";
    rosidl_generator_traits::value_to_yaml(msg.is_online, out);
    out << "\n";
  }

  // member: stream_session
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stream_session: ";
    rosidl_generator_traits::value_to_yaml(msg.stream_session, out);
    out << "\n";
  }

  // member: packet_sequence
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "packet_sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.packet_sequence, out);
    out << "\n";
  }

  // member: disconnect_seq
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "disconnect_seq: ";
    rosidl_generator_traits::value_to_yaml(msg.disconnect_seq, out);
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

  // member: sa
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sa: ";
    rosidl_generator_traits::value_to_yaml(msg.sa, out);
    out << "\n";
  }

  // member: sb
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sb: ";
    rosidl_generator_traits::value_to_yaml(msg.sb, out);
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

  // member: sd
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sd: ";
    rosidl_generator_traits::value_to_yaml(msg.sd, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const InputState & msg, bool use_flow_style = false)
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
  const engibot_interfaces::msg::InputState & msg,
  std::ostream & out, size_t indentation = 0)
{
  engibot_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use engibot_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const engibot_interfaces::msg::InputState & msg)
{
  return engibot_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<engibot_interfaces::msg::InputState>()
{
  return "engibot_interfaces::msg::InputState";
}

template<>
inline const char * name<engibot_interfaces::msg::InputState>()
{
  return "engibot_interfaces/msg/InputState";
}

template<>
struct has_fixed_size<engibot_interfaces::msg::InputState>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<engibot_interfaces::msg::InputState>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<engibot_interfaces::msg::InputState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__TRAITS_HPP_
