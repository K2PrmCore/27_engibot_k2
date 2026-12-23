// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from input_interface:msg/GamepadInput.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__BUILDER_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "input_interface/msg/detail/gamepad_input__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace input_interface
{

namespace msg
{

namespace builder
{

class Init_GamepadInput_right_stick_y
{
public:
  explicit Init_GamepadInput_right_stick_y(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  ::input_interface::msg::GamepadInput right_stick_y(::input_interface::msg::GamepadInput::_right_stick_y_type arg)
  {
    msg_.right_stick_y = std::move(arg);
    return std::move(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_right_stick_x
{
public:
  explicit Init_GamepadInput_right_stick_x(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_right_stick_y right_stick_x(::input_interface::msg::GamepadInput::_right_stick_x_type arg)
  {
    msg_.right_stick_x = std::move(arg);
    return Init_GamepadInput_right_stick_y(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_left_stick_y
{
public:
  explicit Init_GamepadInput_left_stick_y(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_right_stick_x left_stick_y(::input_interface::msg::GamepadInput::_left_stick_y_type arg)
  {
    msg_.left_stick_y = std::move(arg);
    return Init_GamepadInput_right_stick_x(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_left_stick_x
{
public:
  explicit Init_GamepadInput_left_stick_x(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_left_stick_y left_stick_x(::input_interface::msg::GamepadInput::_left_stick_x_type arg)
  {
    msg_.left_stick_x = std::move(arg);
    return Init_GamepadInput_left_stick_y(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_right_trigger
{
public:
  explicit Init_GamepadInput_right_trigger(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_left_stick_x right_trigger(::input_interface::msg::GamepadInput::_right_trigger_type arg)
  {
    msg_.right_trigger = std::move(arg);
    return Init_GamepadInput_left_stick_x(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_left_trigger
{
public:
  explicit Init_GamepadInput_left_trigger(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_right_trigger left_trigger(::input_interface::msg::GamepadInput::_left_trigger_type arg)
  {
    msg_.left_trigger = std::move(arg);
    return Init_GamepadInput_right_trigger(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_buttons
{
public:
  explicit Init_GamepadInput_buttons(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_left_trigger buttons(::input_interface::msg::GamepadInput::_buttons_type arg)
  {
    msg_.buttons = std::move(arg);
    return Init_GamepadInput_left_trigger(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_disable_seq
{
public:
  explicit Init_GamepadInput_disable_seq(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_buttons disable_seq(::input_interface::msg::GamepadInput::_disable_seq_type arg)
  {
    msg_.disable_seq = std::move(arg);
    return Init_GamepadInput_buttons(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_sequence
{
public:
  explicit Init_GamepadInput_sequence(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_disable_seq sequence(::input_interface::msg::GamepadInput::_sequence_type arg)
  {
    msg_.sequence = std::move(arg);
    return Init_GamepadInput_disable_seq(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_session
{
public:
  explicit Init_GamepadInput_session(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_sequence session(::input_interface::msg::GamepadInput::_session_type arg)
  {
    msg_.session = std::move(arg);
    return Init_GamepadInput_sequence(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_receiver_session
{
public:
  explicit Init_GamepadInput_receiver_session(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_session receiver_session(::input_interface::msg::GamepadInput::_receiver_session_type arg)
  {
    msg_.receiver_session = std::move(arg);
    return Init_GamepadInput_session(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_is_online
{
public:
  explicit Init_GamepadInput_is_online(::input_interface::msg::GamepadInput & msg)
  : msg_(msg)
  {}
  Init_GamepadInput_receiver_session is_online(::input_interface::msg::GamepadInput::_is_online_type arg)
  {
    msg_.is_online = std::move(arg);
    return Init_GamepadInput_receiver_session(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

class Init_GamepadInput_header
{
public:
  Init_GamepadInput_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_GamepadInput_is_online header(::input_interface::msg::GamepadInput::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_GamepadInput_is_online(msg_);
  }

private:
  ::input_interface::msg::GamepadInput msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::input_interface::msg::GamepadInput>()
{
  return input_interface::msg::builder::Init_GamepadInput_header();
}

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__BUILDER_HPP_
