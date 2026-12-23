// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from engibot_interfaces:msg/InputState.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__BUILDER_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "engibot_interfaces/msg/detail/input_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace engibot_interfaces
{

namespace msg
{

namespace builder
{

class Init_InputState_sd
{
public:
  explicit Init_InputState_sd(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  ::engibot_interfaces::msg::InputState sd(::engibot_interfaces::msg::InputState::_sd_type arg)
  {
    msg_.sd = std::move(arg);
    return std::move(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_sc
{
public:
  explicit Init_InputState_sc(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_sd sc(::engibot_interfaces::msg::InputState::_sc_type arg)
  {
    msg_.sc = std::move(arg);
    return Init_InputState_sd(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_sb
{
public:
  explicit Init_InputState_sb(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_sc sb(::engibot_interfaces::msg::InputState::_sb_type arg)
  {
    msg_.sb = std::move(arg);
    return Init_InputState_sc(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_sa
{
public:
  explicit Init_InputState_sa(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_sb sa(::engibot_interfaces::msg::InputState::_sa_type arg)
  {
    msg_.sa = std::move(arg);
    return Init_InputState_sb(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_right_stick_y
{
public:
  explicit Init_InputState_right_stick_y(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_sa right_stick_y(::engibot_interfaces::msg::InputState::_right_stick_y_type arg)
  {
    msg_.right_stick_y = std::move(arg);
    return Init_InputState_sa(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_right_stick_x
{
public:
  explicit Init_InputState_right_stick_x(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_right_stick_y right_stick_x(::engibot_interfaces::msg::InputState::_right_stick_x_type arg)
  {
    msg_.right_stick_x = std::move(arg);
    return Init_InputState_right_stick_y(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_left_stick_y
{
public:
  explicit Init_InputState_left_stick_y(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_right_stick_x left_stick_y(::engibot_interfaces::msg::InputState::_left_stick_y_type arg)
  {
    msg_.left_stick_y = std::move(arg);
    return Init_InputState_right_stick_x(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_left_stick_x
{
public:
  explicit Init_InputState_left_stick_x(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_left_stick_y left_stick_x(::engibot_interfaces::msg::InputState::_left_stick_x_type arg)
  {
    msg_.left_stick_x = std::move(arg);
    return Init_InputState_left_stick_y(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_right_trigger
{
public:
  explicit Init_InputState_right_trigger(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_left_stick_x right_trigger(::engibot_interfaces::msg::InputState::_right_trigger_type arg)
  {
    msg_.right_trigger = std::move(arg);
    return Init_InputState_left_stick_x(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_left_trigger
{
public:
  explicit Init_InputState_left_trigger(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_right_trigger left_trigger(::engibot_interfaces::msg::InputState::_left_trigger_type arg)
  {
    msg_.left_trigger = std::move(arg);
    return Init_InputState_right_trigger(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_buttons
{
public:
  explicit Init_InputState_buttons(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_left_trigger buttons(::engibot_interfaces::msg::InputState::_buttons_type arg)
  {
    msg_.buttons = std::move(arg);
    return Init_InputState_left_trigger(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_disconnect_seq
{
public:
  explicit Init_InputState_disconnect_seq(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_buttons disconnect_seq(::engibot_interfaces::msg::InputState::_disconnect_seq_type arg)
  {
    msg_.disconnect_seq = std::move(arg);
    return Init_InputState_buttons(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_packet_sequence
{
public:
  explicit Init_InputState_packet_sequence(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_disconnect_seq packet_sequence(::engibot_interfaces::msg::InputState::_packet_sequence_type arg)
  {
    msg_.packet_sequence = std::move(arg);
    return Init_InputState_disconnect_seq(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_stream_session
{
public:
  explicit Init_InputState_stream_session(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_packet_sequence stream_session(::engibot_interfaces::msg::InputState::_stream_session_type arg)
  {
    msg_.stream_session = std::move(arg);
    return Init_InputState_packet_sequence(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_is_online
{
public:
  explicit Init_InputState_is_online(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_stream_session is_online(::engibot_interfaces::msg::InputState::_is_online_type arg)
  {
    msg_.is_online = std::move(arg);
    return Init_InputState_stream_session(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_source
{
public:
  explicit Init_InputState_source(::engibot_interfaces::msg::InputState & msg)
  : msg_(msg)
  {}
  Init_InputState_is_online source(::engibot_interfaces::msg::InputState::_source_type arg)
  {
    msg_.source = std::move(arg);
    return Init_InputState_is_online(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

class Init_InputState_header
{
public:
  Init_InputState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_InputState_source header(::engibot_interfaces::msg::InputState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_InputState_source(msg_);
  }

private:
  ::engibot_interfaces::msg::InputState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::engibot_interfaces::msg::InputState>()
{
  return engibot_interfaces::msg::builder::Init_InputState_header();
}

}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__BUILDER_HPP_
