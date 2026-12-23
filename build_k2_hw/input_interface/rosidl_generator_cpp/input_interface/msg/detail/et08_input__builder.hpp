// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from input_interface:msg/Et08Input.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__BUILDER_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "input_interface/msg/detail/et08_input__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace input_interface
{

namespace msg
{

namespace builder
{

class Init_Et08Input_disable_seq
{
public:
  explicit Init_Et08Input_disable_seq(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  ::input_interface::msg::Et08Input disable_seq(::input_interface::msg::Et08Input::_disable_seq_type arg)
  {
    msg_.disable_seq = std::move(arg);
    return std::move(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_receiver_session
{
public:
  explicit Init_Et08Input_receiver_session(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_disable_seq receiver_session(::input_interface::msg::Et08Input::_receiver_session_type arg)
  {
    msg_.receiver_session = std::move(arg);
    return Init_Et08Input_disable_seq(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_is_online
{
public:
  explicit Init_Et08Input_is_online(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_receiver_session is_online(::input_interface::msg::Et08Input::_is_online_type arg)
  {
    msg_.is_online = std::move(arg);
    return Init_Et08Input_receiver_session(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_sd
{
public:
  explicit Init_Et08Input_sd(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_is_online sd(::input_interface::msg::Et08Input::_sd_type arg)
  {
    msg_.sd = std::move(arg);
    return Init_Et08Input_is_online(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_sc
{
public:
  explicit Init_Et08Input_sc(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_sd sc(::input_interface::msg::Et08Input::_sc_type arg)
  {
    msg_.sc = std::move(arg);
    return Init_Et08Input_sd(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_sb
{
public:
  explicit Init_Et08Input_sb(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_sc sb(::input_interface::msg::Et08Input::_sb_type arg)
  {
    msg_.sb = std::move(arg);
    return Init_Et08Input_sc(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_sa
{
public:
  explicit Init_Et08Input_sa(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_sb sa(::input_interface::msg::Et08Input::_sa_type arg)
  {
    msg_.sa = std::move(arg);
    return Init_Et08Input_sb(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_rocker_l1
{
public:
  explicit Init_Et08Input_rocker_l1(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_sa rocker_l1(::input_interface::msg::Et08Input::_rocker_l1_type arg)
  {
    msg_.rocker_l1 = std::move(arg);
    return Init_Et08Input_sa(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_rocker_l
{
public:
  explicit Init_Et08Input_rocker_l(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_rocker_l1 rocker_l(::input_interface::msg::Et08Input::_rocker_l_type arg)
  {
    msg_.rocker_l = std::move(arg);
    return Init_Et08Input_rocker_l1(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_rocker_r1
{
public:
  explicit Init_Et08Input_rocker_r1(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_rocker_l rocker_r1(::input_interface::msg::Et08Input::_rocker_r1_type arg)
  {
    msg_.rocker_r1 = std::move(arg);
    return Init_Et08Input_rocker_l(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_rocker_r
{
public:
  explicit Init_Et08Input_rocker_r(::input_interface::msg::Et08Input & msg)
  : msg_(msg)
  {}
  Init_Et08Input_rocker_r1 rocker_r(::input_interface::msg::Et08Input::_rocker_r_type arg)
  {
    msg_.rocker_r = std::move(arg);
    return Init_Et08Input_rocker_r1(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

class Init_Et08Input_header
{
public:
  Init_Et08Input_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Et08Input_rocker_r header(::input_interface::msg::Et08Input::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_Et08Input_rocker_r(msg_);
  }

private:
  ::input_interface::msg::Et08Input msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::input_interface::msg::Et08Input>()
{
  return input_interface::msg::builder::Init_Et08Input_header();
}

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__BUILDER_HPP_
