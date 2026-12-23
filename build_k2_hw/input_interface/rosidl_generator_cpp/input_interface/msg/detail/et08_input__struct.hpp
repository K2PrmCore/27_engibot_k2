// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from input_interface:msg/Et08Input.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__STRUCT_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__input_interface__msg__Et08Input __attribute__((deprecated))
#else
# define DEPRECATED__input_interface__msg__Et08Input __declspec(deprecated)
#endif

namespace input_interface
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Et08Input_
{
  using Type = Et08Input_<ContainerAllocator>;

  explicit Et08Input_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->rocker_r = 0;
      this->rocker_r1 = 0;
      this->rocker_l = 0;
      this->rocker_l1 = 0;
      this->sa = 0;
      this->sb = 0;
      this->sc = 0;
      this->sd = 0;
      this->is_online = false;
      this->receiver_session = 0ull;
      this->disable_seq = 0ull;
    }
  }

  explicit Et08Input_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->rocker_r = 0;
      this->rocker_r1 = 0;
      this->rocker_l = 0;
      this->rocker_l1 = 0;
      this->sa = 0;
      this->sb = 0;
      this->sc = 0;
      this->sd = 0;
      this->is_online = false;
      this->receiver_session = 0ull;
      this->disable_seq = 0ull;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _rocker_r_type =
    int16_t;
  _rocker_r_type rocker_r;
  using _rocker_r1_type =
    int16_t;
  _rocker_r1_type rocker_r1;
  using _rocker_l_type =
    int16_t;
  _rocker_l_type rocker_l;
  using _rocker_l1_type =
    int16_t;
  _rocker_l1_type rocker_l1;
  using _sa_type =
    uint8_t;
  _sa_type sa;
  using _sb_type =
    uint8_t;
  _sb_type sb;
  using _sc_type =
    uint8_t;
  _sc_type sc;
  using _sd_type =
    uint8_t;
  _sd_type sd;
  using _is_online_type =
    bool;
  _is_online_type is_online;
  using _receiver_session_type =
    uint64_t;
  _receiver_session_type receiver_session;
  using _disable_seq_type =
    uint64_t;
  _disable_seq_type disable_seq;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__rocker_r(
    const int16_t & _arg)
  {
    this->rocker_r = _arg;
    return *this;
  }
  Type & set__rocker_r1(
    const int16_t & _arg)
  {
    this->rocker_r1 = _arg;
    return *this;
  }
  Type & set__rocker_l(
    const int16_t & _arg)
  {
    this->rocker_l = _arg;
    return *this;
  }
  Type & set__rocker_l1(
    const int16_t & _arg)
  {
    this->rocker_l1 = _arg;
    return *this;
  }
  Type & set__sa(
    const uint8_t & _arg)
  {
    this->sa = _arg;
    return *this;
  }
  Type & set__sb(
    const uint8_t & _arg)
  {
    this->sb = _arg;
    return *this;
  }
  Type & set__sc(
    const uint8_t & _arg)
  {
    this->sc = _arg;
    return *this;
  }
  Type & set__sd(
    const uint8_t & _arg)
  {
    this->sd = _arg;
    return *this;
  }
  Type & set__is_online(
    const bool & _arg)
  {
    this->is_online = _arg;
    return *this;
  }
  Type & set__receiver_session(
    const uint64_t & _arg)
  {
    this->receiver_session = _arg;
    return *this;
  }
  Type & set__disable_seq(
    const uint64_t & _arg)
  {
    this->disable_seq = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    input_interface::msg::Et08Input_<ContainerAllocator> *;
  using ConstRawPtr =
    const input_interface::msg::Et08Input_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<input_interface::msg::Et08Input_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<input_interface::msg::Et08Input_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::Et08Input_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::Et08Input_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::Et08Input_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::Et08Input_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<input_interface::msg::Et08Input_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<input_interface::msg::Et08Input_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__input_interface__msg__Et08Input
    std::shared_ptr<input_interface::msg::Et08Input_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__input_interface__msg__Et08Input
    std::shared_ptr<input_interface::msg::Et08Input_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Et08Input_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->rocker_r != other.rocker_r) {
      return false;
    }
    if (this->rocker_r1 != other.rocker_r1) {
      return false;
    }
    if (this->rocker_l != other.rocker_l) {
      return false;
    }
    if (this->rocker_l1 != other.rocker_l1) {
      return false;
    }
    if (this->sa != other.sa) {
      return false;
    }
    if (this->sb != other.sb) {
      return false;
    }
    if (this->sc != other.sc) {
      return false;
    }
    if (this->sd != other.sd) {
      return false;
    }
    if (this->is_online != other.is_online) {
      return false;
    }
    if (this->receiver_session != other.receiver_session) {
      return false;
    }
    if (this->disable_seq != other.disable_seq) {
      return false;
    }
    return true;
  }
  bool operator!=(const Et08Input_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Et08Input_

// alias to use template instance with default allocator
using Et08Input =
  input_interface::msg::Et08Input_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__ET08_INPUT__STRUCT_HPP_
