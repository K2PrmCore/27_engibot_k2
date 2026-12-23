// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from engibot_interfaces:msg/InputState.idl
// generated code does not contain a copyright notice

#ifndef ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__STRUCT_HPP_
#define ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__STRUCT_HPP_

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
# define DEPRECATED__engibot_interfaces__msg__InputState __attribute__((deprecated))
#else
# define DEPRECATED__engibot_interfaces__msg__InputState __declspec(deprecated)
#endif

namespace engibot_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct InputState_
{
  using Type = InputState_<ContainerAllocator>;

  explicit InputState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->source = "";
      this->is_online = false;
      this->stream_session = 0ull;
      this->packet_sequence = 0ull;
      this->disconnect_seq = 0ull;
      this->buttons = 0;
      this->left_trigger = 0;
      this->right_trigger = 0;
      this->left_stick_x = 0;
      this->left_stick_y = 0;
      this->right_stick_x = 0;
      this->right_stick_y = 0;
      this->sa = 0;
      this->sb = 0;
      this->sc = 0;
      this->sd = 0;
    }
  }

  explicit InputState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    source(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->source = "";
      this->is_online = false;
      this->stream_session = 0ull;
      this->packet_sequence = 0ull;
      this->disconnect_seq = 0ull;
      this->buttons = 0;
      this->left_trigger = 0;
      this->right_trigger = 0;
      this->left_stick_x = 0;
      this->left_stick_y = 0;
      this->right_stick_x = 0;
      this->right_stick_y = 0;
      this->sa = 0;
      this->sb = 0;
      this->sc = 0;
      this->sd = 0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _source_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _source_type source;
  using _is_online_type =
    bool;
  _is_online_type is_online;
  using _stream_session_type =
    uint64_t;
  _stream_session_type stream_session;
  using _packet_sequence_type =
    uint64_t;
  _packet_sequence_type packet_sequence;
  using _disconnect_seq_type =
    uint64_t;
  _disconnect_seq_type disconnect_seq;
  using _buttons_type =
    uint16_t;
  _buttons_type buttons;
  using _left_trigger_type =
    uint8_t;
  _left_trigger_type left_trigger;
  using _right_trigger_type =
    uint8_t;
  _right_trigger_type right_trigger;
  using _left_stick_x_type =
    int16_t;
  _left_stick_x_type left_stick_x;
  using _left_stick_y_type =
    int16_t;
  _left_stick_y_type left_stick_y;
  using _right_stick_x_type =
    int16_t;
  _right_stick_x_type right_stick_x;
  using _right_stick_y_type =
    int16_t;
  _right_stick_y_type right_stick_y;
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

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__source(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->source = _arg;
    return *this;
  }
  Type & set__is_online(
    const bool & _arg)
  {
    this->is_online = _arg;
    return *this;
  }
  Type & set__stream_session(
    const uint64_t & _arg)
  {
    this->stream_session = _arg;
    return *this;
  }
  Type & set__packet_sequence(
    const uint64_t & _arg)
  {
    this->packet_sequence = _arg;
    return *this;
  }
  Type & set__disconnect_seq(
    const uint64_t & _arg)
  {
    this->disconnect_seq = _arg;
    return *this;
  }
  Type & set__buttons(
    const uint16_t & _arg)
  {
    this->buttons = _arg;
    return *this;
  }
  Type & set__left_trigger(
    const uint8_t & _arg)
  {
    this->left_trigger = _arg;
    return *this;
  }
  Type & set__right_trigger(
    const uint8_t & _arg)
  {
    this->right_trigger = _arg;
    return *this;
  }
  Type & set__left_stick_x(
    const int16_t & _arg)
  {
    this->left_stick_x = _arg;
    return *this;
  }
  Type & set__left_stick_y(
    const int16_t & _arg)
  {
    this->left_stick_y = _arg;
    return *this;
  }
  Type & set__right_stick_x(
    const int16_t & _arg)
  {
    this->right_stick_x = _arg;
    return *this;
  }
  Type & set__right_stick_y(
    const int16_t & _arg)
  {
    this->right_stick_y = _arg;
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

  // constant declarations
  static constexpr uint8_t SWITCH_LOW =
    1u;
  static constexpr uint8_t SWITCH_HIGH =
    2u;
  static constexpr uint8_t SWITCH_CENTER =
    3u;

  // pointer types
  using RawPtr =
    engibot_interfaces::msg::InputState_<ContainerAllocator> *;
  using ConstRawPtr =
    const engibot_interfaces::msg::InputState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      engibot_interfaces::msg::InputState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      engibot_interfaces::msg::InputState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__engibot_interfaces__msg__InputState
    std::shared_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__engibot_interfaces__msg__InputState
    std::shared_ptr<engibot_interfaces::msg::InputState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const InputState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->source != other.source) {
      return false;
    }
    if (this->is_online != other.is_online) {
      return false;
    }
    if (this->stream_session != other.stream_session) {
      return false;
    }
    if (this->packet_sequence != other.packet_sequence) {
      return false;
    }
    if (this->disconnect_seq != other.disconnect_seq) {
      return false;
    }
    if (this->buttons != other.buttons) {
      return false;
    }
    if (this->left_trigger != other.left_trigger) {
      return false;
    }
    if (this->right_trigger != other.right_trigger) {
      return false;
    }
    if (this->left_stick_x != other.left_stick_x) {
      return false;
    }
    if (this->left_stick_y != other.left_stick_y) {
      return false;
    }
    if (this->right_stick_x != other.right_stick_x) {
      return false;
    }
    if (this->right_stick_y != other.right_stick_y) {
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
    return true;
  }
  bool operator!=(const InputState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct InputState_

// alias to use template instance with default allocator
using InputState =
  engibot_interfaces::msg::InputState_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t InputState_<ContainerAllocator>::SWITCH_LOW;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t InputState_<ContainerAllocator>::SWITCH_HIGH;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t InputState_<ContainerAllocator>::SWITCH_CENTER;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace engibot_interfaces

#endif  // ENGIBOT_INTERFACES__MSG__DETAIL__INPUT_STATE__STRUCT_HPP_
