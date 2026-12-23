// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from input_interface:msg/GamepadInput.idl
// generated code does not contain a copyright notice

#ifndef INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__STRUCT_HPP_
#define INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__STRUCT_HPP_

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
# define DEPRECATED__input_interface__msg__GamepadInput __attribute__((deprecated))
#else
# define DEPRECATED__input_interface__msg__GamepadInput __declspec(deprecated)
#endif

namespace input_interface
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct GamepadInput_
{
  using Type = GamepadInput_<ContainerAllocator>;

  explicit GamepadInput_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->is_online = false;
      this->receiver_session = 0ull;
      this->session = 0ull;
      this->sequence = 0ull;
      this->disable_seq = 0ull;
      this->buttons = 0;
      this->left_trigger = 0;
      this->right_trigger = 0;
      this->left_stick_x = 0;
      this->left_stick_y = 0;
      this->right_stick_x = 0;
      this->right_stick_y = 0;
    }
  }

  explicit GamepadInput_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->is_online = false;
      this->receiver_session = 0ull;
      this->session = 0ull;
      this->sequence = 0ull;
      this->disable_seq = 0ull;
      this->buttons = 0;
      this->left_trigger = 0;
      this->right_trigger = 0;
      this->left_stick_x = 0;
      this->left_stick_y = 0;
      this->right_stick_x = 0;
      this->right_stick_y = 0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _is_online_type =
    bool;
  _is_online_type is_online;
  using _receiver_session_type =
    uint64_t;
  _receiver_session_type receiver_session;
  using _session_type =
    uint64_t;
  _session_type session;
  using _sequence_type =
    uint64_t;
  _sequence_type sequence;
  using _disable_seq_type =
    uint64_t;
  _disable_seq_type disable_seq;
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

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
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
  Type & set__session(
    const uint64_t & _arg)
  {
    this->session = _arg;
    return *this;
  }
  Type & set__sequence(
    const uint64_t & _arg)
  {
    this->sequence = _arg;
    return *this;
  }
  Type & set__disable_seq(
    const uint64_t & _arg)
  {
    this->disable_seq = _arg;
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

  // constant declarations
  static constexpr uint16_t DPAD_UP =
    1u;
  static constexpr uint16_t DPAD_DOWN =
    2u;
  static constexpr uint16_t DPAD_LEFT =
    4u;
  static constexpr uint16_t DPAD_RIGHT =
    8u;
  static constexpr uint16_t START =
    16u;
  static constexpr uint16_t BACK =
    32u;
  static constexpr uint16_t LEFT_THUMB =
    64u;
  static constexpr uint16_t RIGHT_THUMB =
    128u;
  static constexpr uint16_t LEFT_SHOULDER =
    256u;
  static constexpr uint16_t RIGHT_SHOULDER =
    512u;
  static constexpr uint16_t A =
    4096u;
  static constexpr uint16_t B =
    8192u;
  static constexpr uint16_t X =
    16384u;
  static constexpr uint16_t Y =
    32768u;

  // pointer types
  using RawPtr =
    input_interface::msg::GamepadInput_<ContainerAllocator> *;
  using ConstRawPtr =
    const input_interface::msg::GamepadInput_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<input_interface::msg::GamepadInput_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<input_interface::msg::GamepadInput_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::GamepadInput_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::GamepadInput_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      input_interface::msg::GamepadInput_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<input_interface::msg::GamepadInput_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<input_interface::msg::GamepadInput_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<input_interface::msg::GamepadInput_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__input_interface__msg__GamepadInput
    std::shared_ptr<input_interface::msg::GamepadInput_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__input_interface__msg__GamepadInput
    std::shared_ptr<input_interface::msg::GamepadInput_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const GamepadInput_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->is_online != other.is_online) {
      return false;
    }
    if (this->receiver_session != other.receiver_session) {
      return false;
    }
    if (this->session != other.session) {
      return false;
    }
    if (this->sequence != other.sequence) {
      return false;
    }
    if (this->disable_seq != other.disable_seq) {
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
    return true;
  }
  bool operator!=(const GamepadInput_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct GamepadInput_

// alias to use template instance with default allocator
using GamepadInput =
  input_interface::msg::GamepadInput_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::DPAD_UP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::DPAD_DOWN;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::DPAD_LEFT;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::DPAD_RIGHT;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::START;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::BACK;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::LEFT_THUMB;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::RIGHT_THUMB;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::LEFT_SHOULDER;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::RIGHT_SHOULDER;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::A;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::B;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::X;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint16_t GamepadInput_<ContainerAllocator>::Y;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace input_interface

#endif  // INPUT_INTERFACE__MSG__DETAIL__GAMEPAD_INPUT__STRUCT_HPP_
