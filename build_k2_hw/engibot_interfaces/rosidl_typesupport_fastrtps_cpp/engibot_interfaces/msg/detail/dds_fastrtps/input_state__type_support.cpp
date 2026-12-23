// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__type_support.cpp.em
// with input from engibot_interfaces:msg/InputState.idl
// generated code does not contain a copyright notice
#include "engibot_interfaces/msg/detail/input_state__rosidl_typesupport_fastrtps_cpp.hpp"
#include "engibot_interfaces/msg/detail/input_state__struct.hpp"

#include <limits>
#include <stdexcept>
#include <string>
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_fastrtps_cpp/identifier.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_fastrtps_cpp/wstring_conversion.hpp"
#include "fastcdr/Cdr.h"


// forward declaration of message dependencies and their conversion functions
namespace std_msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const std_msgs::msg::Header &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  std_msgs::msg::Header &);
size_t get_serialized_size(
  const std_msgs::msg::Header &,
  size_t current_alignment);
size_t
max_serialized_size_Header(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace std_msgs


namespace engibot_interfaces
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_engibot_interfaces
cdr_serialize(
  const engibot_interfaces::msg::InputState & ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Member: header
  std_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.header,
    cdr);
  // Member: source
  cdr << ros_message.source;
  // Member: is_online
  cdr << (ros_message.is_online ? true : false);
  // Member: stream_session
  cdr << ros_message.stream_session;
  // Member: packet_sequence
  cdr << ros_message.packet_sequence;
  // Member: disconnect_seq
  cdr << ros_message.disconnect_seq;
  // Member: buttons
  cdr << ros_message.buttons;
  // Member: left_trigger
  cdr << ros_message.left_trigger;
  // Member: right_trigger
  cdr << ros_message.right_trigger;
  // Member: left_stick_x
  cdr << ros_message.left_stick_x;
  // Member: left_stick_y
  cdr << ros_message.left_stick_y;
  // Member: right_stick_x
  cdr << ros_message.right_stick_x;
  // Member: right_stick_y
  cdr << ros_message.right_stick_y;
  // Member: sa
  cdr << ros_message.sa;
  // Member: sb
  cdr << ros_message.sb;
  // Member: sc
  cdr << ros_message.sc;
  // Member: sd
  cdr << ros_message.sd;
  return true;
}

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_engibot_interfaces
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  engibot_interfaces::msg::InputState & ros_message)
{
  // Member: header
  std_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.header);

  // Member: source
  cdr >> ros_message.source;

  // Member: is_online
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.is_online = tmp ? true : false;
  }

  // Member: stream_session
  cdr >> ros_message.stream_session;

  // Member: packet_sequence
  cdr >> ros_message.packet_sequence;

  // Member: disconnect_seq
  cdr >> ros_message.disconnect_seq;

  // Member: buttons
  cdr >> ros_message.buttons;

  // Member: left_trigger
  cdr >> ros_message.left_trigger;

  // Member: right_trigger
  cdr >> ros_message.right_trigger;

  // Member: left_stick_x
  cdr >> ros_message.left_stick_x;

  // Member: left_stick_y
  cdr >> ros_message.left_stick_y;

  // Member: right_stick_x
  cdr >> ros_message.right_stick_x;

  // Member: right_stick_y
  cdr >> ros_message.right_stick_y;

  // Member: sa
  cdr >> ros_message.sa;

  // Member: sb
  cdr >> ros_message.sb;

  // Member: sc
  cdr >> ros_message.sc;

  // Member: sd
  cdr >> ros_message.sd;

  return true;
}  // NOLINT(readability/fn_size)

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_engibot_interfaces
get_serialized_size(
  const engibot_interfaces::msg::InputState & ros_message,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Member: header

  current_alignment +=
    std_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.header, current_alignment);
  // Member: source
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message.source.size() + 1);
  // Member: is_online
  {
    size_t item_size = sizeof(ros_message.is_online);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: stream_session
  {
    size_t item_size = sizeof(ros_message.stream_session);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: packet_sequence
  {
    size_t item_size = sizeof(ros_message.packet_sequence);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: disconnect_seq
  {
    size_t item_size = sizeof(ros_message.disconnect_seq);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: buttons
  {
    size_t item_size = sizeof(ros_message.buttons);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: left_trigger
  {
    size_t item_size = sizeof(ros_message.left_trigger);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: right_trigger
  {
    size_t item_size = sizeof(ros_message.right_trigger);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: left_stick_x
  {
    size_t item_size = sizeof(ros_message.left_stick_x);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: left_stick_y
  {
    size_t item_size = sizeof(ros_message.left_stick_y);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: right_stick_x
  {
    size_t item_size = sizeof(ros_message.right_stick_x);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: right_stick_y
  {
    size_t item_size = sizeof(ros_message.right_stick_y);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: sa
  {
    size_t item_size = sizeof(ros_message.sa);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: sb
  {
    size_t item_size = sizeof(ros_message.sb);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: sc
  {
    size_t item_size = sizeof(ros_message.sc);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: sd
  {
    size_t item_size = sizeof(ros_message.sd);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_engibot_interfaces
max_serialized_size_InputState(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;


  // Member: header
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size =
        std_msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_Header(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Member: source
  {
    size_t array_size = 1;

    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  // Member: is_online
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: stream_session
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: packet_sequence
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: disconnect_seq
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: buttons
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint16_t);
    current_alignment += array_size * sizeof(uint16_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint16_t));
  }

  // Member: left_trigger
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: right_trigger
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: left_stick_x
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint16_t);
    current_alignment += array_size * sizeof(uint16_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint16_t));
  }

  // Member: left_stick_y
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint16_t);
    current_alignment += array_size * sizeof(uint16_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint16_t));
  }

  // Member: right_stick_x
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint16_t);
    current_alignment += array_size * sizeof(uint16_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint16_t));
  }

  // Member: right_stick_y
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint16_t);
    current_alignment += array_size * sizeof(uint16_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint16_t));
  }

  // Member: sa
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: sb
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: sc
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: sd
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = engibot_interfaces::msg::InputState;
    is_plain =
      (
      offsetof(DataType, sd) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static bool _InputState__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  auto typed_message =
    static_cast<const engibot_interfaces::msg::InputState *>(
    untyped_ros_message);
  return cdr_serialize(*typed_message, cdr);
}

static bool _InputState__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  auto typed_message =
    static_cast<engibot_interfaces::msg::InputState *>(
    untyped_ros_message);
  return cdr_deserialize(cdr, *typed_message);
}

static uint32_t _InputState__get_serialized_size(
  const void * untyped_ros_message)
{
  auto typed_message =
    static_cast<const engibot_interfaces::msg::InputState *>(
    untyped_ros_message);
  return static_cast<uint32_t>(get_serialized_size(*typed_message, 0));
}

static size_t _InputState__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_InputState(full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}

static message_type_support_callbacks_t _InputState__callbacks = {
  "engibot_interfaces::msg",
  "InputState",
  _InputState__cdr_serialize,
  _InputState__cdr_deserialize,
  _InputState__get_serialized_size,
  _InputState__max_serialized_size
};

static rosidl_message_type_support_t _InputState__handle = {
  rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
  &_InputState__callbacks,
  get_message_typesupport_handle_function,
};

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace engibot_interfaces

namespace rosidl_typesupport_fastrtps_cpp
{

template<>
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_EXPORT_engibot_interfaces
const rosidl_message_type_support_t *
get_message_type_support_handle<engibot_interfaces::msg::InputState>()
{
  return &engibot_interfaces::msg::typesupport_fastrtps_cpp::_InputState__handle;
}

}  // namespace rosidl_typesupport_fastrtps_cpp

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, engibot_interfaces, msg, InputState)() {
  return &engibot_interfaces::msg::typesupport_fastrtps_cpp::_InputState__handle;
}

#ifdef __cplusplus
}
#endif
