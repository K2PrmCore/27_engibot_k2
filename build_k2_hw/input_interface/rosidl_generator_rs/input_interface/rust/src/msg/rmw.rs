#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "input_interface__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__Et08Input() -> *const std::ffi::c_void;
}

#[link(name = "input_interface__rosidl_generator_c")]
extern "C" {
    fn input_interface__msg__Et08Input__init(msg: *mut Et08Input) -> bool;
    fn input_interface__msg__Et08Input__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Et08Input>, size: usize) -> bool;
    fn input_interface__msg__Et08Input__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Et08Input>);
    fn input_interface__msg__Et08Input__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Et08Input>, out_seq: *mut rosidl_runtime_rs::Sequence<Et08Input>) -> bool;
}

// Corresponds to input_interface__msg__Et08Input
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Et08Input {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// Legacy field names kept for ROS compatibility. Raw ET08 SBUS stick counts:
    /// rocker_r = right_stick_x, rocker_r1 = right_stick_y,
    /// rocker_l = left_stick_x, rocker_l1 = left_stick_y.
    pub rocker_r: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rocker_r1: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rocker_l: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rocker_l1: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sa: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sb: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sc: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sd: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub is_online: bool,

    /// Additive source state (old endpoints without these fields are incompatible):
    /// receiver_session is nonzero and changes on node start and device reset/reopen;
    /// disable_seq increments once on each usable -> disabled/offline edge.
    pub receiver_session: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub disable_seq: u64,

}



impl Default for Et08Input {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !input_interface__msg__Et08Input__init(&mut msg as *mut _) {
        panic!("Call to input_interface__msg__Et08Input__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Et08Input {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__Et08Input__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__Et08Input__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__Et08Input__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Et08Input {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Et08Input where Self: Sized {
  const TYPE_NAME: &'static str = "input_interface/msg/Et08Input";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__Et08Input() }
  }
}


#[link(name = "input_interface__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__GamepadInput() -> *const std::ffi::c_void;
}

#[link(name = "input_interface__rosidl_generator_c")]
extern "C" {
    fn input_interface__msg__GamepadInput__init(msg: *mut GamepadInput) -> bool;
    fn input_interface__msg__GamepadInput__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GamepadInput>, size: usize) -> bool;
    fn input_interface__msg__GamepadInput__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GamepadInput>);
    fn input_interface__msg__GamepadInput__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GamepadInput>, out_seq: *mut rosidl_runtime_rs::Sequence<GamepadInput>) -> bool;
}

// Corresponds to input_interface__msg__GamepadInput
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GamepadInput {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub is_online: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub receiver_session: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub session: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sequence: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub disable_seq: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub buttons: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_trigger: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_trigger: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_stick_x: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_stick_y: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_stick_x: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_stick_y: i16,

}

impl GamepadInput {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DPAD_UP: u16 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DPAD_DOWN: u16 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DPAD_LEFT: u16 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DPAD_RIGHT: u16 = 8;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const START: u16 = 16;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const BACK: u16 = 32;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const LEFT_THUMB: u16 = 64;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const RIGHT_THUMB: u16 = 128;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const LEFT_SHOULDER: u16 = 256;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const RIGHT_SHOULDER: u16 = 512;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const A: u16 = 4096;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const B: u16 = 8192;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const X: u16 = 16384;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const Y: u16 = 32768;

}


impl Default for GamepadInput {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !input_interface__msg__GamepadInput__init(&mut msg as *mut _) {
        panic!("Call to input_interface__msg__GamepadInput__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GamepadInput {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__GamepadInput__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__GamepadInput__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__GamepadInput__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GamepadInput {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GamepadInput where Self: Sized {
  const TYPE_NAME: &'static str = "input_interface/msg/GamepadInput";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__GamepadInput() }
  }
}


#[link(name = "input_interface__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__KeyboardInput() -> *const std::ffi::c_void;
}

#[link(name = "input_interface__rosidl_generator_c")]
extern "C" {
    fn input_interface__msg__KeyboardInput__init(msg: *mut KeyboardInput) -> bool;
    fn input_interface__msg__KeyboardInput__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<KeyboardInput>, size: usize) -> bool;
    fn input_interface__msg__KeyboardInput__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<KeyboardInput>);
    fn input_interface__msg__KeyboardInput__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<KeyboardInput>, out_seq: *mut rosidl_runtime_rs::Sequence<KeyboardInput>) -> bool;
}

// Corresponds to input_interface__msg__KeyboardInput
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct KeyboardInput {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub is_online: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub enabled: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sa: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sc: u8,

    /// Legacy names map to internal right/left stick X/Y raw counts.
    pub rocker_r: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rocker_r1: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rocker_l: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rocker_l1: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub operation_seq: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub disable_seq: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub enable_seq: u64,

}



impl Default for KeyboardInput {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !input_interface__msg__KeyboardInput__init(&mut msg as *mut _) {
        panic!("Call to input_interface__msg__KeyboardInput__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for KeyboardInput {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__KeyboardInput__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__KeyboardInput__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__KeyboardInput__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for KeyboardInput {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for KeyboardInput where Self: Sized {
  const TYPE_NAME: &'static str = "input_interface/msg/KeyboardInput";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__KeyboardInput() }
  }
}


#[link(name = "input_interface__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__OperatorCommand() -> *const std::ffi::c_void;
}

#[link(name = "input_interface__rosidl_generator_c")]
extern "C" {
    fn input_interface__msg__OperatorCommand__init(msg: *mut OperatorCommand) -> bool;
    fn input_interface__msg__OperatorCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<OperatorCommand>, size: usize) -> bool;
    fn input_interface__msg__OperatorCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<OperatorCommand>);
    fn input_interface__msg__OperatorCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<OperatorCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<OperatorCommand>) -> bool;
}

// Corresponds to input_interface__msg__OperatorCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// header.frame_id is engibot_manager/<manager session>.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct OperatorCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub source: rosidl_runtime_rs::String,

    /// Channel epochs identify which Manager authorization generation each channel
    /// belongs to. Zero means no executable reference or authorization for that
    /// channel. Arm 清空参考槽，Gimbal 连续发零帧，Swerve 退出时发一次零帧。
    /// 电机授权独立读取 /robot/enable。
    /// ET08 right-stick ratios for Gantry are dimensionless in [-1, 1] with the
    /// original ET08 normalization/deadband: right_stick.y -> gantry_vx_ratio,
    /// right_stick.x -> gantry_vy_ratio, positive sign like the arm mapping. The
    /// left stick is not mapped to Gantry. No physical velocity limit or unit is
    /// defined here: the upper Gantry controller multiplies each ratio by that axis'
    /// physical velocity limit. With a valid nonzero gantry_epoch and
    /// gantry_manual_control=false the Gantry resolver selects Lock (position hold);
    /// with gantry_manual_control=true it selects Velocity. gantry_epoch=0 disables
    /// the channel.
    /// Validation contract: ratios are finite in [-1, 1]; arm_manual_control and
    /// gantry_manual_control are mutually exclusive; non-manual Gantry ratios must
    /// be zero and non-manual arm twist must be zero.
    pub swerve_manual_control: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gimbal_manual_control: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub arm_manual_control: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gantry_manual_control: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub arm_mode: u8,

    /// dummy_link 车体系，vx、vy 单位 m/s，wz 单位 rad/s。
    pub chassis_twist: geometry_msgs::msg::rmw::TwistStamped,


    // This member is not documented.
    #[allow(missing_docs)]
    pub arm_twist: geometry_msgs::msg::rmw::TwistStamped,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gimbal_yaw_rate: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gantry_vx_ratio: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gantry_vy_ratio: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sequence: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub swerve_epoch: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gimbal_epoch: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub arm_epoch: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gantry_epoch: u64,

}

impl OperatorCommand {
    /// Operator intent codes. The C++ values are maintained once in
    /// input_interface/command_constants.hpp and checked against these
    /// message constants at compile time.
    /// OperatorCommand arm_mode is operator intent, not an arm execution mode. The
    /// upper arm controller maps arm_manual_control and arm_mode to the shared robot
    /// chain execution_mode:
    ///   arm_manual_control=false -> execution mode 3 (Hold)，与手动锁姿共用
    ///   ARM_LOCK=0 with arm_manual_control=true -> execution mode 3 (manual lock)
    ///   ARM_GRAVITY=1 with arm_manual_control=true -> execution mode 1 (gravity)
    ///   ARM_TELEOP=2 with arm_manual_control=true -> execution mode 2 (tracking)
    /// arm_epoch=0 means no executable upper reference for the arm. The upper arm
    /// controller clears its chain reference slots to NaN and sends no new
    /// execution_mode; execution mode 0 (release) is only an explicit encoding in
    /// the shared reference constants, not a frame guaranteed to be sent. Under a
    /// valid authorization, a missing or expired upper reference follows the lower
    /// arm state machine; lower motor revocation comes only from /robot/enable.
    pub const ARM_LOCK: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ARM_GRAVITY: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ARM_TELEOP: u8 = 2;

    /// 绝对关节跟随同样使用下层 Tracking=2，关节数据独立来自 JointState。
    pub const ARM_JOINT_FOLLOW: u8 = 3;

}


impl Default for OperatorCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !input_interface__msg__OperatorCommand__init(&mut msg as *mut _) {
        panic!("Call to input_interface__msg__OperatorCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for OperatorCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__OperatorCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__OperatorCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__OperatorCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for OperatorCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for OperatorCommand where Self: Sized {
  const TYPE_NAME: &'static str = "input_interface/msg/OperatorCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__OperatorCommand() }
  }
}


#[link(name = "input_interface__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__EnableCommand() -> *const std::ffi::c_void;
}

#[link(name = "input_interface__rosidl_generator_c")]
extern "C" {
    fn input_interface__msg__EnableCommand__init(msg: *mut EnableCommand) -> bool;
    fn input_interface__msg__EnableCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<EnableCommand>, size: usize) -> bool;
    fn input_interface__msg__EnableCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<EnableCommand>);
    fn input_interface__msg__EnableCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<EnableCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<EnableCommand>) -> bool;
}

// Corresponds to input_interface__msg__EnableCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Manager authorization stream for the four MIT lower controllers.
/// Contains no motion, control mode or gamepad information.
/// session is the positive Manager session; sequence increases per tick.
/// An epoch of 0 revokes that channel; nonzero epochs are exact uint64 values
/// in [1, 2^53-1] assigned independently per channel.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct EnableCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub session: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sequence: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub swerve_epoch: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gimbal_epoch: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub arm_epoch: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gantry_epoch: u64,

}



impl Default for EnableCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !input_interface__msg__EnableCommand__init(&mut msg as *mut _) {
        panic!("Call to input_interface__msg__EnableCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for EnableCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__EnableCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__EnableCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { input_interface__msg__EnableCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for EnableCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for EnableCommand where Self: Sized {
  const TYPE_NAME: &'static str = "input_interface/msg/EnableCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__input_interface__msg__EnableCommand() }
  }
}


