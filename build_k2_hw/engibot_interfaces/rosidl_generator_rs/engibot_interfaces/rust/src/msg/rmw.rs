#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "engibot_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__engibot_interfaces__msg__InputState() -> *const std::ffi::c_void;
}

#[link(name = "engibot_interfaces__rosidl_generator_c")]
extern "C" {
    fn engibot_interfaces__msg__InputState__init(msg: *mut InputState) -> bool;
    fn engibot_interfaces__msg__InputState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<InputState>, size: usize) -> bool;
    fn engibot_interfaces__msg__InputState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<InputState>);
    fn engibot_interfaces__msg__InputState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<InputState>, out_seq: *mut rosidl_runtime_rs::Sequence<InputState>) -> bool;
}

// Corresponds to engibot_interfaces__msg__InputState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct InputState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// 输入节点统一信封：stream_session 在节点重启/设备流重建时变化，
    /// packet_sequence 在同一 stream_session 内严格递增，disconnect_seq 记录按键/离线边沿。
    pub source: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub is_online: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stream_session: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub packet_sequence: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub disconnect_seq: u64,

    /// Gamepad 使用 buttons/triggers/四轴；ET08 使用四轴/SA..SD；未用字段为 0。
    /// Gamepad 的 sa/sb/sc/sd 字段保持 0；Manager 按 buttons 上升沿锁存虚拟 SC/SA/SB：
    /// SC=1 底盘/2 Arm/3 Gantry，SA=1 两摇杆给底盘/2 不给底盘，SB=1 Hold/2 JointFollow/3 Gravity；
    /// A 仍为回中申请使能，B 仍为撤销/失能；具体按钮表与共用场景表见 input_mapping.cpp。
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

}

impl InputState {
    /// ET08 开关档位编码（与 ET08A/SBUS 解码一致）：
    /// 1=MIN/UP(raw 353)、2=MAX/DOWN(raw 1694)、3=CENTER/MID(raw 1024)、0=无法识别/离线。
    /// SA/SD 为两档开关（1/2 有效；接收机失联/未连接时输出中位 1024 -> 3，输入节点判离线）。
    /// SC 三档机构模式：1=底盘（Swerve）、2=Arm、3=Gantry。
    /// SB 三档（SC=2 时选 Arm 模式）：1=Hold、2=JointFollow、3=Gravity；SC=1/3 忽略。
    /// SA 两档（摇杆去向，SC=1 忽略）：1=两摇杆给底盘、2=两摇杆不给底盘（按 SC 空闲/右杆给龙门）。
    pub const SWITCH_LOW: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SWITCH_HIGH: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SWITCH_CENTER: u8 = 3;

}


impl Default for InputState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !engibot_interfaces__msg__InputState__init(&mut msg as *mut _) {
        panic!("Call to engibot_interfaces__msg__InputState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for InputState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__InputState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__InputState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__InputState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for InputState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for InputState where Self: Sized {
  const TYPE_NAME: &'static str = "engibot_interfaces/msg/InputState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__engibot_interfaces__msg__InputState() }
  }
}


#[link(name = "engibot_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__engibot_interfaces__msg__ControlCommand() -> *const std::ffi::c_void;
}

#[link(name = "engibot_interfaces__rosidl_generator_c")]
extern "C" {
    fn engibot_interfaces__msg__ControlCommand__init(msg: *mut ControlCommand) -> bool;
    fn engibot_interfaces__msg__ControlCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ControlCommand>, size: usize) -> bool;
    fn engibot_interfaces__msg__ControlCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ControlCommand>);
    fn engibot_interfaces__msg__ControlCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ControlCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<ControlCommand>) -> bool;
}

// Corresponds to engibot_interfaces__msg__ControlCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ControlCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// Manager 同拍发布的唯一原子控制命令：身份 + 授权代次 + 每机构显式模式/物理量。
    pub manager_session: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sequence: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub authorization_generation: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub source: rosidl_runtime_rs::String,

    /// Swerve：MODE_VELOCITY 时有效；车体系 dummy_link，m/s、rad/s。
    pub swerve_mode: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub chassis_twist: geometry_msgs::msg::rmw::Twist,

    /// Gimbal：MODE_HOLD 锁存实测 yaw；MODE_VELOCITY 使用 yaw_rate（rad/s）。
    pub gimbal_mode: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gimbal_yaw_rate: f64,

    /// Arm：MODE_HOLD/GRAVITY/TELEOP/JOINT_FOLLOW；base_link，m/s、rad/s。
    pub arm_mode: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub arm_twist: geometry_msgs::msg::rmw::Twist,

    /// Gantry：MODE_HOLD 锁存实测位置；MODE_VELOCITY 使用物理速度（对应龙门轴坐标/秒）。
    pub gantry_mode: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gantry_vx: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gantry_vy: f64,

}

impl ControlCommand {
    /// 共享机构模式常量；各机构只接受自身允许的模式集合。
    pub const MODE_DISABLED: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_HOLD: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_VELOCITY: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_GRAVITY: u8 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_TELEOP: u8 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_JOINT_FOLLOW: u8 = 5;

}


impl Default for ControlCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !engibot_interfaces__msg__ControlCommand__init(&mut msg as *mut _) {
        panic!("Call to engibot_interfaces__msg__ControlCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ControlCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__ControlCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__ControlCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__ControlCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ControlCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ControlCommand where Self: Sized {
  const TYPE_NAME: &'static str = "engibot_interfaces/msg/ControlCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__engibot_interfaces__msg__ControlCommand() }
  }
}


#[link(name = "engibot_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__engibot_interfaces__msg__KeyboardInput() -> *const std::ffi::c_void;
}

#[link(name = "engibot_interfaces__rosidl_generator_c")]
extern "C" {
    fn engibot_interfaces__msg__KeyboardInput__init(msg: *mut KeyboardInput) -> bool;
    fn engibot_interfaces__msg__KeyboardInput__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<KeyboardInput>, size: usize) -> bool;
    fn engibot_interfaces__msg__KeyboardInput__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<KeyboardInput>);
    fn engibot_interfaces__msg__KeyboardInput__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<KeyboardInput>, out_seq: *mut rosidl_runtime_rs::Sequence<KeyboardInput>) -> bool;
}

// Corresponds to engibot_interfaces__msg__KeyboardInput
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
      if !engibot_interfaces__msg__KeyboardInput__init(&mut msg as *mut _) {
        panic!("Call to engibot_interfaces__msg__KeyboardInput__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for KeyboardInput {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__KeyboardInput__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__KeyboardInput__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { engibot_interfaces__msg__KeyboardInput__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for KeyboardInput {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for KeyboardInput where Self: Sized {
  const TYPE_NAME: &'static str = "engibot_interfaces/msg/KeyboardInput";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__engibot_interfaces__msg__KeyboardInput() }
  }
}


