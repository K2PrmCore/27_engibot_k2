#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to input_interface__msg__Et08Input

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Et08Input {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Et08Input::default())
  }
}

impl rosidl_runtime_rs::Message for Et08Input {
  type RmwMsg = super::msg::rmw::Et08Input;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        rocker_r: msg.rocker_r,
        rocker_r1: msg.rocker_r1,
        rocker_l: msg.rocker_l,
        rocker_l1: msg.rocker_l1,
        sa: msg.sa,
        sb: msg.sb,
        sc: msg.sc,
        sd: msg.sd,
        is_online: msg.is_online,
        receiver_session: msg.receiver_session,
        disable_seq: msg.disable_seq,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      rocker_r: msg.rocker_r,
      rocker_r1: msg.rocker_r1,
      rocker_l: msg.rocker_l,
      rocker_l1: msg.rocker_l1,
      sa: msg.sa,
      sb: msg.sb,
      sc: msg.sc,
      sd: msg.sd,
      is_online: msg.is_online,
      receiver_session: msg.receiver_session,
      disable_seq: msg.disable_seq,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      rocker_r: msg.rocker_r,
      rocker_r1: msg.rocker_r1,
      rocker_l: msg.rocker_l,
      rocker_l1: msg.rocker_l1,
      sa: msg.sa,
      sb: msg.sb,
      sc: msg.sc,
      sd: msg.sd,
      is_online: msg.is_online,
      receiver_session: msg.receiver_session,
      disable_seq: msg.disable_seq,
    }
  }
}


// Corresponds to input_interface__msg__GamepadInput

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GamepadInput {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::GamepadInput::default())
  }
}

impl rosidl_runtime_rs::Message for GamepadInput {
  type RmwMsg = super::msg::rmw::GamepadInput;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        is_online: msg.is_online,
        receiver_session: msg.receiver_session,
        session: msg.session,
        sequence: msg.sequence,
        disable_seq: msg.disable_seq,
        buttons: msg.buttons,
        left_trigger: msg.left_trigger,
        right_trigger: msg.right_trigger,
        left_stick_x: msg.left_stick_x,
        left_stick_y: msg.left_stick_y,
        right_stick_x: msg.right_stick_x,
        right_stick_y: msg.right_stick_y,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      is_online: msg.is_online,
      receiver_session: msg.receiver_session,
      session: msg.session,
      sequence: msg.sequence,
      disable_seq: msg.disable_seq,
      buttons: msg.buttons,
      left_trigger: msg.left_trigger,
      right_trigger: msg.right_trigger,
      left_stick_x: msg.left_stick_x,
      left_stick_y: msg.left_stick_y,
      right_stick_x: msg.right_stick_x,
      right_stick_y: msg.right_stick_y,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      is_online: msg.is_online,
      receiver_session: msg.receiver_session,
      session: msg.session,
      sequence: msg.sequence,
      disable_seq: msg.disable_seq,
      buttons: msg.buttons,
      left_trigger: msg.left_trigger,
      right_trigger: msg.right_trigger,
      left_stick_x: msg.left_stick_x,
      left_stick_y: msg.left_stick_y,
      right_stick_x: msg.right_stick_x,
      right_stick_y: msg.right_stick_y,
    }
  }
}


// Corresponds to input_interface__msg__KeyboardInput

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct KeyboardInput {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::KeyboardInput::default())
  }
}

impl rosidl_runtime_rs::Message for KeyboardInput {
  type RmwMsg = super::msg::rmw::KeyboardInput;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        is_online: msg.is_online,
        enabled: msg.enabled,
        sa: msg.sa,
        sc: msg.sc,
        rocker_r: msg.rocker_r,
        rocker_r1: msg.rocker_r1,
        rocker_l: msg.rocker_l,
        rocker_l1: msg.rocker_l1,
        operation_seq: msg.operation_seq,
        disable_seq: msg.disable_seq,
        enable_seq: msg.enable_seq,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      is_online: msg.is_online,
      enabled: msg.enabled,
      sa: msg.sa,
      sc: msg.sc,
      rocker_r: msg.rocker_r,
      rocker_r1: msg.rocker_r1,
      rocker_l: msg.rocker_l,
      rocker_l1: msg.rocker_l1,
      operation_seq: msg.operation_seq,
      disable_seq: msg.disable_seq,
      enable_seq: msg.enable_seq,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      is_online: msg.is_online,
      enabled: msg.enabled,
      sa: msg.sa,
      sc: msg.sc,
      rocker_r: msg.rocker_r,
      rocker_r1: msg.rocker_r1,
      rocker_l: msg.rocker_l,
      rocker_l1: msg.rocker_l1,
      operation_seq: msg.operation_seq,
      disable_seq: msg.disable_seq,
      enable_seq: msg.enable_seq,
    }
  }
}


// Corresponds to input_interface__msg__OperatorCommand
/// header.frame_id is engibot_manager/<manager session>.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct OperatorCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub source: std::string::String,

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
    pub chassis_twist: geometry_msgs::msg::TwistStamped,


    // This member is not documented.
    #[allow(missing_docs)]
    pub arm_twist: geometry_msgs::msg::TwistStamped,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::OperatorCommand::default())
  }
}

impl rosidl_runtime_rs::Message for OperatorCommand {
  type RmwMsg = super::msg::rmw::OperatorCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        source: msg.source.as_str().into(),
        swerve_manual_control: msg.swerve_manual_control,
        gimbal_manual_control: msg.gimbal_manual_control,
        arm_manual_control: msg.arm_manual_control,
        gantry_manual_control: msg.gantry_manual_control,
        arm_mode: msg.arm_mode,
        chassis_twist: geometry_msgs::msg::TwistStamped::into_rmw_message(std::borrow::Cow::Owned(msg.chassis_twist)).into_owned(),
        arm_twist: geometry_msgs::msg::TwistStamped::into_rmw_message(std::borrow::Cow::Owned(msg.arm_twist)).into_owned(),
        gimbal_yaw_rate: msg.gimbal_yaw_rate,
        gantry_vx_ratio: msg.gantry_vx_ratio,
        gantry_vy_ratio: msg.gantry_vy_ratio,
        sequence: msg.sequence,
        swerve_epoch: msg.swerve_epoch,
        gimbal_epoch: msg.gimbal_epoch,
        arm_epoch: msg.arm_epoch,
        gantry_epoch: msg.gantry_epoch,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        source: msg.source.as_str().into(),
      swerve_manual_control: msg.swerve_manual_control,
      gimbal_manual_control: msg.gimbal_manual_control,
      arm_manual_control: msg.arm_manual_control,
      gantry_manual_control: msg.gantry_manual_control,
      arm_mode: msg.arm_mode,
        chassis_twist: geometry_msgs::msg::TwistStamped::into_rmw_message(std::borrow::Cow::Borrowed(&msg.chassis_twist)).into_owned(),
        arm_twist: geometry_msgs::msg::TwistStamped::into_rmw_message(std::borrow::Cow::Borrowed(&msg.arm_twist)).into_owned(),
      gimbal_yaw_rate: msg.gimbal_yaw_rate,
      gantry_vx_ratio: msg.gantry_vx_ratio,
      gantry_vy_ratio: msg.gantry_vy_ratio,
      sequence: msg.sequence,
      swerve_epoch: msg.swerve_epoch,
      gimbal_epoch: msg.gimbal_epoch,
      arm_epoch: msg.arm_epoch,
      gantry_epoch: msg.gantry_epoch,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      source: msg.source.to_string(),
      swerve_manual_control: msg.swerve_manual_control,
      gimbal_manual_control: msg.gimbal_manual_control,
      arm_manual_control: msg.arm_manual_control,
      gantry_manual_control: msg.gantry_manual_control,
      arm_mode: msg.arm_mode,
      chassis_twist: geometry_msgs::msg::TwistStamped::from_rmw_message(msg.chassis_twist),
      arm_twist: geometry_msgs::msg::TwistStamped::from_rmw_message(msg.arm_twist),
      gimbal_yaw_rate: msg.gimbal_yaw_rate,
      gantry_vx_ratio: msg.gantry_vx_ratio,
      gantry_vy_ratio: msg.gantry_vy_ratio,
      sequence: msg.sequence,
      swerve_epoch: msg.swerve_epoch,
      gimbal_epoch: msg.gimbal_epoch,
      arm_epoch: msg.arm_epoch,
      gantry_epoch: msg.gantry_epoch,
    }
  }
}


// Corresponds to input_interface__msg__EnableCommand
/// Manager authorization stream for the four MIT lower controllers.
/// Contains no motion, control mode or gamepad information.
/// session is the positive Manager session; sequence increases per tick.
/// An epoch of 0 revokes that channel; nonzero epochs are exact uint64 values
/// in [1, 2^53-1] assigned independently per channel.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::EnableCommand::default())
  }
}

impl rosidl_runtime_rs::Message for EnableCommand {
  type RmwMsg = super::msg::rmw::EnableCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        session: msg.session,
        sequence: msg.sequence,
        swerve_epoch: msg.swerve_epoch,
        gimbal_epoch: msg.gimbal_epoch,
        arm_epoch: msg.arm_epoch,
        gantry_epoch: msg.gantry_epoch,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      session: msg.session,
      sequence: msg.sequence,
      swerve_epoch: msg.swerve_epoch,
      gimbal_epoch: msg.gimbal_epoch,
      arm_epoch: msg.arm_epoch,
      gantry_epoch: msg.gantry_epoch,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      session: msg.session,
      sequence: msg.sequence,
      swerve_epoch: msg.swerve_epoch,
      gimbal_epoch: msg.gimbal_epoch,
      arm_epoch: msg.arm_epoch,
      gantry_epoch: msg.gantry_epoch,
    }
  }
}


