# arm_motion_controller

机械臂上层运动参考控制器：解析操作意图并生成执行模式与关节参考帧。

## 结构与参考布局

- `ArmMotionController` 派生自 `engibot_controller::MotionControllerBase<ArmMotionSpec>`。
- `arm_motion_spec.hpp` 内嵌 `Target`（`execution_mode`、`joint_follow`、`CartesianTarget`）与 `Reference`（`MotionOutput` 帧 + `execution_mode`）；槽位布局来自 [arm_reference.hpp](../arm_mit_controller/include/arm_mit_controller/arm_reference.hpp)：`count = 15`，槽 0–11 按关节交错写 `position`/`velocity`，槽 12 为 `reference_sequence`，槽 13 为 `enable_epoch`，槽 14 为 `execution_mode`（0 释放、1 重力、2 跟踪、3 Hold 锁姿；旧值 4 非法）；通道为 `Channel::Arm`，释放策略为 `ClearSlots`。
- 状态接口使用 `engibot_controller::UpperJointStates<joint_count>` 统一绑定与读取 6 个关节 × 4 状态（`position`、`velocity`、`feedback_age`、`error_label`，共 24 个），读取时校验有限性、`0 <= feedback_age <= feedback_timeout_s` 和 `mit::is_valid_feedback_error_label(error_label)`；不再手写四状态槽位索引与 `0/1` 故障码魔数。

## 每拍流程

1. 基类 `update()` 统一读取一次 `/robot/command` 快照，按 `Channel::Arm` 取 `epoch`/`session`。过期或 `arm_epoch == 0` 时调用 `on_invalid_command()` 停止当前运动，再按 `ClearSlots` 把所有参考槽写 NaN 并返回 OK。
2. `read_target()` 只解析操作命令：`resolve_arm_mode()` 的结果映射为执行模式（`Teleop` → 跟踪 2；`IdleGravity` → 重力 1；`IdleLock` → 手动锁姿与空闲锁姿同发 Hold 3，非手动 Gravity 意图仍由 `resolve_arm_mode()` 判为 `IdleLock`）；仅 Teleop 复制六维臂 twist，JointFollow 使用独立关节快照；`Disabled`/`Unsupported` 及其他未知值打印限流告警并停止当前运动后返回 `false`。
3. `compute_reference()` 读取反馈并校验 `dt`。非跟踪模式先退出当前运动，再以当前实测位置、零速度填充合法帧（Hold 与 Gravity 每拍都发送实测角、零速）；笛卡尔模式在 `exported_reference_sequence() == -1` 或进入新 epoch 时退出旧运动并调用 `CartesianMotion::enter(state)`，随后 `update(state, target.cartesian, dt, output)`；失败时退出运动并返回 `false`。
4. `ArmMotionSpec::encode()` 写入十二个关节槽和 `execution_mode`；基类校验载荷有限性、精确 epoch 转换与序号容量，先写载荷、再写序号和代次。`ClearSlots` 释放不消耗序号，正常提交可到 `2^53-1`；序号耗尽返回 `ERROR` 并停止当前运动。
5. `on_reference_rejected()` 停止当前运动。`on_error()` 只调用 `on_deactivate()`，释放参考槽并停止运动，但保留命令接收器订阅，重激活后可直接恢复。

## 运动值类型

- `motion_types.hpp` 定义共享值类型 `MotionStatus`、`MotionState`、`MotionOutput`、`JointLimits` 及限值校验；输入按各自需要拆分为 `CartesianTarget`（末端线速度/角速度）与 `JointTrajectoryTarget`（目标关节位置、速度、采样时间和段时长），不再聚合为 `MotionTarget`。
- `CartesianMotion`：独立具体值类型，无虚基类与策略指针。`configure()` 校验末端连杆、增益、阻尼、软限位与速度限值，并预存硬限位、软限位上下界及逐轴有效速度上限（`min(URDF 最大速度, teleop_joint_velocity_limit)`）；`enter()` 由实测位置计算初始末端位姿；`update()` 用 Pinocchio 正运动学、`LOCAL_WORLD_ALIGNED` 空间雅可比与 `engibot_control::solve_dls_ik()` 做笛卡尔速度跟踪和软限位速度钳制；`exit()` 清 `pose_ready_`，退出后未重新 `enter()` 的 `update()` 返回 `false`。
- `JointTrajectoryMotion`：六轴共用时钟，支持中途换段，接入正式 Tracking 路径。

## 六轴绝对关节跟随

Manager 参数 `arm_tracking_mode` 默认为 `cartesian`。仅在 ET08 已授权且 SA=1、SC=1，或 Gamepad 已授权并有机械臂手动权时，才替换原遥操作意图。切换前让臂运动输入回中，切换时先发 Hold，回中后下一拍才进入新模式。操作臂不能独立授权，SD、B、掉线及原有跨设备仲裁不变。下列命令是独立选择，按需要执行其中一条。

```bash
ros2 param set /engibot_manager arm_tracking_mode joint_follow
ros2 param set /engibot_manager arm_tracking_mode hold
ros2 param set /engibot_manager arm_tracking_mode cartesian
```

- 输入为 `leader_topic`（默认 `/leader_joint_states`）上的 `sensor_msgs/msg/JointState`，SensorDataQoS，深度 1。`name` 恰含 `joint_1` 至 `joint_6` 各一次，按名称重排。`position` 是六轴绝对关节角（rad），`velocity` 是对应角速度（rad/s），不读 effort。发送端应先统一关节零点、方向及单位；这里不推断机械标定、不加相对偏置。
- `header.stamp` 必须为与控制机同步的 ROS 采样时间，非零且严格递增。重复、乱序不续时；时间回拨需重新配置订阅。按接收延迟折算为单调时间，`leader_timeout_s` 默认取公共 0.2 s。进入跟随或换代先锁姿，只接受切入后采样的新帧。跟随中保持提供新采样，建议周期短于段长。切出、过期、无效或不可达时丢弃本段并发 Hold，后续须有新鲜合法帧；全局撤权与执行臂反馈故障仍由原控制链处理。
- `ARM_JOINT_FOLLOW=3` 是 Manager 意图，映射至原 15 槽 `execution_mode=2`。首次接管及下层 `-1` 同步从实测位置和速度起步，初始加速度为零；正常换段继承上一拍解析位置、速度、加速度。每轴终点用操作臂位置和速度，终点加速度为零。`joint_follow_duration_s` 默认 0.1 s，六轴按控制周期共同推进；相同目标不重开计时，非零末速只输出一个端点采样，无续段则下一拍锁姿。
- `joint_follow_max_velocity` 沿用关节轨迹默认 0.5 rad/s，与模型和 `teleop_joint_velocity_limit` 逐轴取小。目标与实测角差超过一个段长可达行程（默认最多 0.05 rad）或整段位置、速度凸包细分后不能证明满足限值时，全组拒绝。即使小于 0.05 rad 也可能因峰速被拒。接管前应先对齐两臂。没有加速度测量、差分或物理设备驱动。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mit_controller_name` | `arm_mit_controller` | 下层参考接口名前缀 |
| `operator_command_topic` | `/robot/command` | 操作命令话题 |
| `command_timeout_s` | `0.2` | 命令快照新鲜度时限，单位 s |
| `joints` | 空 | 必须为 6 个关节名，按序对应 joint_1 至 joint_6 |
| `model_urdf_path` | 空，使用安装的 `engibot_description/urdf/engibot_arm_dynamic.urdf` | 机械臂 URDF 路径 |
| `dynamics_param_path` | 空，使用安装的 `arm_dynamics/config/engibot_arm_dynamic_config.yaml` | 动力学参数 YAML；旧别名 `dynamic_param_path` 在新名为空时生效 |
| `feedback_timeout_s` | `0.2` | 关节反馈年龄时限，单位 s |
| `tip_link` | `link_6` | 笛卡尔末端坐标系 |
| `teleop_dls_lambda` | `0.05` | DLS 阻尼系数 λ；平方项下限 `1e-6` |
| `teleop_position_gain` | `3.0` | 位置误差增益，1/s |
| `teleop_rotation_gain` | `3.0` | 姿态误差增益，1/s |
| `teleop_joint_velocity_limit` | `{2.0, 1.5, 2.0, 3.0, 3.0, 3.0}` | 六轴速度上限，rad/s |
| `soft_limit_margin` | `0.05` | 软限位裕量，rad |

## 生命周期与兼容性

- `UpperControllerBase::on_configure()` 捕获 `configure_controller()` 及 `configure_cartesian()` 抛出的 `std::invalid_argument`/`std::runtime_error`，统一打印中文错误并返回 `ERROR`；配置阶段不再混用返回码与内部 try-catch。
- 基类 `MotionControllerBase` 自动完成激活前参考槽解绑/清通道/重绑，激活失败回滚，停用先释放再解绑和清通道，清理时释放订阅；本控制器只保留 `bind_interfaces()` 绑定状态接口和笛卡尔运动生命周期管理，另在清理时释放操作臂订阅及缓冲。
- 已移除 `MotionStrategyBase`、`MotionTarget`、策略指针与 `strategies/` 旧路径；沿用参数名 `dynamics_param_path`（旧别名 `dynamic_param_path`）的优先级与默认路径。
- `/robot/command` 与 `/robot/enable` 字段不兼容旧版本，需整体重建并同时启动。

返回 [Controller 说明](../../../README.md) · [下层控制器](../arm_mit_controller/README.md) · [控制器基类说明](../../../common/controller_base/README.md)
