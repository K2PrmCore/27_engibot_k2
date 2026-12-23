# operator_command

控制器共享的两路正式接收流缓存与语义解析包。两路流各有独立订阅类与独立的普通序号基线，序号分别校验，不要求相等。

| 流 | 消息 | 订阅类 | 话题 |
| --- | --- | --- | --- |
| 操作意图 | `OperatorCommand` | `OperatorCommandReceiver` | `/robot/command`（仅上层控制器） |
| 电机授权 | `EnableCommand` | `EnableReceiver` | `/robot/enable`（仅 MIT 下层，四通道） |

两路消息均由 Manager 按 50 Hz 从同一仲裁快照发布，使用 `reliable` / `volatile`、深度 1。上层不订阅 `/robot/enable`，下层不订阅 `/robot/command` 也不解析原始意图。

## OperatorCommand 与 CommandCache

`OperatorCommand` 包含 `header`、`sequence`、`source`、四个手动选择标志（`swerve_manual_control`、`gimbal_manual_control`、`arm_manual_control`、`gantry_manual_control`）、机械臂意图模式、两路 twist、`gimbal_yaw_rate`、龙门无量纲比例 `gantry_vx_ratio`/`gantry_vy_ratio`、四通道代次（`swerve_epoch`、`gimbal_epoch`、`arm_epoch`、`gantry_epoch`）以及 `CHASSIS_*`/`ARM_*` 常量。

- `header.frame_id` 必须为 `engibot_manager/<session>`，会话为正整数；`sequence == 0` 或格式错误直接拒绝。
- 四通道代次精确范围为 `[0, 2^53-1]`；以 0 表示通道无授权或无新参考。
- 载荷校验 `message_payload_valid()` 检查：机械臂模式合法；`arm_manual_control` 与 `gantry_manual_control` 不能同时为真；全部 twist 与比例有限；龙门比例在 `[-1, 1]` 内；非手动龙门比例必须为零；非手动机械臂 twist 必须为零。载荷非法的帧在消费身份前拒绝。
- `CommandCache::accept()` 先校验身份与载荷，再经内部 `ChannelStreamCache` 检查会话/序号与四通道代次。重复、倒退、旧会话或格式错误帧直接拒绝且不刷新新鲜度；新会话重置序号基线但不得复用旧代次。身份合法的新会话/序号若携带越界或已撤销的旧通道代次，立即返回 `AcceptResult::Revoked` 并把缓存快照清空；否则写入定长 `CommandSnapshot` 并记录接收时间。
- `operator_command::ChannelStreamCache` 固定通道顺序为 Swerve、Gimbal、Arm、Gantry（`kChannelCount = 4`，`channel_index(Channel::Gantry) == 3`）。`CommandCache` 与 `EnableCache` 各自持有独立实例，互不影响。
- 共享 C++ 常量唯一来源在 `src/RosInterface/input_interface/include/input_interface/command_constants.hpp`（`kMaxExactInteger = 2^53-1`、`kArm*`）；`operator_command.hpp` 与 `manager_node.cpp` 用 `static_assert` 对照生成的 `OperatorCommand::ARM_*` 常量。

### 通道解析

- `resolve_swerve_mode(snapshot)` 仅在快照、授权、底盘手动权均有效时返回 Manual，否则 Disabled。
- `resolve_gimbal_mode(snapshot)` 授权有效时默认 Hold，只有手动非零角速度才进入 Velocity，撤权为 Disabled。
- `resolve_arm_mode(snapshot)`：快照无效或 `arm_epoch` 非精确非零时返回 `Disabled`；未手动选择或 `ARM_LOCK` 返回 `IdleLock`；`ARM_GRAVITY` 返回 `IdleGravity`；`ARM_TELEOP` 返回 `Teleop`；未知模式返回 `Unsupported`。上层机械臂把 `IdleLock` 统一映射为执行模式 3（Hold；手动 `ARM_LOCK` 与未手动空闲锁同码），`IdleGravity` 与 `Teleop` 分别映射执行模式 1（重力）、2（跟踪）；非手动 Gravity 意图仍由 `resolve_arm_mode()` 判为 `IdleLock`。
- `resolve_gantry_mode(snapshot)`：快照无效或 `gantry_epoch` 非精确非零时返回 `Disabled`；有效非零且非手动时返回 `Lock`，手动时返回 `Velocity`。Manager 在全局授权期间手动退出/重入/`SA=2` 时保持 `gantry_epoch` 非零；上层龙门按每轴限速把无量纲比例缩放为速度。
- `is_fresh(snapshot, now, timeout_s)` 检查有效标志、四通道代次精确范围、超时为正且接收时刻单调不晚于当前。
- 精确转换辅助：`to_exact_double(uint64_t, double&)` 与 `is_exact_nonnegative_integer(double, uint64_t&)`，只接受不超过 `2^53-1` 的整数。

## EnableReceiver / EnableCommand

`EnableCommand` 只有六个字段：`session`、`sequence`、`swerve_epoch`、`gimbal_epoch`、`arm_epoch`、`gantry_epoch`，不含运动、模式或手柄数据。`EnableReceiver` 接口：

- `configure(node, topic, Channel::Swerve | Channel::Gimbal | Channel::Arm | Channel::Gantry)`
- `reset()`、`clear()`
- `std::uint64_t read_epoch(steady_clock::time_point now, double timeout_s)`

`read_epoch()` 在实时更新路径上非阻塞且无动态分配（内部使用 `realtime_tools::RealtimeBuffer`），未授权、过期、撤销、非法或尚未收到时返回 0；话题回调在非实时上下文持锁校验并去重。

校验与失效行为：

- 要求 `session > 0`、`sequence > 0`；旧会话、重复或倒退序号直接拒绝且不刷新新鲜度。新会话重置序号基线，但已撤销的旧代次不能跨重启复用。
- 四个通道代次（含 `gantry_epoch`）都必须在 `[0, 2^53-1]` 内；相同非零代次配更大序号是合法心跳并刷新新鲜度；代次 0 表示该通道撤权。
- 身份合法但代次越界，或出现“非零且不大于已接受最大值且不等于当前代次”的已撤销旧代次时，立即撤销缓存授权（`AcceptResult::Revoked`）并消费该序号；之后必须使用新代次恢复。
- 撤权后旧代次不能重放恢复；云台首次选中后保代锁姿，底盘在同一次全局授权内撤选再选会分配新代次，上层与下层通过参考槽和授权流核对同一代次；机械臂离开 `SA=1` 后重入分配新 `arm_epoch`，而同一 `SA=1` 下 `SC=1/2 <-> SC=3` 交接保持已获 `arm_epoch` 与 `gantry_epoch` 不变。
- `read_epoch()` 对无效超时、过期或未来时间戳返回 0；重复合法心跳刷新新鲜度，坏帧或重放不刷新。超时与本地故障独立清零输出，不依赖单独收到 0 代次帧。
- 下层在任何非零使能前独立要求新鲜非零通道代次等于链式参考 `enable_epoch` 槽；缺授权、过期、撤权、换代或参考不匹配时清旧输出与缓存，换代当拍丢弃参考槽并失能一拍，避免旧授权配新参考或复用旧目标。

## 参考槽位与参数

- 云台 5 槽（`gimbal_reference.hpp`）：0 `gimbal_yaw_joint/velocity`，1 `command_received_sec`，2 `command_received_nsec`，3 `reference_sequence`，4 `enable_epoch`。
- 底盘 10 槽（`swerve_reference.hpp`）：0–7 驱动/转向力矩（顺序为左前、左后、右后、右前，驱动在前、转向在后），8 `reference_sequence`，9 `enable_epoch`。
- 机械臂 15 槽（`arm_reference.hpp`，`arm_reference::count == 15`）：0–11 按关节交错 position/velocity，12 `reference_sequence`，13 `enable_epoch`，14 `execution_mode`（0 释放、1 重力、2 跟踪、3 Hold 锁姿，手动锁与空闲锁同码，旧值 4 非法）；接口常量 `joint_count=6`、`sync_reference_sequence=-1`、`max_reference_sequence=2^53-1` 位于 `arm_controller_interface/arm_constants.hpp`，旧 `arm_reference.hpp` 仅作转发。三个参考头统一引用 `mit::reference_sequence_interface_name` 与 `mit::enable_epoch_interface_name`。
- 上层公共参数：`mit_controller_name`、`operator_command_topic`（默认 `/robot/command`）、`command_timeout_s`。
- 下层参数：`enable_topic`（默认 `/robot/enable`）、`command_timeout_s`（授权新鲜度）；`enable_timeout_s` 在机械臂和云台 MIT 中表示等待电机使能确认的超时，底盘 MIT 没有独立使能确认超时，另有 `feedback_timeout_s` 与 `reference_timeout_s`。下层不声明 `operator_command_topic`，不使用 `OperatorCommandReceiver`。

## 兼容性

消息字段与旧版本不兼容：`actuation_enabled` 与旧 `enable_epoch` 已移除，新增四通道代次与 `EnableCommand`。需要清理所选包 CMake 缓存并同时重建 `input_interface`、`operator_command`、Manager 及所有控制器，不能与新老二进制混跑。

返回 [Controller 说明](../../README.md)。
