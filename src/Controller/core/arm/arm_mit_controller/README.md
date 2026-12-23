# arm_mit_controller

机械臂六轴 MIT 下层执行控制器。

## 结构与参考布局

- `ArmMitController` 公开派生自 `engibot_controller::MitControllerBase<joint_count, ArmReference>`；`ArmReference` 保存本拍执行状态与该拍目标。
- 基类持有 `joints_`、`enable_receiver_`、三个超时成员、`sequence_watermark_` 及 `reset_sequence_watermark()`、`reset_authorization()`，并负责单拍顺序：授权边界 → 参考 → 反馈 → 使能 → 命令 → 写入。派生实现六个钩子：`on_authorization_boundary()`、`read_reference()`、`read_feedback()`、`update_enable()`、`compute_commands()`、`on_command_error()`，并覆写整组校验后写入的 `write_commands()`。
- [arm_reference.hpp](include/arm_mit_controller/arm_reference.hpp) 定义 15 槽共享布局：槽 0–11 按关节交错 `position`/`velocity`，槽 12 `reference_sequence`，槽 13 `enable_epoch`，槽 14 `execution_mode`（0 释放控制字、1 重力、2 跟踪、3 锁姿；4 及以上为非法值）；槽数常量名为 `arm_reference::count`。`names()` 统一引用 `engibot_controller::mit` 的共享序号/代次接口名常量。
- 接口常量 `joint_count=6`、`sync_reference_sequence=-1`、`max_reference_sequence=2^53-1` 位于 `arm_controller_interface/arm_constants.hpp`，旧 `arm_controller_interface/arm_reference.hpp` 只做转发。
- [arm_control_law.hpp](include/arm_mit_controller/arm_control_law.hpp) 与 `src/arm_control_law.cpp` 的 `ArmControlLaw` 用单个 `switch` 按 Gravity、Tracking、Hold 三态生成 MIT 命令；释放不生成阻抗命令。重力补偿仍由 `ArmModel::compute_gravity` 经 `gravity_scale_` 缩放，Tracking 只叠加原重力前馈，不使用 RNEA。`locking_kp`/`locking_kd` 参数名为 YAML 兼容保留，配置给 Hold 状态使用；Gravity 固定 `kp=0`、只用 `gravity_kd`。

## 正式链与授权

- 仅通过 `operator_command::EnableReceiver` 订阅 `enable_topic`（默认 `/robot/enable`）的 `Channel::Arm` 授权，`command_timeout_s` 检查授权新鲜度；不订阅 `/robot/command` 或解析操作意图，也不声明 `operator_command_topic`。
- 读取六轴参考帧时先校验链式模式、槽位数、`execution_mode` 范围（0–3）与精确代次；错代帧清目标并使能状态，但不修改当前授权代的序号水位、电机故障锁存或跟踪阻塞。`execution_mode = 0` 是显式释放编码，只丢弃目标/使能状态，并在合法递增正序号时推进水位，不解除电机故障或跟踪阻塞。
- 序号水位规则：正常序号为正整数 `1..2^53-1`；重复、回退或非法序号帧不会使能或刷新目标。`-1` 是上层请求下层从实测状态重新同步的标志（跟踪入口会发出）。
- 电机级故障（反馈无效或电机故障、已确认轴掉使能、使能确认超时）整组清零并使能状态失能，锁存 `motor_fault_latched_`；只有 `/robot/enable` 真正新的非零 `arm_epoch` 边界才能清除该锁存。模式变化、错代引用、同代心跳恢复、同一实例 `reset_controller()` 或生命周期重入都不能绕过；新代边界清零后按匹配新帧、反馈和确认执行。
- 跟踪入口执行双 `-1` 握手：首次进入跟踪的请求帧发 `-1` 并保留当前实际状态，首个实际 Apply 跟踪帧以实测位置、零速度作为种子并再次发 `-1`，下一有效帧才跟踪；种子帧不能重放为跟踪目标。
- 跟踪目标缺失/超时或序号回退会置 `tracking_blocked_` 并回退 Hold；跟踪越限帧和残帧消耗序号、不刷新缓存、不解除阻塞，缓存仍新鲜时沿用旧目标，过期才退锁，序号回退立即退锁。同代只有严格递增、完整合法的 Hold 或 Gravity 能解除跟踪阻塞；连续 Track、`-1`、Release、错代、重放、废弃值 4、NaN 均无权解除。
- 锁姿锁点只在首次实际 Apply Hold 当拍从实测角捕获；连续 Hold（包括手动/空闲交权、参考断流及恢复）保持同一锁点；离开锁姿后再进入 Hold 或彻底失能后再次执行时重新捕获当拍实测角。`mit::Action::Hold` 仅用于等待电机使能确认，只置 `enable`；真正 Apply Hold 才输出锁姿增益。Disable、计算失败或写入失败整帧清零。
- 反馈读取六轴完整反馈（position/velocity/effort/feedback_age/error_label），逐轴确认使能；任一轴反馈无效或故障整组清零，已确认轴掉使能置 `enable_lost` 并锁存故障。`enable_timeout_s` 是等待六轴全确认的时限。
- `on_authorization_boundary()` 对新授权代次清除故障/跟踪阻塞并重置序号水位；对同一授权的临时失效/恢复仅清槽失能，保留水位与两类锁存。`on_command_error()` 只失能并清输出，保留当前序号水位与授权状态供恢复。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `joints` | 空 | 必须为 6 个非空且不重复的关节名 |
| `enable_topic` | `/robot/enable` | 授权话题 |
| `command_timeout_s` | `0.2` | 授权新鲜度时限，单位 s |
| `reference_timeout_s` | `0.2` | 缓存参考与目标保持时限，单位 s |
| `feedback_timeout_s` | `0.1` | 反馈年龄时限，单位 s |
| `enable_timeout_s` | `0.2` | 等待六轴使能确认的超时，单位 s |
| `gravity_scale` | 空（回退读取旧名 `gravity_gains`） | 六轴重力前馈比例；`gravity_gains` 为旧别名 |
| `locking_kp` / `locking_kd` | 读取安装的 `engibot_controller_base/config/mit_gains.yaml` 中 `arm_mit_controller` 节 | Hold 状态 MIT 增益（参数名保留旧名以兼容 YAML） |
| `tracking_kp` / `tracking_kd` | 同上 | Tracking 状态 MIT 增益 |
| `gravity_kd` | 同上 | Gravity 状态阻尼增益，Gravity 固定 `kp=0` |
| `model_urdf_path` | 空，使用安装的 `engibot_description/urdf/engibot_arm_dynamic.urdf` | 重力模型 URDF |
| `dynamics_param_path` | 空，使用安装的 `arm_dynamics/config/engibot_arm_dynamic_config.yaml` | 动力学参数 YAML；旧别名 `gravity_model_path` |

`configure_controller()` 校验参数与六轴增益，初始化重力模型与 `EnableReceiver`；出错时打印中文错误并返回 `ERROR`。YAML 优先级保持：`dynamics_param_path` 优先于 `gravity_model_path`，`gravity_scale` 非空优先于 `gravity_gains`；显式 ROS 参数（含 0）优先于公共 `mit_gains.yaml` 默认值。

返回 [Controller 说明](../../../README.md) · [上层控制器](../arm_motion_controller/README.md) · [控制器基类说明](../../../common/controller_base/README.md)
