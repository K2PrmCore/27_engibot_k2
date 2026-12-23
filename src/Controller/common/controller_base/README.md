# engibot_controller_base

上层与下层控制器共用的基类、链式参考绑定和 MIT 接口工具包。除安装头文件外，本包还在 `share/engibot_controller_base/config/mit_gains.yaml` 安装 MIT 下层共享增益默认值。

## 目录与头文件

| 头文件 | 作用 |
| --- | --- |
| `lower_controller_base.hpp` | `LowerControllerBase`、`InterfaceLookup`、`find_unique_interface()`：下层链式控制器生命周期、导出参考槽存储与硬件命令清理 |
| `mit_controller_base.hpp` | `MitControllerBase<JointCount, ReferenceT>`：MIT 下层统一单拍调度、授权更新与错误清零 |
| `upper_controller_base.hpp` | `UpperControllerBase`：上层控制器生命周期编排与按名接口绑定工具 |
| `motion_controller_base.hpp` | `MotionControllerBase<MotionSpec>`、`ReferenceReleasePolicy`、`ReferenceWriteResult`：上层统一命令快照、参考槽绑定、整帧写入与释放协议 |
| `upper_joint_states.hpp` | `UpperJointStates<JointCount>`：上层四状态关节接口的公共绑定与读取 |
| `mit_joint_interfaces.hpp` | `engibot_controller::mit` 命名空间下的 MIT 关节接口名、索引绑定、命令写入与反馈校验工具 |
| `mit_gains.hpp` | `JointGains<JointCount>` 与从安装配置读取默认增益的 `load_gain_defaults()` |

## 下层基类

`LowerControllerBase` 派生自 `controller_interface::ChainableControllerInterface`，以 `final` 实现 `on_init`、`on_configure`、`on_activate`、`on_deactivate`、`on_cleanup`、`on_shutdown`、`on_error` 和 `update_reference_from_subscribers()`。派生需要实现参数声明、配置、激活、控制器复位、清理与 `reference_names()`，以及链式执行入口 `update_and_write_commands()`。`on_activate` 与 `on_deactivate` 统一清硬件命令、清导出参考槽并调用 `reset_controller()`；`on_cleanup` 先执行停用流程再调用 `cleanup_controller()`。`on_export_reference_interfaces()` 按 `reference_names()` 建立以控制器名为前缀的导出句柄，`clear_reference_slots()` 将全部导出槽写成 NaN，`clear_commands()` 默认把硬件命令清零。

`MitControllerBase<JointCount, ReferenceT>` 在其上补齐公共控制拍：

- 每拍先读 `EnableReceiver` 授权并计算 `Authorization{authorized, changed, epoch, new_generation}`；授权边界或未授权时先清导出参考槽，再调用 `on_authorization_boundary(now, authorization)`。
- 稳态授权下依次执行 `read_reference(now, authorization, reference)`、参考有效时 `read_feedback()`、`update_enable(now, reference_valid, feedback)`、`compute_commands(action, reference, feedback, dt, commands)` 与 `write_commands(commands)`。
- 任一计算或写入失败时调用 `clear_commands()` 与 `on_command_error(now)` 并返回 `ERROR`。
- 基类持有 `joints_`、`enable_receiver_`、`command_timeout_s_`、`feedback_timeout_s_`、`reference_timeout_s_`、`sequence_watermark_` 及 `reset_sequence_watermark()`、`reset_authorization()`；派生只实现六个纯虚钩子 `on_authorization_boundary`、`read_reference`、`read_feedback`、`update_enable`、`compute_commands`、`on_command_error`，可按需覆写 `write_commands()`。

## 上层基类与生命周期

`UpperControllerBase` 派生自 `controller_interface::ControllerInterface`，提供统一的生命周期顺序：

- `on_init()` 与 `on_configure()` 捕获 `std::exception`，打印中文 `RCLCPP_ERROR` 并返回 `ERROR`。派生 `declare_parameters()` 与 `configure_controller()` 通过抛出 `std::invalid_argument` 或 `std::runtime_error` 报告参数与配置错误。
- `on_activate()`：先 `clear_reference_slots()`，再调用 `prepare_activation()`；失败时再次清槽并返回 `ERROR`。随后调用 `activate_controller()`，若结果不是 `SUCCESS` 则调用 `on_activation_failed()` 并清槽，最后返回派生结果。
- `on_deactivate()`：先调用 `release_reference()`（此时参考仍处于绑定状态，可写出释放帧），再调用 `deactivate_controller()`，最后调用 `finish_deactivation()`。
- `on_cleanup()`：依次执行 `on_deactivate()`、`cleanup_controller()`、`finish_cleanup()`；`on_shutdown()` 与 `on_error()` 均转调 `on_cleanup()`。派生可覆写 `on_error()` 以保留订阅等资源。
- 受保护默认实现：`prepare_activation()` 返回 `true`，`activate_controller()` 返回 `SUCCESS`，`release_reference()` 为纯虚，其余钩子默认无动作。`bind_interface()` 按完整层级名查找唯一接口句柄，允许乱序，缺失或重名失败。

`MotionControllerBase<MotionSpec>` 以 `final` 实现生命周期编排与单拍入口：

- `prepare_activation()` 执行 `unbind_reference_interfaces()`、`clear_command_channel()` 和 `bind_reference_interfaces()`；`on_activation_failed()` 与 `finish_deactivation()` 解绑参考并清空命令通道快照（保留订阅）；`finish_cleanup()` 调用 `reset_command_channel()` 释放订阅。
- `update(time, period)` 先检查绑定状态与连续释放策略的序号容量，未绑定或容量耗尽时按协议释放并返回 `ERROR`；然后只读一次 `/robot/command` 快照，检查 `is_fresh()` 并按 `Spec::channel` 取得 `epoch` 和 `session`，记录 `boundary_changed`。`epoch == 0`（过期或零代次）时只调用 `on_invalid_command()`、`release_reference()` 并返回 `OK`，不进入模块阶段。
- 有效指令依次调用模块 `read_target(context, target)` 与 `compute_reference(context, target, reference)`，再交给 `commit_reference(reference, context.epoch)` 统一写入。`CommandContext` 含 `now`、`time`、`dt`、`snapshot`、`epoch`、`session`、`boundary_changed`。模块阶段返回 `false` 或提交失败时由基类按策略释放；提交失败还会调用 `on_reference_rejected()`，序号耗尽返回 `ERROR`。
- `MotionSpec` 需提供 `Target`、`Reference`、`Frame`、`reference_count`、`sequence_slot`、`epoch_slot`、`channel`、`release_policy`、`reference_names()` 与 `encode(reference, frame)`。
- 受保护工具：`declare_command_parameters()` 声明 `mit_controller_name`、`operator_command_topic`、`command_timeout_s`；`read_command_parameters(node)` 返回精确错因字符串；`configure_command_receiver(node)`；`set_reference_names()`；`bind_reference_interfaces()` / `unbind_reference_interfaces()`；`clear_command_channel()` / `reset_command_channel()`；`exported_reference_sequence()` 读取当前导出序号槽供模块检查 `-1` 重同步请求。

### 释放协议与写入校验

| 策略 | 行为 |
| --- | --- |
| `ClearSlots` | 所有槽写 NaN，不消耗序号；正常提交序号可到 `2^53-1` |
| `ZeroFrameContinuous` | 无有效参考的每一拍写零帧（`epoch=0`）并递增序号；保留最后一个精确序号用于释放，正常写入到 `2^53-2` |
| `ZeroFrameOnExit` | 仅活动参考退出时写一次零帧并递增序号，随后停止刷新；正常写入到 `2^53-2`；释放后调用 `on_reference_exit()` |

`valid_bound_slots()` 只检查绑定标志和接口数量；`commit_reference()` 先用 `to_exact_double()` 校验 `epoch`，再校验全部载荷槽有限、槽已绑定与序号容量，最后先写载荷槽、再写 `reference_sequence` 和 `enable_epoch`，成功后才递增序号并置活动标志。

## UpperJointStates

`UpperJointStates<JointCount>` 封装上层关节四状态接口：

- 标准字段顺序来自 `mit::upper_state_interface_names`：`position`、`velocity`、`feedback_age`、`error_label`。
- `state_names(joints)` / `append_state_names(joints, names)` 生成完整接口名，`joints` 类型为 `std::array<std::string, JointCount>`。
- `bind(interfaces, joints)` 校验句柄数量并按关节名和字段名绑定唯一接口；`unbind()` 解除绑定。类只保存 `std::array` 槽位索引，无动态分配，也不长期持有裸引用。
- `read(interfaces, timeout_s, positions, velocities)` 校验已绑定、接口数量、槽位范围、`timeout_s` 为正有限值、位置与速度有限、`0.0 <= feedback_age <= timeout_s` 且 `mit::is_valid_feedback_error_label(error_label)`；失败时不改写输出数组。

## MIT 公共工具

`mit_joint_interfaces.hpp` 在 `engibot_controller::mit` 中定义：

- 接口名表：`command_interface_names`（6 项）、`full_state_interface_names`（5 项）、`enable_state_interface_names`（2 项）、`upper_state_interface_names`（4 项）。
- 共享槽位名常量：`reference_sequence_interface_name`、`enable_epoch_interface_name`，供云台、机械臂与底盘参考头统一引用。
- 故障码常量：`feedback_disabled = 0.0`、`feedback_enabled = 1.0` 与 `is_valid_feedback_error_label(error_label)`。
- 数据结构与校验：`Joint`、`JointCommand`、`JointFeedback`、`FeedbackState`、`Action`，以及 `make_interface_configuration()`、`reset_joint_interfaces()`、`bind_joint_interfaces()`、`write_joint_command()`、`read_enable_feedback()`、`read_feedback()`、`is_fresh()`、`valid_interface_index()`。

`mit_gains.hpp` 提供 `JointGains<JointCount>` 与 `GainDefaults` / `load_gain_defaults(section)`，从安装目录的 `mit_gains.yaml` 读取各 MIT 下层的默认 kp/kd，并区分配置缺失与参数类型错误。

返回 [Controller 说明](../../README.md)。
