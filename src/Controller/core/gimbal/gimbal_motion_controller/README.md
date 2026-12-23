# gimbal_motion_controller

云台 MIT 下层的相对 yaw 角速度上层参考控制器。

## 结构

- `GimbalMotionController` 派生自 `engibot_controller::MotionControllerBase<GimbalMotionSpec>`。
- `gimbal_motion_spec.hpp` 内嵌 `GimbalMotionSpec::Target`（`yaw_rate`、命令接收时间 `received_at`）与 `GimbalMotionSpec::Reference`（同字段）；槽位布局来自 [gimbal_reference.hpp](../gimbal_mit_controller/include/gimbal_mit_controller/gimbal_reference.hpp)：`count = 5`，槽 0 为 `gimbal_yaw_joint/velocity`，槽 1/2 为 `command_received_sec`/`command_received_nsec`，槽 3 为 `reference_sequence`，槽 4 为 `enable_epoch`；通道为 `Channel::Gimbal`，释放策略为 `ZeroFrameContinuous`。
- 不声明状态接口（`state_interface_configuration()` 为 `NONE`）；不订阅 `/robot/enable`，电机授权由下层 MIT 控制器独立处理。

## 每拍流程

1. 基类 `MotionControllerBase::update()` 是唯一 `final` 入口：读取一次 `/robot/command` 快照，按 `Channel::Gimbal` 取 `epoch` 与 `session` 并记录边界变化。
2. 过期快照或 `gimbal_epoch == 0` 时只调用 `on_invalid_command()`（本控制器无覆写）、按 `ZeroFrameContinuous` 写零帧并返回 OK，不进入模块阶段。
3. 边界或 Disabled 释放。有效 Hold 写零速、原时间戳和授权代次，Velocity 写非零手动角速度。
4. `compute_reference()` 把目标角速度限幅到 `[-max_yaw_rate, max_yaw_rate]` 并填写 `Reference`；有效零速保留原命令接收时间和代次。`GimbalMotionSpec::encode()` 写入速度与整秒/纳秒时间戳，基类统一校验有限性与精确整数转换后写 `reference_sequence` 和 `enable_epoch`。
5. 任意阶段失败或新会话/代次边界都按 `ZeroFrameContinuous` 写零速、零时间戳、`epoch=0` 的零帧并递增序号。正常提交最多到 `2^53-2`，最后一个精确序号预留给显式释放帧；未绑定时 `update()` 返回 `ERROR` 且不写槽。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mit_controller_name` | `gimbal_mit_controller` | 下层参考接口名前缀 |
| `operator_command_topic` | `/robot/command` | 操作命令话题 |
| `command_timeout_s` | `0.2` | 命令快照新鲜度时限，单位 s |
| `joint` | `gimbal_yaw_joint` | 下层关节名，用于生成速度槽名 |
| `max_yaw_rate` | `2.0` | 相对 yaw 角速度限幅，单位 rad/s，须有限正数且不大于 45.0 |

## 生命周期

- `configure_controller()` 读取参数并校验，参数或公共参数错误统一抛出 `std::invalid_argument`，由 `UpperControllerBase::on_configure()` 捕获、打印中文错误并返回 `ERROR`；随后 `set_reference_names()` 与 `configure_command_receiver()`。
- `UpperControllerBase` 与 `MotionControllerBase` 自动负责激活前解绑旧参考、清空命令通道并按名绑定 5 个参考接口（允许乱序，缺失、重复、多余或数量不符都使激活失败）；停用时先 `release_reference()` 写出释放帧，再解绑并清空命令通道快照；清理时释放命令接收器订阅。本控制器没有额外的激活/停用/清理空壳覆写。

返回 [Controller 说明](../../../README.md) · [下层控制器](../gimbal_mit_controller/README.md) · [控制器基类说明](../../../common/controller_base/README.md)
