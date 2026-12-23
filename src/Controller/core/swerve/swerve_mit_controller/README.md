# swerve_mit_controller

底盘八轴 MIT 力矩下层执行控制器（四驱动 + 四转向作为一个整体处理）。

## 结构与参考布局

- 实现 `engibot_controller::MitControllerBase<swerve_reference::joint_count, SwerveReference>`，`SwerveReference` 只保存八轴 `effort` 数组；`MitControllerBase` 负责授权更新、单拍顺序、参考槽清理与写失败清零，本模块负责使能专用反馈、力矩输出与参考缓存规则。
- [swerve_reference.hpp](include/swerve_mit_controller/swerve_reference.hpp) 是上下层共享契约：`joint_names` 固定八轴顺序（驱动按左前、左后、右后、右前；转向同序），`effort(i)` 为 0..7，`reference_sequence = 8`，`enable_epoch = 9`，`count = 10`。`names()` 统一引用 `engibot_controller::mit` 的共享序号/代次接口名常量，不再硬编码字符串。
- 状态接口只读取 `feedback_age` 与 `error_label`（共享 `enable_state_interface_names`）；命令接口仍使用完整 6 项表，但控制器只写 `enable` 与 `effort`，`position`/`velocity`/`kp`/`kd` 保持零默认值。软件跟踪增益留在上层 `swerve_mpc_controller` 及其配置中。

## 正式链与行为

- 仅订阅 `enable_topic`（默认 `/robot/enable`）的 `Channel::Swerve` 授权流，`command_timeout_s` 检查授权新鲜度；不声明 `operator_command_topic`，不订阅 `/robot/command` 或任何私有调试话题。
- 参考缓存只接受当前有效授权代次下的完整力矩帧：序号严格递增、八轴力矩全部有限，`reference_timeout_s` 检查缓存新鲜度。`enable_epoch` 槽必须等于授权代次；错代帧清缓存并丢槽但不改动当前授权轮次的序号水位；显式 0 代次释放清缓存并在合法递增正序号时推进水位。只有新授权代次或重激活才重置水位。
- 授权边界、撤权、超时、故障或反馈无效时整组清零输出并回 `Disable`；八轴反馈全部确认使能后 `Apply` 输出缓存力矩，任一轴未确认则整组 `Hold` 请求使能且零力矩。无独立使能确认超时（`enable_timeout_s` 不使用）。
- 授权更换当拍丢弃同拍参考并失能一拍；写命令失败时通过 `on_command_error()` 清参考槽与缓存并调用 `reset_authorization()`，下一拍从失能边界重新开始。`static_assert` 核对固定关节名表长度与关节数一致。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `joints` | `swerve_reference::joint_names` | 必须与固定八轴表逐项一致 |
| `enable_topic` | `/robot/enable` | 授权话题 |
| `command_timeout_s` | `0.2` | 授权新鲜度时限，单位 s |
| `reference_timeout_s` | `0.2` | 缓存参考有效时限，单位 s |
| `feedback_timeout_s` | `0.1` | 反馈年龄时限，单位 s |

`configure_controller()` 校验关节表与超时参数、清理缓存与授权状态并创建 `EnableReceiver`；出错时打印中文错误并返回 `ERROR`。

返回 [Controller 说明](../../../README.md) · [上层控制器](../swerve_mpc_controller/README.md) · [控制器基类说明](../../../common/controller_base/README.md)
