# gimbal_mit_controller

云台 yaw 关节单轴 MIT 下层执行控制器。

## 结构与参考布局

- 实现 `engibot_controller::MitControllerBase<gimbal_reference::joint_count, GimbalReference>`，其中 `GimbalReference` 只保存 `std::array<double, 1> velocity`。`MitControllerBase` 负责授权更新、单拍顺序与写失败清零；本模块负责参考缓存、使能握手、`cleared_at_` 门槛和 `mit_kd` 增益。
- [gimbal_reference.hpp](include/gimbal_mit_controller/gimbal_reference.hpp) 定义 5 个链式槽位：`velocity`（0）、`command_received_sec`（1）、`command_received_nsec`（2）、`reference_sequence`（3）、`enable_epoch`（4）；`names()` 统一引用 `engibot_controller::mit` 的 `reference_sequence_interface_name` 与 `enable_epoch_interface_name`。
- 命令接口使用共享 6 项表（position/velocity/effort/kp/kd/enable），状态接口使用共享 5 项表（position/velocity/effort/feedback_age/error_label）。

## 授权、反馈与输出

- 仅订阅正式授权话题 `enable_topic`（默认 `/robot/enable`），经 `operator_command::EnableReceiver` 取 `Channel::Gimbal` 授权，`command_timeout_s` 检查授权新鲜度；不同时订阅 `/robot/command` 或解析操作意图，也不声明 `operator_command_topic`。
- 参考有效需同时满足：当前链式参考帧的 `enable_epoch` 等于授权代次、序号严格递增、速度有限且在 `[-45, 45]` rad/s 内、命令接收时间戳合法且晚于 `cleared_at_`，并在 `reference_timeout_s_` 与 `command_timeout_s_` 两个时限内保持。
- 反馈校验使用 `mit::read_feedback()` 读取完整五状态；反馈失效或故障时清输出并回 `Disable`，`fault` 与反馈无效分别记录日志。使能握手为三态：等待硬件失能确认（`Disabled`）→ 请求使能 `Hold`（位置取实测、速度与增益为 0、enable=1）→ 确认后 `Apply` 默认保持，首次有效零速锁存实测角，持续零速不重锁。非零速度改用 kp=0 和 mit_kd，回中重新锁姿。`enable_timeout_s` 是等待使能确认的超时。
- 显式 0 代次释放、错代参考、序号重复/回退、超时和故障均按 `MitControllerBase` 边界规则丢槽并失能；序号水位 `sequence_watermark_` 只由世代变化或重激活重置，旧参考不能重放恢复。普通 `Disable` 也走完整零命令写入检查，写失败时清全部输出并调用 `on_command_error()`（`discard_command()` + `reset_authorization()`）。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `joint` | `gimbal_yaw_joint` | 控制关节名 |
| `enable_topic` | `/robot/enable` | 授权话题 |
| `command_timeout_s` | `0.2` | 授权新鲜度与原始命令接收时间时限，单位 s |
| `reference_timeout_s` | `0.2` | 缓存参考有效时限，单位 s |
| `feedback_timeout_s` | `0.1` | 电机反馈年龄时限，单位 s |
| `enable_timeout_s` | `0.2` | 等待电机使能确认的超时，单位 s |
| `mit_kp` | 20.0 | 仅位置保持生效，来自 ref debug_swerve_ekf_arm.yaml:87–89，待实机核验 |
| `mit_kd` | 读取安装的 `engibot_controller_base/config/mit_gains.yaml` 中 `gimbal_mit_controller/mit_kd` | 速度阻尼增益，协议范围 `[0, 5]` |

`configure_controller()` 在配置期初始化并重置参考缓存、授权状态与序号水位，随后创建 `EnableReceiver` 订阅；失败时打印中文错误并返回 `ERROR`。

返回 [Controller 说明](../../../README.md) · [上层控制器](../gimbal_motion_controller/README.md) · [控制器基类说明](../../../common/controller_base/README.md)
