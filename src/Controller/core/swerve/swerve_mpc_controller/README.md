# swerve_mpc_controller

底盘八轴链式 MIT 力矩接口的预测上层控制器。

## 结构与参考布局

- `SwerveMpcController` 派生自 `engibot_controller::MotionControllerBase<SwerveMotionSpec>`；`SwerveMotionSpec` 内嵌 `Target`（车体系请求速度 `requested`）与 `Reference`（`JointValues effort`）。槽位布局来自 [swerve_reference.hpp](../swerve_mit_controller/include/swerve_mit_controller/swerve_reference.hpp)：10 槽（槽 0–7 力矩，槽 8 `reference_sequence`，槽 9 `enable_epoch`）；释放策略为 `ZeroFrameOnExit`。
- 状态接口按名字绑定：8 个驱动/转向 `velocity`、4 个转向 `position`、8 个 `feedback_age`、8 个 `error_label`（共 28 个）；开启可选 MHE 且 `mhe.use_effort=true` 时追加 8 个 `effort`（共 36 个）。绑定允许乱序，缺失、重复、多余或数量不符使激活失败。

## 每拍流程

1. 基类 `update()` 读取一次 `/robot/command` 快照，按 `Channel::Swerve` 取 `epoch`/`session`。过期或 `swerve_epoch == 0` 时调用 `on_invalid_command()`（转 `invalidate_input()`）并按 `ZeroFrameOnExit` 释放活动参考。
2. 按授权和手动权接收 dummy_link 车体系 vx、vy、wz。
3. 读取车体 IMU 和八轴反馈，按 max_wz 限幅后提交 MPC，保留异步代次和 MHE 时效校验。实机使用 chassis_imu，仿真直接使用仿真发布器。
4. 输入非法（模式禁用、IMU/反馈/状态无效、`compute_target()` 失败等）调用 `invalidate_input()`：连续无效拍最多推进一次 generation；仅等待求解结果或结果过期时返回 `false`，不调用 `invalidate_input()`，保留待处理任务。`on_reference_exit()` 在活动跟踪退出时执行 `observer_->invalidate()`。
5. 释放协议：`ZeroFrameOnExit` 仅当退出的是活动跟踪帧时写一次零力矩、`epoch=0` 帧并递增序号，激活/停用/等待阶段不额外写释放帧；正常提交最多到 `2^53-2`，最后精确序号预留给释放帧。
6. 生命周期由基类自动完成激活前参考解绑/清通道/重绑、停用先释放再解绑清通道与清理时释放命令订阅；本控制器 `activate_controller()` 绑定状态接口、复位求解器/结果缓冲/IMU、启动可选 MHE 与工作线程，`deactivate_controller()` 停止线程并清状态，`cleanup_controller()` 释放 IMU 订阅、观测器与求解器。

## 算法与包边界

- swerve_mode_target.hpp 只校验车体系请求并限制偏航速度。
- 同步轮速观测器在 `engibot_control/estimation/wheel/wheel_observer.hpp`：`update()` 校验输入与历史，`next` 状态须全部有限（`all_finite(WheelState)`），失败时清输出且不推进历史；驱动轮速 5 ms 低通、转向角按 pi 解缠、实时轮半径缩放，MHE 修正不污染实测历史。
- 数学求解器、acados 模型、生成器与生成源码位于独立 `SHARED` 包 `lib/control/mpc/swerve`（`swerve_mpc_solver`），`Solver::compute()` 返回 `bool`，原始状态码由 `SolverDiagnostics` 输出；`tracking_effort()` 是纯函数，`age_s` 是首个预测步内的计划年龄而非控制周期。
- `VehicleObserver` 与 `SwerveVehicleMhe` 保持异步边界：实时侧 `sample()` 非阻塞提交，工作线程 `stage()`/`try_get()` 取结果并写入求解器参数；MHE 窗口不强行套同步观测器基类，实时路径不加锁等待。

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mit_controller_name` | `swerve_mit_controller` | 下层参考接口名前缀 |
| `operator_command_topic` | `/robot/command` | 操作命令话题 |
| `command_timeout_s` | `0.2` | 命令快照新鲜度时限，单位 s |
| `imu_topic` | `/chassis/imu` | IMU 角速度话题，不得为空 |
| `imu_timeout_s` | `0.1` | IMU 新鲜度时限，单位 s |
| `feedback_timeout_s` | `0.1` | 八轴反馈年龄时限，单位 s |
| `solution_timeout_s` | `prediction_dt`（0.010） | 求解结果与首步有效时限，单位 s，须为正且不超过首个预测步长 |
| `power_limit_w` | `292.0` | 跟踪功率上限，单位 W |
| max_wz | 5.0 | 车体转向上限 rad/s |
| `drive_kd` / `steer_kp` / `steer_kd` | `{0.4,...}` / `{3.5,2,2,2}` / `{0.1,...}` | 四轮初始跟踪增益 |
| `mhe.enabled`、`mhe.apply_corrections`、`mhe.use_effort`、`mhe.use_imu_acceleration`、`mhe.body_velocity_topic`、`mhe.rate_hz`、`mhe.timeout_s`、`mhe.observation_timeout_s` | 见 `config/mhe.yaml` 与代码默认值 | 可选整车 MHE 开关与观测参数 |

`configure_controller()` 校验参数与模式目标配置、创建求解器与可选 `VehicleObserver`、设置参考名并配置命令接收器与 IMU 订阅；参数错误统一抛出 `std::invalid_argument`，由 `UpperControllerBase::on_configure()` 打印中文错误并返回 `ERROR`。

返回 [Controller 说明](../../../README.md) · [下层控制器](../swerve_mit_controller/README.md) · [控制器基类说明](../../../common/controller_base/README.md)
