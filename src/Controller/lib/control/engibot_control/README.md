# 算法接口与单关节控制

`engibot_control` 的公开头文件位于 `include/engibot_control/`，按职责分为 `control/`、`trajectory/`、`kinematics/`、`dynamics/`、`estimation/` 等目录；`model/arm` 的实现与估计器 MHE 分别由独立包 `arm_dynamics`、`swerve_vehicle_mhe` 提供。`CMakeLists.txt` 通过 `ament_cmake` 把 `include/` 整体安装到 `include/engibot_control/`。除 `kinematics/inverse/dls_ik.hpp` 使用 Eigen 头文件外，其余控制、轨迹、观测和接口头文件只使用 C++17 标准库且不依赖 ROS；PID、状态反馈、轨迹和观测器不引入 Pinocchio 或 acados。历史样本仍保存在 `reference/src/Controller/lib/control/algorithm_base_sample/`，不参与正式构建。

## 正式头与参数

| 头文件 | 内容 | 参数、输入与单位 |
| --- | --- | --- |
| `engibot_control/control/control_law_base.hpp` | `ControlLawBase<State, Reference, Output, Context...>` | 通用控制律基类；`compute(state, reference, context..., dt, output)` 统一返回 `bool` 表示本拍成功 |
| `engibot_control/control/joint_control_law.hpp` | `JointState{q, omega}`、`JointReference{q}`、`JointOutput{tau}`、`JointControlLaw` | q rad，omega rad/s，tau N·m；`JointControlLaw` 继承 `ControlLawBase<JointState, JointReference, JointOutput>`，增加 `reset()` |
| `engibot_control/control/pid/joint_pid.hpp` | `JointPid(kp, ki, kd, integral_limit)` | kp N·m/rad，ki N·m/(rad·s)，kd N·m·s/rad，integral_limit rad·s（须有限且非负；非法时 `compute` 返回 false） |
| `engibot_control/control/state_feedback/joint_state_feedback.hpp` | `JointStateFeedback(kq, k_omega)` | kq N·m/rad，k_omega N·m·s/rad；给定增益，可来自本包 LQR 或外部 LQR 设计 |
| `engibot_control/control/state_feedback/joint_lqr.hpp` | `HorizontalJointModel{h, a, c, d}`、`make_horizontal_joint_model(J, b, dt, model)`、`JointLqrConfig{q_angle, q_omega, R, max_iterations, tolerance}`、`JointLqrGain{kq, k_omega}`、`solve_joint_lqr(model, config, gain)` | J kg·m²，b N·m·s/rad（b >= 0），dt s；h s，a 无量纲，c rad/(N·m)，d rad/(s·N·m)；增益 kq N·m/rad，k_omega N·m·s/rad |
| `engibot_control/control/computed_torque/computed_torque_law.hpp` | 模板 `ComputedTorqueState/Reference/Gains/Output<JointVector>`、`ComputedTorqueLaw<JointVector>` | 通过 `DynamicsBase<JointVector>` 与必要类型隔离具体模型；`tau = RNEA(q, dq, ddq_ref + kp·(q_ref - q) + kd·(dq_ref - dq))` |
| `engibot_control/control/mpc/swerve/swerve_types.hpp` | `ModuleValues`、`JointValues`、`BodyVelocity`、`Feedback`、`module_count`、`joint_count`、`kPi` | 底盘各算法共享的轻量输入输出类型；求解器实现位于独立包 `lib/control/mpc/swerve` |
| `engibot_control/trajectory/trajectory_base.hpp` | `TrajectoryPoint`、`TrajectoryBase::set_trajectory(start, goal, duration_s)`、`sample(time_s, point) const` | 标量五次段查询接口，SI 单位 |
| `engibot_control/trajectory/quintic/quintic_trajectory.hpp` | `QuinticTrajectory : TrajectoryBase` | 起终点静止/起速起加速度段；`set_trajectory` 失败清段，`sample` 越界保持端点 |
| `engibot_control/kinematics/kinematics_base.hpp` | `KinematicsBase<JointVector, Pose, Jacobian>` | 只保留 FK 与空间雅可比；坐标系沿用 base_link / `LOCAL_WORLD_ALIGNED` |
| `engibot_control/kinematics/inverse/dls_ik.hpp` | `solve_dls_ik(J, V_cmd, lambda, dq_out)` | 阻尼最小二乘 `dq = Jᵀ(JJᵀ + λ²I)⁻¹V_cmd`，阻尼平方项 λ² 下限为 `1e-6`（对应等效阻尼系数 λ 下限 `1e-3`）；需要 Eigen 头文件 |
| `engibot_control/dynamics/dynamics_base.hpp` | `DynamicsBase<JointVector>` | 重力、RNEA、正动力学与独立摩擦接口 |
| `engibot_control/estimation/observer_base.hpp` | `ObserverBase<Measurement, Estimate>` | 同步观测器 `reset()` 与 `bool update(measurement, dt, estimate)`；观测器自己持有输入历史 |
| `engibot_control/estimation/wheel/wheel_observer.hpp` | `WheelState`、`WheelObserver : ObserverBase<Feedback, WheelState>` | 轮速低通与转向角解缠；输入、半径、周期或下一状态非有限时拒绝且不推进历史，输出不承担输入历史，复位清内部历史，MHE 修正不污染实测历史 |

## 调用约定

- 控制律统一采用 `bool compute(state, reference, context..., dt, output)`；`dt` 单位为 s。返回值只表示本拍结果是否可用：`true` 时调用者可以读取本拍输出，`false` 时不得把输出当作有效控制量。有效输入算出零输出时仍返回 `true`，与失败可区分。失败时具体副作用按算法分别定义，不把各算法历史策略强行统一：
  - `JointPid`、`JointStateFeedback`、`ComputedTorqueLaw` 失败时清输出为 0；`JointPid` 拒绝无效输入/失败时不提交候选积分、不改变既有积分，后两者无历史状态。`JointStateFeedback` 的 `reset()` 不改变任何量；PID 的 `reset()` 清积分但保留增益。
  - `WheelObserver::update` 失败时清输出且不推进内部滤波/解缠历史；只有显式 `reset()` 清内部历史。`WheelObserver` 的输出缓冲区不携带历史，连续更新可使用不同输出对象。
  - `Solver::compute` 的失败分为两类：目标速度/控制周期非有限或非正，以及观测器拒绝反馈/半径的**非法输入**会调用 `Solver::reset()`，清 pending 估计、恢复标称参数、清 `use`、清已接受计划和偏移、复位观察器历史与 acados primal；进入求解后的**数值求解/结果校验失败**只调用 `OCP(_acados_reset)` 保留已接受的物理输入、观察器历史、参数修正和 `use` 记录，不执行完整 `reset()`。两类失败都清 `solution` 并返回 `false`；4 参 `compute` 只返回 bool，带 `SolverDiagnostics &` 的重载把原始 acados 状态码写入 `solver_status`（非法输入为 `-1`）。对具有物理意义的状态不强行套用同一复位实现。
  - `tracking_effort` 在无效 `age_s`、任一轴计算无效或功率限制失败时统一清空 `effort`；内部局部结果仅在全部校验与功率处理成功后一次提交，成功时的数值计算与直接写入相同。
  - `QuinticTrajectory::set_trajectory` 失败清空旧段；`sample` 查询失败时不修改 `point` 并保留当前段，成功时写回该时刻结果。`solve_dls_ik` 失败清空 `dq_out`。
- PID 每拍先算候选积分 `candidate = I + (r - q)·dt`，再限制在 `±integral_limit` 内并算 `tau = kp·(r - q) + ki·I - kd·omega`。只有输入有效、`integral_limit` 有限且非负、`error` 与 `candidate` 均有限（在 `clamp` 之前检查）且 `tau` 有限时才提交积分并写输出；负或非有限的 `integral_limit` 与候选积分非有限都在 `clamp` 前被拒绝，失败清输出且积分保持原值。`reset()` 只清积分，保留增益；每个实例拥有自己的积分。速度项直接用实测 `omega` 负反馈，不对误差求导。
- 状态反馈无历史：`tau = kq·(r - q) - k_omega·omega`；`reset()` 不改变任何量。`JointStateFeedback` 接受调用者给定的增益，既可用本包 `solve_joint_lqr` 在配置期求出的增益，也可用外部 LQR 设计提供的增益；手填增益若未经 LQR 设计，只称给定增益状态反馈，不能称为 LQR 增益。
- LQR 只在配置期求解，没有 `compute`，绝不在控制周期迭代；配置期离散 LQR 依赖采样周期：`make_horizontal_joint_model` 用采样周期 `dt` 建立模型，`solve_joint_lqr` 据此求解增益，运行期传给 `compute` 的 `dt` 不会重新求增益。模型是水平单关节 `J·qdd + b·qd = tau` 的精确零阶保持离散化，要求 `J > 0`、`b >= 0`、`dt > 0`，负阻尼在 `make_horizontal_joint_model` 中拒绝。令 `x = b·dt/J`，`f = (1 - exp(-x))/x`，`g = (1 - f)/x`，且 `f = 1 - x·g`；`|x| < 1e-3` 时用泰勒 `g = 1/2 - x/6 + x²/24 - x³/120`、`f = 1 - x·g`（`x = 0` 时直接得极限 `f = 1`、`g = 1/2`），否则用 `expm1` 算 `f` 与 `g`，避免 `b` 趋近 0 时 `(dt - h)/b` 的相消误差。`a = exp(-x)`，`h = dt·f`，`c = dt²·g/J`，`d = dt·f/J`；`b = 0` 时 `a = 1`、`h = dt`、`c = dt²/(2J)`、`d = dt/J`。
  LQR 代价使用误差状态 `x_e = [q - r, omega]^T`（`r` 是目标角，`R` 是标量力矩权重，两者不同）：`sum (x_e^T Q x_e + R·tau^2)`，`Q = diag(q_angle, q_omega)`，`R > 0`；`q_angle`、`q_omega`、`R` 的单位分别为 1/rad²、s²/rad²、1/(N·m)²。`solve_joint_lqr` 从 `P0 = Q` 做有界固定点迭代求解 2×2 离散 Riccati 方程，对称矩阵 `P` 的最大元素变化 `<= tolerance` 视为收敛；收敛后再检查闭环 `A - B·K` 的二阶 Jury 稳定性条件。未收敛、模型或权重非法、闭环不稳定时返回 `false` 并清零 `gain`。返回的 `JointLqrGain{kq, k_omega}` 直接构造 `JointStateFeedback{gain.kq, gain.k_omega}`；外部 LQR 设计得到的增益也直接交给同一个 `JointStateFeedback`，不要求来自本包求解器。
- 五次段用 `set_trajectory(start, goal, duration_s)` 设置一次，之后按从段起点开始的 `time_s` 查询 `sample(time_s, point) const`；未设置、查询时间非有限或计算非有限返回 false 且保留调用前 `point`，越界 `time_s` 保持端点。
- `solve_dls_ik` 只依赖矩阵、速度和阻尼，阻尼平方项 λ² 下限 `1e-6`（等效阻尼系数 λ 下限 `1e-3`）；非法矩阵/速度/阻尼（包括平方溢出）返回 false 并清零 `dq_out`。`KinematicsBase` 只做 FK 与 `LOCAL_WORLD_ALIGNED` 空间雅可比；`ArmModel` 同时实现 `KinematicsBase` 与 `DynamicsBase`，保留 Pinocchio 配置和每个实例独立的 `pinocchio::Data` 缓存。
- 同步观测器 `WheelObserver` 完整持有滤波/解缠历史；`update(feedback, dt, estimate)` 校验有限反馈、正有限 `dt`、正有限半径与有限下一状态，成功返回 true 并写输出，失败返回 false、清输出且不推进历史。连续更新可传入不同输出对象，输出缓冲不携带输入历史；`reset()` 清内部历史，下一次更新按首拍直接赋值。`SwerveVehicleMhe` 是异步边界，仍保持 `submit/try_get`、线程、时间戳和代次语义，不套同步 `ObserverBase`。

## 实际调用

控制器长期持有同一个算法实例，通过 `JointControlLaw &` 用同一个调用点驱动 PID 或状态反馈；每拍传入实际 `dt`。上层只提交有效参考：仅当 `compute` 返回 `true` 时把 `output.tau` 提交为力矩参考；使能由下层 Controller 独立处理，上层不负责最终硬件使能。

```cpp
#include "engibot_control/control/pid/joint_pid.hpp"
#include "engibot_control/control/state_feedback/joint_state_feedback.hpp"

bool step_joint(
    engibot_control::JointControlLaw & law, const engibot_control::JointState & state,
    const engibot_control::JointReference & reference, double dt, double & tau_cmd)
{
    engibot_control::JointOutput output{};
    if (!law.compute(state, reference, dt, output)) {
        tau_cmd = 0.0;
        return false;
    }
    tau_cmd = output.tau;
    return true;
}

// 构造一次并长期持有，PID 与状态反馈共用 step_joint 同一个调用点：
// engibot_control::JointPid pid{4.0, 10.0, 1.0, 0.03};
// engibot_control::JointStateFeedback feedback{4.0, 1.0};
// step_joint(pid, state, reference, dt, tau_cmd);
// step_joint(feedback, state, reference, dt, tau_cmd);
// 需要清历史时调用 law.reset()。
```

LQR 在配置期求出增益后交给同一个状态反馈类，外部 LQR 增益也可直接构造 `JointStateFeedback`：

```cpp
#include "engibot_control/control/state_feedback/joint_lqr.hpp"
#include "engibot_control/control/state_feedback/joint_state_feedback.hpp"

bool configure_lqr(engibot_control::JointLqrGain & gain)
{
    using namespace engibot_control;
    HorizontalJointModel model;
    if (!make_horizontal_joint_model(0.2, 0.15, 0.04, model)) {
        return false;
    }
    const JointLqrConfig config{24.0, 0.5, 0.8};  // Q = diag(24, 0.5), R = 0.8
    return solve_joint_lqr(model, config, gain);
}

// 配置期成功后构造一次：
// engibot_control::JointStateFeedback feedback{gain.kq, gain.k_omega};
// 运行期每拍只调用 step_joint(feedback, state, reference, dt, tau_cmd)。
// 外部 LQR 设计得到的 (kq, k_omega) 也可直接这样构造 JointStateFeedback。
```

## 手算核对

取 `state = {q = 0.5 rad, omega = 0.2 rad/s}`，`reference = {q = 1.0 rad}`，`dt = 0.04 s`，误差 `r - q = 1.0 - 0.5 = 0.5 rad`。

PID 取 `kp = 4, ki = 10, kd = 1, integral_limit = 0.03 rad·s`；状态反馈取 `kq = 4, k_omega = 1`。

| 输入顺序 | PID 的 I（rad·s） | PID 的 tau（N·m） | 状态反馈的 tau（N·m） |
| --- | --- | --- | --- |
| 第 1 拍 | 0 + 0.5·0.04 = 0.02 | 4·0.5 + 10·0.02 - 1·0.2 = 2.0 | 4·0.5 - 1·0.2 = 1.8 |
| 插入 dt = 0 | 保持 0.02 | 返回 false，清为 0 | 返回 false，清为 0 |
| 第 2 拍 | 0.02 + 0.02 = 0.04，限至 0.03 | 4·0.5 + 10·0.03 - 1·0.2 = 2.1 | 1.8 |
| 各自 reset 后重放第 1 拍 | 0 + 0.02 = 0.02 | 2.0 | 1.8 |

刚 `reset()` 后取 `q = r = 1.0 rad, omega = 0`，两种算法都返回 `true` 且 `tau = 0`；反向误差 `e = -0.5 rad` 时 PID 积分依次为 `-0.02`、限幅后的 `-0.03`，`tau` 依次为 `-2.4`、`-2.5 N·m`。负或非有限的 `integral_limit` 在进入 `clamp` 前被拒绝，输出清为 0。

LQR 取 `J = 0.2 kg·m²`，`b = 0.15 N·m·s/rad`，`dt = 0.04 s`（`x = b·dt/J = 0.03`）：

- `a = exp(-0.03) = 0.970445533548508`
- `h = 0.0394059552686558 s`
- `c = 0.00396029820896157 rad/(N·m)`
- `d = 0.197029776343279 rad/(s·N·m)`

当 `b = 0` 时 `a = 1`、`h = 0.04 s`、`c = 0.004 rad/(N·m)`、`d = 0.2 rad/(s·N·m)`；当 `b = 1e-10` 时 `h = 0.0399999999996 s`、`c = 0.00399999999997333 rad/(N·m)`、`d = 0.199999999998 rad/(s·N·m)`，连续趋于 `b = 0` 的极限而不是出现负系数。

取 `Q = diag(24, 0.5)`、`R = 0.8`，迭代收敛到
`P ≈ [[197.11203564, 21.96038812], [21.96038812, 6.42866623]]`，
`K = (R + B^T P B)^-1 B^T P A ≈ (4.69899712, 1.39371481) N·m/rad, N·m·s/rad`。
闭环 `A - B·K` 的特征值约为 `0.8386164 ± 0.1048286i`，模 `0.8451429 < 1`。
对固定目标角 `r = 1.0 rad`，误差状态 `x_e = [q - r, omega] = [-0.5, 0.2]`，把该增益交给 `JointStateFeedback` 得到
`tau ≈ 4.69899712·0.5 - 1.39371481·0.2 = 2.0707556 N·m`。
