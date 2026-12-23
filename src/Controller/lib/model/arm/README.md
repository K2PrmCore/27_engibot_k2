# arm_dynamics

六轴机械臂运动学与动力学实现，模型类 `ArmModel`（原 `ArmDynamicsModel`）同时实现 `engibot_control::KinematicsBase`
和 `engibot_control::DynamicsBase`（别名 `Kinematics`、`Dynamics`，同一物理量统一为 `JointVector`、
`Jacobian`、`Twist`，模型维度 `arm_model_dof = 6` 由 `kDof` 独立保存）。连杆惯量来自 URDF，
关节 `armature` 与摩擦参数来自 `initialize(..., dynamics_param_path, ...)` 指定的 YAML；模型始终使用
同一关节顺序，长度用 m、角度用 rad、时间用 s、力矩用 N·m。每个 `ArmModel` 实例独立保存自己的 Pinocchio `Model` 与 `Data` 缓存。

## 输入输出与参考系

| 接口 | 输入 | 输出 | 说明 |
| --- | --- | --- | --- |
| `compute_fk(q, frame_name, pose)` | `q` (rad) | `pose`（`base_link` 坐标系，m、旋转矩阵） | 支持模型中的 BODY/JOINT 帧，如 `link_6` |
| `compute_spatial_jacobian(q, frame_name, J)` | `q` (rad) | 6×6 几何雅可比 | `LOCAL_WORLD_ALIGNED`：前三行线速度 (m/s)，后三行角速度 (rad/s)，`V = J·dq` |
| `compute_gravity(q, g)` | `q` (rad) | `g` (N·m) | 重力矩 `g(q)`，不含 `armature` 动态项与摩擦 |
| `compute_rnea(q, dq, ddq, tau)` | `q`、`dq`、`ddq` | `tau` (N·m) | 逆动力学 `τ = M(q)·ddq + c(q,dq) + g(q) + armature·ddq`，不含独立摩擦 |
| `compute_forward_dynamics(q, dq, tau, ddq)` | `q`、`dq`、`tau` | `ddq` (rad/s²) | 与 `compute_rnea` 互逆；基于 Pinocchio ABA，包含同一 `armature` 与重力，不再叠加第二次重力或摩擦 |
| `compute_friction(dq, tau_f, velocity_deadband=1e-4)` | `dq` (rad/s)、死区 (rad/s) | `tau_f` (N·m) | `τ_f = fv·dq + fc·tanh(dq/max(v,1e-6)) + fo`，独立于 RNEA |

所有模型相关接口在未初始化、输入非有限或计算出现非有限值时返回 `false`，并把对应输出清零
（`compute_fk` 返回单位位姿）；未知帧名返回 `false`。成功初始化前不得把输出当作有效结果。

DLS 不再挂在模型接口上：`engibot_control/kinematics/inverse/dls_ik.hpp` 的
`engibot_control::solve_dls_ik(J, V_cmd, lambda, dq)` 独立解 `dq = Jᵀ(JJᵀ + λ²I)⁻¹V_cmd`，
阻尼下限 `1e-6`，仅依赖矩阵与速度，不读取模型状态；对非法 `J`、`V_cmd`、`lambda`（负数或非有限，含平方溢出）
返回 `false` 并清零。

## 计算力矩控制律

计算力矩律已迁到 `engibot_control/control/computed_torque/computed_torque_law.hpp`，通过
`DynamicsBase<JointVector>` 与模板参数 `JointVector` 隔离具体模型，不再依赖 `ArmModel` 或 Pinocchio：

```text
ddq_cmd = ddq_ref + kp * (q_ref - q) + kd * (dq_ref - dq)
tau     = dynamics.compute_rnea(q, dq, ddq_cmd)
```

- `engibot_control::ComputedTorqueState<JointVector>` 持有 `q`、`dq`；`ComputedTorqueReference<JointVector>` 持有
  `q_ref`、`dq_ref`、`ddq_ref`；`ComputedTorqueGains<JointVector>` 持有对角增益 `kp` (1/s²)、`kd` (1/s)，
  `ComputedTorqueOutput<JointVector>` 持有 `tau` (N·m)。
- 控制律只持有 `DynamicsBase<JointVector> &` 与增益，无历史状态，也不提供默认使能；`compute` 要求 `dt` 为有限正数，
  输入或增益非有限、RNEA 失败时返回 `false` 并清零 `output.tau`。
- RNEA 已含重力与惯性、科氏项，不另加摩擦；需要摩擦前馈时由上层单独调用 `compute_friction`。
- 该控制律仅供算法调用，未接入现有 MIT 下发控制律、节点路由或执行模式时序；接入时由上层决定
  参考有效性、使能、限幅与错误处理。

## 包位置

本包位于 `lib/model/arm/`，保留 ament 包名 `arm_dynamics` 与配置安装路径 `share/arm_dynamics/config`。
