# swerve_mpc_solver

底盘预测分配器的数学求解器实现、acados 模型与生成源码。本包不依赖 ROS 控制器，只依赖 [engibot_control](../../engibot_control/README.md)（控制律基类、共享底盘类型与轮速观测器）和 [swerve_vehicle_mhe](../../../estimation/mhe/swerve/README.md)（估计数据结构与共享几何常量）。

## 目录

| 路径 | 内容 |
| --- | --- |
| `include/swerve_mpc_solver/swerve_mpc_solver.hpp` | `Solver`、`Solution`、`TrackingGains`、`SolverDiagnostics`、`tracking_effort()` 公共接口 |
| `src/swerve_mpc_solver.cpp` | 求解器实现；`compute()` 返回 `bool`，acados 原始状态码通过 `SolverDiagnostics` 独立输出；非法输入调用完整 `Solver::reset()`，数值求解失败只复位 acados 原始解 |
| `model/params.py`、`model/controller_core.py` | MPC 参数布局、求解选项、运动学与测量/预测数学实现；共享物理量、几何与时限取自 `lib/model/swerve/swerve_parameters.py` |
| `model/check_generated_geometry.py`、`model/test_cost_scaling.py` | 离线几何与代价检查、模型/Python 路径回归检查 |
| `generator/acados_codegen.py` | acados 代码生成器；生成的 C/JSON 放在 `generated/` |
| `generated/swerve_predictive_allocator/` | 原样迁移的生成 C/H 与 JSON，不重新生成、不改数值；只修正指向迁移前目录的路径元数据 |

## 接口与构建

`Solver` 实现 `VelocityControlLaw = engibot_control::ControlLawBase<Feedback, BodyVelocity, Solution>`，`compute(feedback, target_velocity, control_dt, solution)` 返回本拍是否成功；带 `SolverDiagnostics &` 的重载保留 acados 原始状态码（成功为 `0`，非法输入为 `-1`）。`tracking_effort()` 是纯函数：按计划年龄 `age_s`（单位 s，位于首个预测步 `[0, prediction_dt]` 内，不是控制周期 `dt`）做首步插值与力矩上限、功率守护。

`Solver` 以 `SHARED` 库形式构建，与 `arm_dynamics`、`swerve_vehicle_mhe` 保持相同的安装与导出方式：安装 `ARCHIVE`/`LIBRARY` 到 `lib`、`RUNTIME` 到 `bin`，使用 `ament_export_targets(export_swerve_mpc_solver HAS_LIBRARY_TARGET)` 并导出 `engibot_control` 与 `swerve_vehicle_mhe`。这样控制器插件共享同一份 acados 全局符号，避免静态库重复链接。

`generated/swerve_predictive_allocator/` 由 CMake 直接读取 JSON 中的求解器名并编译固定源码集合，不依赖旧 Makefile 的工作区路径；`model/params.py` 相对包根解析 `GENERATED_DIR`，生成器运行时把 `model/` 加入 Python 导入路径。`model/params.py` 从 `lib/model/swerve/swerve_parameters.py` 导入共享几何、动力学、`PREDICTION_DT` 与限值，MHE 生成器与检查脚本读取同一共享模块，不合并两套模型。

本包只负责数学求解器与生成物，不包含模式决策、ROS 接收、线程调度或授权协议。返回 [Controller 说明](../../../../README.md)。
