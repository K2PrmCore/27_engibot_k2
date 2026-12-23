# swerve_vehicle_mhe

整车移动时域估计器按 20 个区间、21 个节点拟合最近的底盘运动。它是无 ROS 的 C++ 库，不加载控制器插件，也不写硬件。底盘上层在 [VehicleObserver](../../../../core/swerve/swerve_mpc_controller/src/vehicle_observer.cpp) 中采集输入，在 [Solver](../../../control/mpc/swerve/src/swerve_mpc_solver.cpp) 中消费估计。下层 MIT 的授权、时序和力矩接口保持原样。

## 与 ref 的关系

| ref 中的依据 | k2 中的处理 |
| --- | --- |
| `ros2_ws/src/robot_controller/model/swerve_mpc_codegen/vehicle_mhe_codegen.py` | 与 `new_model_ref/model/mhe_vehicle.py` 逐字节相同，`mhe_model.py` 去掉开头说明后同源。沿用联合车体、接触、八轴动力学、到达代价与约束。生成器改用 k2 参数和本机 acados v0.6.0 接口。 |
| `src/swerve/swerve_vehicle_mhe.cpp` 的辨识门控、窗口、求解与力矩积分 | [数学层](src/swerve_vehicle_mhe.cpp)保留这些步骤。独立观测采用更保守的整窗判定，防止仅一帧外部观测放开整个窗口。 |
| `src/swerve/swerve_mpc_controller.cpp` 和 `swerve_mpc_worker.cpp` | ref 在外部调度 MHE，旧内联摩擦估计关闭。k2 由实时采样端限频，窗口线程只取最新样本，省去一层转发。 |
| `src/swerve/swerve_ltv_torque_rti.cpp` 的外部估计入口 | 保留同半径的状态差值传递与可辨识参数掩码，接到 k2 的 15 状态预测分配器。两组惯量都沿用 MPC 标定。 |
| `new_model_ref/model/mhe_friction.py`、`friction_mhe_codegen.py`、`swerve_steer_friction_mhe.cpp` | 旧路径只估计转向摩擦。本包不生成、不运行该求解器。 |

ref 的 `robot_bringup/config/swerve_gimbal_arm_test.yaml` 和 `swerve_test.yaml` 打开整车 MHE，独立速度话题为空，IMU 加速度默认关闭。k2 默认连估计线程也关闭。同步单步观测器用 `ObserverBase::reset()` 与 `bool update(measurement, dt, estimate)`；轮速观测器自己持有历史，输出的 `estimate` 不承担输入历史。整车 MHE 的窗口、求解和输出时刻分离，使用强类型 `SwerveVehicleMhe::Sample → submit → try_get(Estimate &)`。实时撤销用 `invalidate()`，非实时重设先验用 `reset()`，停止时唤醒并回收线程。

## 数学量和来源

[生成器](generator/vehicle_mhe_codegen.py)与 [检查脚本](model/check_vehicle_mhe.py)读取共享的 [底盘物理参数与几何](../../../model/swerve/swerve_parameters.py)，不再导入 MPC 私有 `model/params.py`；MPC 专用参数布局、生成路径和求解选项留在 `lib/control/mpc/swerve/model/params.py`。同一次生成写入求解器及 `generated/swerve_vehicle_mhe/model.hpp`。以下下标都从 0 开始。

- 接地点近似取转向中心，顺序固定为 FL、RL、RR、FR。横纵半间距为 x=0.180 m、y=0.185 m。名义半径 0.065 m，质量 27.781566478551635 kg，绕 dummy_link 的偏航转动惯量 1.4235428583830672 kg·m²。后两者是锁定关节的整机先验。驱动、转向有效惯量初值为 0.006、0.02 kg·m²，摩擦初值沿用 k2。归一化向量开头的 40 和 2 只缩放优化变量。
- `x[0:15]` 依次为车体 vx、vy、wz，四轮角速度，四个展开的转向角，四个转向角速度。平移用 m/s，转角用 rad，角速度用 rad/s。`x[15:50]` 为窗口内恒定的 35 个归一化参数。参数顺序为质量、偏航惯量、轮半径、四个驱动惯量、驱动黏性、驱动库仑、转向惯量、转向黏性、转向库仑、驱动偏置、转向偏置。
- `u[0:30]` 为两组七维 Radau 配点变化率、八个转向状态变化率和八个接触扰动。关节力矩是已知数据。`p[0:8]` 放本区间结束时得到的驱动、转向平均力矩，`p[8]` 放实测区间秒数，`p[9:17]` 放 0.20 / 0.10 rad/s 摩擦过渡尺度，最后两项是纵向和横向接触刚度 500、1000 N/(m/s)，沿用 ref 待标定假设。
- 关节摩擦统一为 `b·ω + τc·tanh(ω/ωs) + τ0`。MHE 从实测力矩减摩擦和负载，MPC 在所需惯性力矩上加摩擦。转向动量用 Simpson 积分，角度用梯形积分。软滚动约束允许滑移。阶段残差 56 维，首节点额外加入 50 维到达先验，末节点 24 维。离散时间已写进 `p[8]`，acados 的单位网格和全 1 代价缩放避免再乘一遍 dt。
- 首节点仅约束 35 个参数，不把初始 15 个物理状态锁死。短窗用零时长、零额外观测权重补齐。全窗平移热启动，用下一最老状态和本次终端参数更新到达先验。SQP 最多 30 次迭代。至少两个有效节点、求解成功、12 个关节量的混合残差 RMS 小于 2、各项收敛残差与物理边界合格才发布有效结果。RMS 沿用 ref，不能解释为单一物理单位的误差。

## 采样、缺测与采纳

1. `read → update → write`。先走原来的命令、陀螺仪、转向角、转速、反馈年龄及故障检查。八轴都确认使能后才累积窗口。可选的 8 个 effort 排在原 30 个状态接口之后，与参考力矩组顺序一致。实机 `Hardware/hardware/src/devices/dm_motor_interface.cpp` 已把 TorqueFdb 乘带符号传动比变成关节 N·m。MuJoCo 的 `read_feedback` 读上一次物理子步的 `qfrc_applied`，它是实际施加值，不能视作真实电机传感器。两种路径都不回填 MPC 命令。
2. 以稳态时钟标记这次控制器读取时刻。硬件接口没有逐轴力矩采样时间，读数带有反馈年龄和采样延迟。快速循环累加梯形积分，两个被消费样本的积分差除以实际时差，得到截至当前样本的区间平均力矩。100 Hz 是提交频率上限，MHE 使用实际时间差。缺少力矩时降低动力学权重并冻结所有参数，保留运动测量和滚动残差。
3. 独立速度只接受显式配置的 `geometry_msgs/msg/TwistStamped`，内容为 dummy_link 下的 vx、vy、wz。加速度开关只适用于已去重力、与底盘对齐且协方差有效的 IMU。两者都要求 `frame_id=dummy_link` 和新鲜的 ROS 采集时间，接收时换算到稳态时钟，默认最长 30 ms。仿真 IMU 把线加速度协方差首项置为 −1，故不采用。默认没有外部速度，不读仿真位姿。配置者需确认传感器独立性，不能接命令或同源轮式里程计。
4. 满窗并具备完整力矩输入后，转向各轴需通过四参数信息矩阵的最小特征值门槛。轮半径还需要独立运动观测和纵向激励，车体质量与偏航惯量还需要转动激励，驱动轴参数还需独立观测、转动和本轴激励。未通过的量锁在到达先验，不传给 MPC。无独立测量仍可估计运动状态和有充分激励的转向参数。
5. MHE 在线程内用 SCHED_OTHER 和不低于 10 的 nice 值执行。实时侧只尝试写入单个待处理样本，MPC 线程只尝试读取结果，均不等待 MHE。代次、Manager 会话、授权、模式、有效观测来源改变，或失能、超过 0.1 s 的样本间隔、重新激活时清窗。求解失败丢弃热启动，重新以当前实测值起窗。撤销会使未完成的旧结果作废。诊断每两秒报告 enabled、corrections、status、valid、age_s、identified、applied、parameters。−1 表示暂无结果，−100 表示工作线程异常，−101 表示未能降低调度优先级。
6. 同一会话内只采纳不晚于本次 MPC 输入且足够新的估计，默认最长 0.2 s。用同一个采纳半径分别计算当前和估计时刻的编码器反解，向当前状态叠加估计相对旧测量的差值，角度差按 2π 取余。修正后状态写入 MPC 第 0 步 lbx 和 ubx。每个阶段的 47 维参数中，11–18 为偏置、19–26 为黏性、27–34 为库仑、46 为轮半径。质量、偏航惯量、两组轴惯量与折算惯量保留为估计器输出。下次求解没有合格估计就恢复原始滤波状态和名义参数。控制器写出前再次检查结果会话及年龄。已有 10 ms 首步有效期、跟踪反馈和功率保护始终优先。

## 生成和验证

源码已带 MHE 生成物。仅当目标目录尚不存在时执行生成命令。需要换模型时先另行保留上一套生成目录。脚本拒绝覆盖已有目录，只调用本地 `AcadosOcpSolver.generate`。CMake 直接选取求解器、离散模型和代价的 C 源码，不使用生成的主程序或 Makefile。

```bash
cd "$HOME/myk/27_engibot_k2"
source /opt/ros/humble/setup.bash
export ACADOS_SOURCE_DIR="$HOME/myk/deps/acados-v0.6.0"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH:-}"
py="$HOME/myk/.venvs/swerve-mpc/bin/python"
mhe=src/Controller/lib/estimation/mhe/swerve
if [ ! -e "$mhe/generated/swerve_vehicle_mhe" ]; then
    "$py" -B "$mhe/generator/vehicle_mhe_codegen.py"
fi
"$py" -B "$mhe/model/check_vehicle_mhe.py"
# roots 相对 WSL 工作区根，只列本次需要的包目录
roots=(
    src/RosInterface/input_interface
    src/Controller/common/controller_base
    src/Controller/common/operator_command
    src/Controller/lib/control/engibot_control
    src/Controller/lib/estimation/mhe/swerve
    src/Controller/lib/control/mpc/swerve
    src/Controller/core/swerve/swerve_mit_controller
    src/Controller/core/swerve/swerve_mpc_controller
)
colcon build --base-paths "${roots[@]}" --packages-up-to swerve_mpc_controller \
    --cmake-clean-cache --cmake-args -DACADOS_SOURCE_DIR="$ACADOS_SOURCE_DIR"
source install/setup.bash
```

求解耗时、辨识精度和跟踪效果需要在各自目标平台运行后判定。

### 仿真开关

先按 [整机说明](../../../../../../simulation/mujoco/README.md)构建并加载仿真工作区。在与硬件隔离的仿真 ROS 域内执行，以下两个终端使用同一域。默认关闭时不追加 `mhe:=true`。打开后使用 [示例配置](../../../../core/swerve/swerve_mpc_controller/config/mhe.yaml)。观察模式只设置 `mhe.enabled=true` 并让 `mhe.apply_corrections=false`。无力矩状态的配置可设 `mhe.use_effort=false`。开关和接口在 configure 阶段读取，改动后重新加载控制器。

```bash
# 终端 A，整机正式操作入口启用 MHE
ros2 launch engibot_mujoco simulation.launch.py model:=robot controllers:=true mhe:=true operator:=true
# 终端 B，按整机说明观察正式命令、使能与诊断
ros2 topic echo /robot/command --once
ros2 topic echo /robot/enable --once
```

在 A 启动后按 [整机说明](../../../../../../simulation/mujoco/README.md)的正式操作入口授权：默认 `gamepad_input` 在中立状态按一次 A，或 ET08 先居中 SD2 释放再居中 SD1 使能；Manager 只有在显式授权后才发布非零通道 epoch 的 `/robot/command` 与 `/robot/enable`，链上八轴确认使能后 MHE 才开始累积窗口。旧的独立调试入口和话题已移除，不能再直接写目标或使能。检查 A 的诊断，静止时预期可以有 `applied=1` 而 `parameters=0`；按 B（或 ET08 切回 SD2 释放）撤销授权后，Manager 两路 epoch 归零，确认不再采纳旧窗口。停止输入或退出 A。该示例只用于仿真，实机默认关闭修正。
