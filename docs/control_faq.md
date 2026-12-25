# 控制架构答疑备忘（2026-12-26 实车联调期间整理）

来源：联合 bringup 调试期间的口头答疑，按主题整理。流水账见 worklog/2026-12-26.md（A-01~A-22）。
附件（图/录波）放 docs/attachments/，不入 git（见 .gitignore）。

## 1. update_rate 125 是什么？为什么从 250 降？

`robot_controllers.yaml` 的 `update_rate: 125` 是 **controller_manager 的总节拍**：swerve/gantry/shooter
三个控制器 + 硬件读写（CAN 收发）全跑在这一个 8ms 循环里。250→125 是整闸降，不是只降底盘。

- 降的原因：250Hz（4ms 拍）下 MPC 单次求解占掉大半拍，隔拍读到过期解，控制器反复退 Disabled。
- 影响：CAN 总线流量减半（正面）；MPC horizon N=12/dt=10ms 与 MHE N=8 等算法参数不变；底盘手感无感知。
- 遗留：上装在 frog 上是 1000Hz（龙门）/250Hz（发射），合并后都为 125Hz，高速动作是否够频待评估（见第 2 条）。
- Manager（输入仲裁节点）发 /robot/control 是独立的 20ms 定时器 = 50Hz，与 125Hz 是两层。

## 2. "单管理器"指什么？

指 **ros2_control 的 controller_manager**（ros2_control_node 进程），不是 engibot_manager（输入仲裁节点）。
现在架构：一个 controller_manager 装全部 4 个控制器 + 全部 CAN 总线读写，共享同一节拍和 8ms 时间预算。
"拆独立管理器" = 上装拆出去单独一个 controller_manager 跑 250~500Hz：代价是双实例、CPU 增加、
硬件接口按总线切分、bringup 复杂度翻倍；够用就不拆。

## 3. 达妙反馈帧状态位与故障处理（A-21 FD 实测 + 官方文档核对）

- 反馈帧 D[0] = ERR(高4位) | ID低4位(低4位)。
- ERR 码表：0=失能、1=使能、8=超压、9=欠压、A=过流、B=MOS过温、C=线圈过温、D=通讯丢失、E=过载。
- LED：绿常亮=使能、红常亮=失能、**红闪=故障锁存**。
- D 态（掉线保护）触发：使能后命令流中断超时（TIMEOUT 寄存器 9，1 单位=50µs，实测阈值 0.1~0.3s）。
  D 态下使能帧/MIT 帧全部无效，唯一恢复 = 0xFB 清错帧 → 再使能（官方规定流程）。
- 驱动实现：使能跃迁前自动发 4 周期清错帧（A-22）；健康电机收清错帧为空操作。
- 官方建议 ESC_ID < 16（避免与错误码混淆）：上装 0x11~0x13 不满足，但驱动按位拆解不受影响，暂不重刷。
- 遗留矛盾：失能帧流期间上装报 ERR=1（官方 1=使能），该批次固件行为存疑，A-17 方案（驱动不读状态位、
  error_label 按使能意图生成）绕开了此问题。
- 底盘（S 系列）与上装（J 系列）固件对反馈状态的处理有差异，标定结论不可直接互推。

## 4. 底盘绿灯、上装红灯的架构差异（A-17 根因）

底盘 swerve 是"命令即真理"：无条件写 enable=true + MIT 帧，不读反馈状态，反馈错解也死不了。
上装 gantry/shooter 走 MechanismControllerBase 状态机（Disabled→确认失能→Enabling→反馈确认→Running），
状态翻转依赖驱动导出的 error_label。固件反馈状态位错位解读 → 状态机死锁只发失能帧。
修复：驱动 error_label 改按使能意图生成（不读反馈），基类逻辑未动。

## 5. chassis_imu 还有用吗？

有用，与云台无关。它只发布 /chassis/imu 的 yaw 角速度，唯一订阅方是 swerve_controller，
喂给 MPC/MHE 做车体旋转量测（launch 里 gimbal_yaw_joint 传空串跳过云台扣除）。
关掉 use_imu 系统能跑但旋转工况下估计精度下降。别关。

## 6. MPC/MHE 改了什么、为什么？

- MHE 窗口 N=20→8：N=20+压缩单次 104~127ms，超过 0.1s 样本间隔上限 → 窗口每次重置、valid 恒 0
  （等于模块不存在）。缩窗后 34.3ms 稳定滑动，bench 897/900 有效。实时性换精度。
- MPC 参数固化：Js=0.0009、b=0.006、τc=0.13、τ0=0.017 用实测覆盖默认值。原模型"又弱又重"是错的
  → 10Hz 自激振荡；固化后模型=实车，MPC 不依赖 MHE 也能跑对。
- 底盘控制器：exact_rest（松杆 MIT 保持+阻尼回零）、转向轴 MIT、过期解斜坡衰减
  （solution_timeout 0.12s / tracking 0.025s / rampdown 0.1s）、250→125Hz。
- acados 求解设置（SQP_RTI / HPIPM PARTIAL_CONDENSING cond_N=4 / 力矩限 10/1.8）从未动过。

## 7. 重力补偿：机械臂和 shooter 一样吗？

不一样。机械臂 = Pinocchio computeGeneralizedGravity 完整动力学（连杆惯量来自 engibot_arm_dynamic.urdf），
全关节每周期持续前馈；shooter = 单关节余弦近似 τ = pitch_cos_gravity_torque × cos(θ)，系数当前 0.0
（未标定），yaw 移除云台后不受重力不用补。pitch 轴近似单摆，不需要上 Pinocchio，标定系数即可
（与零点标定同一批活）。

## 8. pitch 相关的三个旋钮（已踩过的坑）

- 上下反向：`engibot_description/urdf/control/joint_interfaces.xacro` 各 motor_joint 的 direction（±1）。
- 灵敏度：`shooter_controller/config/shooter_controller.yaml` 的 max_pitch_rate / max_yaw_rate（满杆 rad/s）。
- 单方向动 = 零点未标 + pitch_limits 钳位：原始角在限位窗外时只放行朝窗方向。当前限位临时放开 ±π
  （A-18），**零点标定后必须把窄限位写回**。

## 9. 测数据→绘图的标准环节

雏形已存在：`report_2026-12-25_mpc_mhe/ANALYSIS_METHOD.md`（五步闭环 playbook）+
`tools/swerve_rec.py`（rclpy 落盘 CSV）+ plot_*.py（matplotlib）。约定：每次修错/调参新建
`report_<日期>_<主题>/`（data/ + figures/ + README 结论段），图和 CSV 不入 git（.gitignore 已含
report_* 的对应目录），结论写进 worklog。

## 10. 重启时序坑（A-19 补记）

旧 launch 优雅退出慢，kill 后 sleep 几秒就起新的，新 controller_manager 会绑到还没死透的旧
robot_state_publisher 的 /robot_description（旧 URDF）→ 改动看似不生效。
正确姿势：kill 后轮询等进程清零（remaining=0）再 start_robot.sh。

## 11. 手柄行为要点

- BEITONG A2 空闲几分钟休眠，休眠后接收器不上报事件（遥测"假离线"），按任意键唤醒。
- 接收器两种 USB 模式：20bc:5037（DInput，轴序不兼容）↔ 045e:028e（XInput，正常），组合键切换，
  必须停在 XInput。
- 场景切换 = 虚拟档位 + 上升沿：**只在 armed + 在线会话内生效**，未使能时按十字键被吞。
  左=底盘、右=龙门、下=发射、上=Arm。
- 使能条件：两杆回中、扳机 0、无阻挡键时按 A；B 撤授权全车松力矩。

## 12. 启停

- 前台（推荐日常）：`./scripts/bringup/start_robot.sh`，Ctrl+C 优雅退出并自动逐电机发失能帧
  （第一轮优雅退，连按两轮强杀，强杀保证不了失能帧）。
- 后台：`bg` + `stop`。日志 /tmp/robot_launch.log（前台 tee 落盘，断 ssh 不丢）。
