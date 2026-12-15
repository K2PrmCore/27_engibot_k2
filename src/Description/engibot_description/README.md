# Engibot 0920 R2 整机模型

`urdf/engobot_urdf.xacro` 是整机入口。三个后端共用 `geometry/swerve.xacro`、`geometry/gimbal.xacro` 和 `geometry/arm.xacro`。固定基座入口 `engibot_arm_dynamic.urdf.xacro` 和隔离测试入口 `engibot_arm_mujoco.urdf.xacro` 也使用这份 Arm。生成、编译、测试和仿真顺序见 [MuJoCo 说明](../../Hardware/mujoco/README.md)。

## 和 ref 的对应关系

对照目录为 `27_engibot_ref/ros2_ws/src`。以下 ref 的 Xacro 路径相对 `robot_description/urdf`。采用正式 `robot.urdf.xacro` 的连接关系和关节正向，尺寸、装配姿态与惯性来自 R2。ref 的 `robot_full_flow_gz.urdf.xacro` 另有 32 kg 验证底盘、0.18 m 云台挂高和指示件，均未引入。

| 组 | ref 依据 | k2 对应与差异 |
| --- | --- | --- |
| 车体 | `robot.urdf.xacro`、`swerve.xacro` | 单根 `dummy_link`。+X 前、+Y 左、+Z 上，候选车头取云台零角时的 J1 方向。原点同 CAD 总装原点，R2 轮轴高度相对它为 −62.3826894155 mm。 |
| 四驱 | `swerve.xacro`、`swerve_control.xacro` | `*_wheel_joint` → `*_wheel2steer_joint`，局部 +Y，零舵角正滚向 +X。左前、左后、右后、右前，can0 从站 01～04，声明速比 0.821。 |
| 四舵 | 同上 | `*_steer_joint` → `*_steer2dummy_joint`，+Z，正角向左。轮序同四驱，can0 从站 05～08。转向轴间距从 446 × 365 改为 360 × 370 mm。 |
| 云台 | `gimbal.xacro`、`gimbal_control.xacro` | `dummy_link → gimbal_yaw_joint → base_link`，原点重合，+Z。保留同位 `gimbal_yaw_link` 和其上 50 mm 的 `gimbal_imu_link`。从站 09，ref 在 can1，k2 沿用 can0。 |
| 六轴 | `arm.xacro`、`arm_control.xacro` | `joint_1…joint_6` 名称、转向、机械限位、速度和力矩限值不变。can1 从站 01～06。J1 在 R2 里已经是 −Z。 |
| 夹爪 | `arm.xacro`、`arm_control.xacro` | `gripper_joint/gripper_link` 对应 `effector_joint/effector`。实机保留 can1 从站 07 的连续轴。仿真与独立臂均固定在 `link_6` 原点。该帧并非夹爪尖端。 |

`control/joint_interfaces.xacro` 依次声明驱动和转向的四角前缀 `front_left, rear_left, rear_right, front_right`。它与 `swerve_mpc_controller/src/swerve_mpc_controller.cpp` 的顺序相同。以下原点均在父系，单位 mm，零姿正轴在 `dummy_link` 系表达，忽略 10⁻¹² 量级轴向残差。

| 轴 | ref 原点 | R2 原点 | 局部正轴 | 零姿正轴 | 范围 rad |
| --- | --- | --- | --- | --- | --- |
| J1 | (230, 0, 121.95) | (230, 0, 124.95) | −Z | −Z | [−3.1416, 3.1416] |
| J2 | (0.080243, 0, 90) | (0.08024334, 0, 90) | +Z | +Y | [−1.41, 1.27] |
| J3 | (−15.043, −349.68, 0) | (−15.042853, −349.676583, 0) | +Z | −Y | [−2.9, 0.19] |
| J4 | (0, 55.043, −0.3) | (−0.002849, 40, −0.3) | +Z | −Z | [−3.2, 3.2] |
| J5 | (0, 0.3, −333.32) | (≈0, 0.3, −332.997151) | +Z | −Y | [−3.1416, 3.1416] |
| J6 | (0, 0, −0.3) | (0, 0, −0.3) | +Z | +Z | [−3.2, 3.2] |

**装配姿态、数学零、编码器偏移分开处理。** 验收 JSON 的第一姿态采用四舵 (0.644883709, −0.925912618, 0.644883709, −0.925912618)，四轮及云台 0，手臂 (0, 0.0429928233, 0.0429216065, 0, −0.0046003376, 0) rad。原导出 J2≈3.141、J3≈1.571 rad 超限，R2 已反算零位变换。仿真按 ref 的 `robot_full_flow_gz.urdf.xacro` 与 `arm_identification_controller/config/arm_identification.yaml` 的六轴零目标启动，各轴 q=0。后舵及后轮只有外观复用时绕局部 Z 转 π，相应质心 X/Y 与惯量 XZ/YZ 变号，关节轴和零角保持不变。

## 实机电机坐标与标定

实机的 16 轴按 ref 的正式 `robot.urdf.xacro` 及其 `arm_control.xacro`、`swerve_control.xacro`、`gimbal_control.xacro` 展开结果配置。ref 的 `damiao_socketcan_hardware/xacro/damiao_macro.xacro` 默认 `direction=1`、`gear_ratio=1.0`、`zero_offset_rad=0.0`，仅 J1 和四驱分别覆盖方向和速比。方向取自电机配置，与 URDF 关节轴分开。

| k2 关节 | 总线 | 从站 / 主站 ID（十六进制） | direction | gear_ratio | zero_offset_rad | position_continuous |
| --- | --- | --- | ---: | ---: | ---: | --- |
| 四驱 `*_wheel2steer_joint` | can0 | 01～04 / 11～14 | +1 | 0.821 | 0 | true |
| 四舵 `*_steer2dummy_joint` | can0 | 05～08 / 15～18 | +1 | 1 | 0 | true |
| 云台 `gimbal_yaw_joint` | can0 | 09 / 19 | +1 | 1 | 0 | true |
| `joint_1` | can1 | 01 / 11 | −1 | 1 | 0 | false |
| `joint_2`～`joint_6` | can1 | 02～06 / 12～16 | +1 | 1 | 0 | false |
| 夹爪 `effector_joint` | can1 | 07 / 17 | +1 | 1 | 0 | true |

在 `urdf/control/joint_interfaces.xacro` 的对应 `xacro:motor_joint` 上按轴填写参数。机械臂的实机默认值由 `urdf/control/hardware_control.xacro` 传入，保留仿真宏原有参数。实机 `HardwareInterface::on_init` 用系统参数补充关节未配置的项，逐关节配置优先。若三项映射参数都缺省，驱动按正向、单位速比和零偏 0 直传，缺省 `position_continuous` 时保留绝对目标。换算仅在 [DMMotor](../../Hardware/hardware/src/devices/dm_motor_interface.cpp) 的 `read()` 和 `write()` 进行。

记 `d = direction`（±1）、`g = gear_ratio`（正数）、`z = zero_offset_rad`（关节处于数学零位时的电机协议角，rad）。下标 `m` 表示电机固件协议坐标，`j` 表示 ros2_control 关节坐标。ref 的 `damiao_socketcan_hardware/src/motor_system.cpp` 中 `MotorSystem::read/write` 说明，四驱的 `g` 为自制减速比与固件原减速比之比，`15.7647 / 19.2035 ≈ 0.821`，实际采用配置值 0.821。

| 量 | 反馈，协议到关节 | 命令，关节到协议 |
| --- | --- | --- |
| 位置 rad | `q_j = d (q_m − z) / g` | `q_m = z + d g q_j` |
| 速度 rad/s | `ω_j = d ω_m / g` | `ω_m = d g ω_j` |
| 力矩 N·m | `τ_j = d g τ_m` | `τ_m = d τ_j / g`，MIT 前馈 |
| MIT 增益 | 无 | `kp_m = kp_j / g²`，`kd_m = kd_j / g²` |

未饱和、未量化时 `τ_j ω_j = τ_m ω_m`。例如驱动轮关节目标 10 rad/s、4.105 N·m 对应 8.21 rad/s、5 N·m，两侧都是 41.05 W。若某轴示例参数为 `d = −1, g = 1, z = 0.25`，协议角 0.75 rad 对应关节 −0.5 rad，反算回 0.75 rad。示例零偏未写入配置。

- 连续轴沿用 ref 的 `mit_protocol.cpp::resolve_mit_position` 语义。在关节侧用 `q_current + remainder(q_target − q_current, 2π)` 选最近等价目标，再换算并限幅。反馈保留协议读数对应的关节角，不折回单圈或推测累计圈数。协议边界仍可能截断目标。ref 另在速度原始码 2047～2049 处归零（`mit_protocol.cpp` 第 158～169 行），k2 保留原有速度解码，未引入该死区。ref 的宏默认全轴连续，k2 的 J1～J6 在 URDF 中有机械限位，按绝对目标执行，避免跨限位绕行。
- ref 的 `MotorSystem::write` 直接传递增益，其 `robot_controller/src/swerve/swerve_mit_controller.cpp` 已在软件计算底盘 MIT 力矩，发给硬件的增益均为零。k2 的 `arm_mit_controller` 下发关节侧位置、速度、前馈力矩和增益，`swerve_mit_controller` 发送纯力矩。电机侧位置和速度误差均乘 `d g`，输出力矩再乘 `d g` 回到关节侧，所以电机增益需除以 `g²`。当前有非零增益的机械臂速比为 1。
- 电机侧按 `urdf/config/dm_motor_params.yaml` 限幅，再量化为 16 位位置、12 位速度、力矩和增益。四驱协议 ±200 rad/s、±10 N·m 对应关节约 ±243.605 rad/s、±8.21 N·m。禁用、过温、清错和等待使能沿用专用帧。位置目标与 `kp` 同为零时保留中性位置字段，有 `kp` 时零位目标按零偏换算。

**标定状态**　所有零偏保留 0，支持逐轴标定。还需实测轴正向、轮速与力矩比例、舵轮直行零位、云台对中、机械臂与夹爪编码器零位，以及车头和 IMU 安装。保留 k2 的协议量程，四舵位置为 ±12.566 rad（ref 为 ±3.14159），夹爪为 DMG6220 的 ±3.14159 rad、±45 rad/s、±10 N·m（ref 为 ±12.566、±50、±5），需与实际固件核对。

### 实机接口离线复核

从 PowerShell 执行 `wsl.exe -d Ubuntu-22.04 -u k2tok3`，在 WSL Bash 中手动运行以下命令。`check_r2.py` 直接展开源码。帧测试使用本机 rclcpp 节点初始化 `DMMotor`，仅传入内存帧，不配置 CAN 或启动控制器。

```bash
cd /home/k2tok3/myk/27_engibot_k2
source /opt/ros/humble/setup.bash
python3 -B src/Description/engibot_description/test/check_r2.py
colcon build --base-paths src --packages-select hardware engibot_description --cmake-args -DBUILD_TESTING=ON
colcon test --base-paths src --packages-select hardware --return-code-on-test-failure --ctest-args -R '^test_dm_motor$' --output-on-failure
```

## 物性、外观和碰撞

- 关节与物性取自 `ros2_r2/urdf/engibot_0920.urdf`，SHA-256 为 `fa5094998518602da1e14e3916d27bc8b36b91b52abccc423eb225f93c39f972`。依据 `Engibot-0920-50-R2-381f.json`，悬架 A 固定，图传并入 `link_3`，夹爪并入 `link_6`，均计一次。16 个刚体的惯量在本体质心处沿本体轴表达，保留带符号交叉项。各组质量见下表。
- 轻量包清单对应的实际入口是 `ros2_r2_visual_light/urdf/engibot_0920_visual_light.urdf`。10 个二进制 STL 共 55,441,740 字节，1,108,818 个独立面，16 个 visual 合计 1,379,190 面。沿用源包的米制默认比例和默认材质，无额外着色。使用 `package://engibot_description/meshes/0920_r2/`，由原 CMake 的 `install(DIRECTORY urdf meshes …)` 递归安装。原包已有的旧 STL 保留，R2 入口不引用它们。
- 碰撞根据轻量网格局部包围范围取主体。两个交叉盒体让出四角转向空间，舵架用上部圆柱，轮胎外圈宽 25 mm、半径 65 mm，圆柱轴与关节 +Y 同轴。云台横梁、上臂、肘部和夹爪用盒体，肩、前臂和腕用圆柱。零姿和三组参考姿态下，对非相邻且未过滤的包围盒做分离轴检查，最小分离投影约 20.28 mm。零姿轮胎碰撞底面 z=0，其他碰撞体最低约 85.38 mm。细杆、外伸件、图传细节和非闭合 DM-J10010 均不生成独立碰撞。此简化不用于精确抓取或全行程防碰认证。

| 组 | 质量 kg | 装配姿态在 dummy_link 系的质心 mm |
| --- | ---: | --- |
| 整机 | 27.781566479 | (77.718789, 1.981834, 188.433986) |
| 底盘含轮 | 16.051073461 | (0.595796, −0.354891, 7.739447) |
| 云台旋转侧及以上 | 11.730493018 | (183.24776, 5.17922, 435.68202) |

总装坐标从车体系得到 `(x_CAD, y_CAD, z_CAD) = (−y, −z, x)`。质心按同一旋转变换，质心惯量按 `R I Rᵀ` 变换，先用平行轴定理合并。装配姿态在 CAD 系的整机质心为 (−1.981834, −188.433986, 77.718789) mm。在 `dummy_link` 系，装配姿态的整机质心惯量为下列矩阵，单位 kg·m²。

```text
 2.6513774682  -0.0142174786  -0.7646668943
-0.0142174786   3.0695487727  -0.0064802839
-0.7646668943  -0.0064802839   1.3032867456
```

## 控制模型使用哪些参数

**Arm**　`arm_mit_controller/src/arm_mit_controller.cpp` 的 `model_urdf_path` 默认加载本包安装的 `urdf/engibot_arm_dynamic.urdf`，`arm_motion_controller` 的 Follow 也在此取限位。固定 `base_link`，六轴 nq=nv=6。`arm_dynamics/src/cartesian_solver.cpp` 使用 Pinocchio 的 URDF 惯量与重力 (0, 0, −9.81) m/s²。原 `config/engibot_arm_dynamic_config.yaml` 的 links 仍是旧版连杆，例如 J1 质量 2.460942 kg 与 R2 的 2.525992 kg 不同。保留文件，加载任何 `gravity_model_path` 时仅采用 joints 下的 armature、fv、fc、fo，当前均为零。显式传入的 YAML 也不会再覆盖 URDF 连杆。未重调重力增益、阻尼或零偏。

**Swerve MPC**　`model/params.py` 的 `Geometry.xy_tuple`、`model/controller_core.py` 的测量和预测、`model/acados_codegen.py` 的速度雅可比、`src/swerve_mpc_solver.cpp` 的逆解统一取舵轴 (±0.180, ±0.185) m。URDF 保留前后轮心沿舵架 X 的 ±0.000278860090972 m，MPC 固定雅可比忽略其随舵角变化的位移和附加速度。轮速半径 0.065 m。纯偏航时各角速度向量为 `(−y, x) ωz`。

- 旧 `Dynamics.mass=15` 和 `yaw_inertia=0.8` 无消费方。47 维阶段参数和运动学状态递推都未用这两个标量。现在保留作整机 q=0 锁定参考，质量 27.781566479 kg，绕 `dummy_link` 原点 Z 轴惯量 `Izz,COM + m(cx² + cy²)` 为 1.423542858 kg·m²，此时整机质心 (74.409200, 1.981834, 188.370508) mm，质心 Izz 为 1.269614737。含轮底盘单独绕同轴为 0.866267301。装配姿态整机绕同轴为 1.471202363。云台、手臂运动后不能沿用锁定参考描述实时耦合。
- 实际力矩模型使用 `J_eff × 角加速度 + 摩擦`。CAD 裸轮绕轮轴约 0.001260748，舵架与轮绕舵轴约 0.002045525 kg·m²。缺少电机、传动折算与载荷辨识，保留驱动 0.006、转向 0.02 kg·m² 和原摩擦项。ref 的 `robot_bringup/config/swerve_gimbal_arm_test.yaml` 另列 MHE 先验和分轴辨识值，未移植。轮胎摩擦、滑移、有效半径、接触刚度、功率与分轴等效惯量仍待实测。
- `generated/` 中的旧解算器即使维数相同也不匹配。离线检查同时核对 JSON 的轮速权重和两个动力学 C 文件的偏航系数。构造 Solver 时还用四角纵、横方向逐一检查已链接的速度增量与偏航响应，失配即配置失败。按 MuJoCo 说明先生成再编译。

## 静态复核

在工作区根目录、Humble 已加载的 Bash 中执行。普通检查只需本仓库、Xacro、NumPy 和 SciPy。加 `--pinocchio` 会用 Pinocchio 核对固定基座 FK 和势能导数。外部输入参数只用于和原始验收材料对照，运行模型无需这些文件。

```bash
python3 -B src/Description/engibot_description/test/check_r2.py --pinocchio
# exports 为 engibot_0920_r2 目录，report 为 Engibot-0920-50-R2-381f.json 文件
python3 -B src/Description/engibot_description/test/check_r2.py --pinocchio \
    --exports "$exports" --report "$report"
```

2026-12-15 静态结果如下。R2 三姿态依次为装配、仅 J3 改为 −0.2 rad、仅左前舵改为 0。全部限位内，16 组惯量正定且满足主惯量三角不等式。

| 对照项 | 结果 |
| --- | --- |
| 关节树和控制接口 | 单根 19 link、18 joint。MuJoCo 15 轴、90 命令、75 状态。硬件 3 系统、16 轴、96 命令、80 状态。Gazebo 几何 15 轴，原控制宏为空。固定六轴测试 36 命令、30 状态。 |
| 10 份文件与源清单、轻量 validation/metrics.json | SHA-256、路径、字节、面数、局部位姿、默认比例与材质一致 |
| 三姿态 FK 和 16 个外观的世界变换 | 最大位置差 2.11×10⁻¹⁴ m，旋转矩阵元素差 ≤1.42×10⁻¹⁵ |
| 16 个刚体局部物性 | 质量差 0，最大质心距离 1.17×10⁻¹⁶ m，惯量元素差 ≤1.12×10⁻¹⁸ kg·m² |
| 三姿态、三组与 R2 URDF 对照 | 质量差 ≤7.11×10⁻¹⁵ kg，质心距离 ≤1.58×10⁻¹⁵ m，惯量元素差 ≤1.36×10⁻¹⁴ kg·m² |
| 装配姿态回到 CAD 系对照 JSON 三组 reference | 质量差 ≤3.56×10⁻¹⁵ kg，质心距离 ≤1.66×10⁻¹⁵ m，惯量元素差 ≤1.39×10⁻¹⁴ kg·m² |
| 数学零和三姿态 Pinocchio 对照 | 变换矩阵最大元素差 5.56×10⁻¹⁶，重力力矩最大差 4.89×10⁻¹⁵ N·m |

以上为文件、解析与数学对照。尚未重新生成求解器、配置构建、编译、启动 ROS、做动力学仿真或实机验证。
