# v3 整机控制参考项目

本稿覆盖 ET08、四舵轮、单轴云台、六轴机械臂和第七末端。整机控制器认领所有 16 个关节的六项命令。底盘、云台和机械臂有实际计算与写出路径，末端由同一写者保有失能控制，确认参数后才接受 ET08 请求。整机默认启动三个 mock Hardware，控制器加载后停在 inactive。Windows 桌面的 `v3_robot_control_framework.html` 对应本稿，WSL 现有 HTML 是上一轮的审阅记录。

## 先看边界与所有权

| 层 | 消费与产出 | 本稿取舍与代码 |
| --- | --- | --- |
| ET08 接收 | 100000 baud、8E2，原 `/et08_data` 的 `rocker_r/r1/l/l1`、`SA/SB/SC/SD`、`is_online` | 保留本地 ref 的 SBUS 解码器、连续坏帧处理和串口超时。接收节点只生成原始消息，串口由显式参数开启。 [接收器](../../../Controller/core/refactor_reference/engibot_operator_reference/src/et08_receiver.cpp) |
| 操作与授权 | `/engibot_reference/operator`，同一消息含两组带时间戳的速度、模式、机构选择及 arming epoch | 保留实际启动使用的 `robot_input/config/robot_input.yaml` 的摇杆符号和刻度。用单条快照防止授权和速度跨话题交错，消费方改为新消息。 [操作映射](../../../Controller/core/refactor_reference/engibot_operator_reference/src/et08_operator.cpp#L59) · [消息](../../../Controller/core/refactor_reference/engibot_operator_reference/msg/OperatorCommand.msg) |
| 更新与写出 | 六项命令 `position/velocity/effort/kp/kd/enable`，每轴读取 `position/velocity/effort/feedback_age/error_label` | 用一个 ros2_control 实例统一裁决本周期的机构权限、反馈和失败。各机构算法仍分别实现，句柄在激活时按完整名绑定。不能与原 arm 控制器同时认领同一关节。 [句柄、周期与授权](../../../Controller/core/refactor_reference/engibot_robot_control_reference/src/robot_controller.cpp#L101) |
| 模型与 Hardware | `dummy_link` 为底盘根，`gimbal_yaw_joint` 的子链包含 `base_link`、机械臂和末端 | 复用正式几何、mesh、CAN 路径及达妙编码。生成接口名称和顺序，追加反馈接收年龄和状态码。真实护栏与 mock 共用命令槽。 [整机入口](../../../Description/refactor_reference/engibot_robot_description_reference/urdf/engibot_robot.urdf.xacro) · [装配生成](tools/stage_workspace.py#L90) · [真实护栏](../../../Hardware/refactor_reference/engibot_guarded_hardware_reference/src/guarded_can_system.cpp#L185) |

同一套关节刻度用于反馈和命令。`q = scale × raw_position + zero`、`dq = scale × raw_velocity`，扭矩按功率一致关系 `tau_joint = tau_raw / scale`，位置和速度增益回写原始 MIT 字段时乘 `scale²`。正式驱动已经按 `direction` 换号，配置 `joint_scale` 时只补剩余轴向及减速比。URDF 的限位是模型约束，型号表是编码范围。现有 k2 驱动不会应用 `gear_ratio=0.821` 或进行连续位置展开，因此实机各轴需要独立确认比例、零点和能使用的角度区间，不能从 ref 直接套用。 [标度与整机构命令检查](../../../Controller/core/refactor_reference/engibot_robot_control_reference/src/robot_controller.cpp#L261) · [正式 DMMotor](../../../Hardware/engibot_hardware/src/devices/dm_motor_interface.cpp#L231)

## 模式与能力对照

表中 ref 路径相对于 `/home/k2tok3/myk/27_engibot_ref/ros2_ws/src`。实际启动取 `robot_input/config/robot_input.yaml`。控制器参数文件的另一个 `robot_input` 节点段没有供该输入节点使用，因此底盘两项符号采用启动实际加载的 `-1/-1`。 [本地启动文件](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/robot_bringup/launch/swerve_gimbal_arm_test_k2.launch.py#L72) · [实际输入参数](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/robot_input/config/robot_input.yaml)

| 机构与权限 | ref 的证据和能力 | v3 参考项目 |
| --- | --- | --- |
| 总授权 | `serial_driver/src/codec/et08_decoder.cpp:126–173,209–229`。`robot_input/src/robot_input_node.cpp:183–228` 独立于机构选择发布总使能 | `SD=2` 需要被实际观测到。升到 `SD=1` 时四根轴须在死区，若启用 SB 映射还须处于无末端请求位置。每次成功生成新 epoch。失联、输入陈旧、非法模式或时间回退撤销授权。恢复信号后须重新拨动 SD |
| 底盘 | `robot_controller/src/swerve/swerve_mpc_controller.cpp:493–615`。`SA=2` 时 `SC=1/2/3` 选择 SPIN/MANUAL/FOLLOW。右摇杆的平移在云台坐标；ref 使用 MPC/MHE、扭矩、功率边界及 solver 过期 ramp-down | 保留三模式、gimbal→body 旋转、MANUAL 行进朝向保持、FOLLOW 相对角锁存和速率前馈、SPIN→FOLLOW 的对准窗口。使用轮式航向、显式速度和加速度边界、SPIN 退场超时。没有 MPC/MHE、功率分配或独立轮扭矩前馈 |
| 云台 | `robot_controller/src/gimbal/gimbal_controller.cpp:493–546`。MANUAL 相对保持，FOLLOW/SPIN 使用世界 yaw、IMU 与编码器，包含更完整的滤波和故障制动 | 左摇杆横轴是 yaw 速率，MANUAL/未选中时保持相对 yaw，FOLLOW/SPIN 用世界 yaw 和估测底盘角速度补偿。本车只有 yaw，pitch 无执行轴。真实世界模式缺新鲜 IMU 时，云台及依赖它的底盘模式撤销输出。同一 epoch 不自动恢复 |
| 机械臂 | `robot_input/src/robot_input_node.cpp:129–180,435–445`。`SA=1` 时 `SC=1/2/3` 选择 TELEOP/GRAVITY/LOCK。`robot_controller/src/arm/arm_controller.cpp:819–828,891–988` 使用重力、微分 IK 与位置跟踪 | 速度在 `base_link`，测量角用于 `g(q)` 和末端 Jacobian。TELEOP 步进受轴速和关节上下限约束，LOCK 锁存进入时角度，GRAVITY 的位置增益为零。SA 切走后若总授权仍有效且六轴健康，回到 LOCK。保持只接 ET08 的命令来源 |
| 第七末端 | `robot_controller/src/arm/gripper_controller.cpp:78–136` 表明 ref 确有末端动作，以键盘请求加手动和总授权为条件。k2 `effector_joint` 是待标定连续关节 | 无键盘。保留命令和反馈接口，默认关闭。显式标定行程、开闭端点、速度、增益、SB 映射后，授权且 `SA=1` 的 SB 请求才写出，SB 回空档即失能。无需从一次实际姿态猜端点 |

摇杆量程为 ±671，死区 6%。`rocker_r1` 和 `rocker_r` 对应前后、横移，`rocker_l` 对应 yaw，机械臂分支另用 `rocker_l1` 控制 z。ET08 解码器将 SA/SD 中位视为离线，新映射也拒绝非法档位。reserved 的 SB 只在验明有第三可用档位并显式配置后用于末端。ref 自带的 ET08 解码、摇杆映射测试与模拟场景仍在原工程，可供对照。 [ref ET08 解码](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/serial_driver/src/codec/et08_decoder.cpp#L126) · [ref ET08 测试](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/serial_driver/test/et08_decoder_test.cpp) · [ref 摇杆映射测试](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/robot_input/test/test_stick_mapping.cpp)

## 沿两条命令读源码

**底盘**。mock 中先观察 `SD=2`，随后居中升到 `SD=1`。`SA=2、SC=2、rocker_r1=-671` 给出 `gimbal_yaw_link` 的 `vx=+3 m/s`。控制器用测得的相对 yaw 把平移转到 `dummy_link`，mock 上限将直行目标变成 `1 m/s`，第一个 5 ms 步长最多向前增加 `0.005 m/s`。四模块前左、后左、后右、前右的坐标分别为 `(+0.223,+0.1825)`、`(-0.223,+0.1825)`、`(-0.223,-0.1825)`、`(+0.223,-0.1825)` m。每轮应用 `vx_i=vx−wz·y_i`、`vy_i=vy+wz·x_i`，半径 `0.065 m`，朝向对齐后的稳态直行轮速约 `15.38 rad/s`。转向差超过 90° 时反转轮速并选择较近角度，四轮先统一缩放再按角度误差余弦减速。转向外环用测得的舵角输出有界舵速，轮和舵均写 MIT 的速度与阻尼。真实口前左驱动 `can0 0x01/0x11`、前左转向 `0x05/0x15`。用四组实测轮速和舵角反解 `vx/vy/wz`，考虑中点航向积分，并发布 `/engibot_reference/odom`、可选 TF 和带输入时间戳的 body reference。丢测时冻结位姿积分和 odom/TF 发布。轮胎打滑、斜坡和模型误差会造成漂移。 [底盘更新](../../../Controller/core/refactor_reference/engibot_robot_control_reference/src/mechanisms.cpp#L8) · [几何算法](../../../Controller/core/refactor_reference/engibot_robot_control_reference/src/swerve.cpp#L29) · [WPILib 模块顺序和车体系](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html#converting-chassis-speeds-to-module-states) · [Humble Odometry 消息](https://github.com/ros2/common_interfaces/blob/humble/nav_msgs/msg/Odometry.msg)

**机械臂**。已授权的 `SA=1、SC=1、rocker_r1=335` 给出 `base_link` 相对的约 `+0.0935 m/s` x 向末端速度。读六轴关节角并计算以基座方向表达、作用点在 `link_6` 的 Jacobian。阻尼最小二乘得关节速度，限速后积分到六轴参考位置；再用同一测量角求 `g(q)`，写 MIT 的位置、速度、前馈力矩与增益。关节 2 的正式映射为 `can1 0x02/0x12`，反馈供下一周期和状态广播。只在机械臂健康且被授权时写 `enable=1`，姿态误差超界、超行程或模型失败后在当前 epoch 内禁用该机构。专用模型来自机械臂六轴，惯性用当前 k2 参数覆盖。暂按固定、水平基座处理重力，没有整机倾斜补偿、碰撞规划、末端负载识别或 MoveIt trajectory action。 [机械臂策略](../../../Controller/core/refactor_reference/engibot_robot_control_reference/src/mechanisms.cpp#L119) · [六轴模型与计算](../../../Controller/lib/refactor_reference/engibot_arm_model_reference/src/arm_model.cpp#L26) · [Pinocchio 4.0 重力](https://github.com/stack-of-tasks/pinocchio/blob/v4.0.0/include/pinocchio/algorithm/rnea.hpp#L124-L148) · [Pinocchio 4.0 Frames](https://github.com/stack-of-tasks/pinocchio/blob/v4.0.0/include/pinocchio/algorithm/frames.hpp)

## 周期、停止和复位

配置阶段生成读写句柄、底盘几何逆矩阵、Pinocchio Model/Data 和发布缓冲。200 Hz 标称 5 ms，周期线程按 `Hardware.read → RobotController.update → Hardware.write`。`update` 读取一个不可分割的输入快照，以单调接收时间和 ROS 时间戳双重检查新鲜度，计算 gimbal、chassis、arm、effector 后按机构整组检查并写出。`RealtimeBuffer` 竞争时仍拿到旧快照，年龄检查继续生效。不能依赖 `update(ERROR)` 停夹具，Humble 仍会进 `write`。 [Humble 2.53.1 循环](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/ros2_control_node.cpp#L106-L128) · [RealtimeBuffer 2.15.0](https://github.com/ros-controls/realtime_tools/blob/2.15.0/include/realtime_tools/realtime_buffer.hpp#L93-L106)

停机有两种语义。仍获授权但回中或切走机构时，底盘写零速/阻尼，云台及臂按模式保持。SD 失能、链路过期、坏反馈或控制失败时，相应轴的 MIT 命令和 enable 都写零。真实 Hardware 用自己观测的反馈年龄及错误码再次拦截。读超预算、队列溢出或 CAN 收发失败时，组件尝试发送全组失能帧并返回错误。真实 guard 在电机报错时不自动清错。电机无力矩后的惯性和机械臂重力下落须由实际机械约束与现场急停处理。SocketCAN 接收时刻不是传感器时间戳。 [授权与全组撤销](../../../Controller/core/refactor_reference/engibot_robot_control_reference/src/robot_controller.cpp#L215) · [真实 Hardware](../../../Hardware/refactor_reference/engibot_guarded_hardware_reference/src/guarded_can_system.cpp#L185)

## 由用户执行 · 隔离工作区的 mock 验收

脚本固定使用 k2 基线 `299d6d2d6ee3da572138d7fd7c64ed828390b78d`，校验本地 ref 输入。它向全新工作区复制六个参考包、正式 Description 资产、达妙/SocketCAN 所需文件及 ref ET08、消息依赖，生成模型、几何参数和六轴惯性输入。上轮参考稿和正式控制器都不会进入这个工作区。可用 `--with-yesense` 纳入原 IMU 驱动与串口包。 若要用 Fortress 验证轮地接触、重力及带真实仿真反馈的闭环，另建工作区并加 `--with-gazebo`。Gazebo 可独立安装，mock 和实机继续使用原入口。[Gazebo 说明与用户命令](GAZEBO.md)

```bash
cd /home/k2tok3/myk/27_engibot_k2
python3 src/Bringup/refactor_reference/engibot_robot_bringup_reference/tools/stage_workspace.py ~/engibot_v3_reference_ws
cd ~/engibot_v3_reference_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to engibot_robot_bringup_reference --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch engibot_robot_bringup_reference engibot_robot.launch.py variant:=mock
```

在同一 ROS 域的另一终端 source 两个 setup 文件。用 `ros2 control list_controllers`、`ros2 control list_hardware_interfaces` 核对只有 broadcaster active，16 轴接口存在。确认当前是 mock 后，再由用户执行 `ros2 control switch_controllers --activate engibot_robot_reference --strict`。空载等待时 `/engibot_reference/control_status` 保持 DISARMED。可以在 mock launch 中显式连接 ET08 接收机（`use_et08:=true et08_device:=<设备>`），也可用一条连续的模拟 `/et08_data` 消息流检验 `SD=2 → SD=1 居中 → SA/SC/摇杆切换 → 掉线 → 恢复必须重新拨动 SD`。模拟源保留 `robot_interface/msg/Et08Data` 协议及 best-effort QoS。同一 topic 上只用一种源。检查 `body_reference`、`odom`、`/joint_states` 和 `control_status`；用 `ros2 control switch_controllers --deactivate engibot_robot_reference --strict` 核对退出。此 mock 的轮、舵、臂和云台模拟角速度/位置，世界 yaw 从轮式 odom 与相对 yaw 合成。mock 不模拟电机当前、物体载荷、里程计精度、IMU 或物理停机距离。

实机变体需要独立填写 `config/hardware.example.yaml` 中的每轴 `joint_calibrated/joint_scale/joint_zero/joint_speed` 和机构配置，明确 `can_fd`、调度和反馈时效阈值。需另外确认底盘允许速度/功耗及偏差容差、IMU 安装和 yaw 轴变换、机械臂工作限位/负载/保持策略、末端行程/接点与 SB 触点。如果需要加入本地 Yesense 节点，覆盖 `use_yesense` 前先用装配的 `--with-yesense` 并在用户构建时加入 `yesense_std_ros2`。该实机配置模板目前无法发出使能，具体校准与验收由设备所有者执行。 [实机模板](config/hardware.example.yaml) · [启动选择和时效连线](launch/engibot_robot.launch.py)

本轮完成了源码审阅、Python/YAML/XML 静态检查、关节/接口/CAN 数据核对和数值算例。未运行装配器、编译、测试、ROS launch、实机或 CAN。首次构建、插件发现、消息时钟和顺序、模拟验收、实时耗时和实机边界仍需验证。
