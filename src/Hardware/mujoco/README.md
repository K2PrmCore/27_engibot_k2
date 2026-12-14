# Engibot 整机 MuJoCo 仿真

默认入口是 `engobot_urdf.xacro backend:=mujoco`，使用 Humble 的 `ros2_control_node` 和独立 MuJoCo 4.1.0。整机只有一个 `EngibotMuJoCo` 系统、一个 `mjModel`、一个 `mjData`。固定六轴只用于隔离测试。两者均无 GUI，不打开 CAN。

## 在 Ubuntu 22.04 编译并做离线验证

在 WSL 的新终端中执行。这里使用已有的两个独立目录，acados 供原有底盘 MPC 使用。命令不需要修改 shell 配置。

```bash
cd /home/k2tok3/myk/27_engibot_k2
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to engibot_mujoco \
    --cmake-args -DBUILD_TESTING=ON \
    -DENGIBOT_MUJOCO_ROOT=/home/k2tok3/myk/mujoco/mujoco-4.1.0 \
    -DACADOS_SOURCE_DIR=/home/k2tok3/myk/deps/acados-v0.6.0
source install/setup.bash
lib="$(ros2 pkg prefix engibot_mujoco)/lib/libengibot_mujoco.so"
readelf -d "$lib" | grep -E 'mujoco|RPATH|RUNPATH'
ldd "$lib" | grep -E 'mujoco|not found'
colcon test --packages-select engibot_mujoco --event-handlers console_direct+
colcon test-result --test-result-base build/engibot_mujoco --verbose
```

检查 `libmujoco.so.4.1.0` 是否解析到上述 SDK 的 `lib`。插件直接使用该目录的头文件和带版本的动态库，配置和编译阶段检查 `mjVERSION_HEADER`，初始化再检查 `mj_version()`。无需安装其他 MuJoCo ROS 插件或 vendor 包。

测试使用本机独立 ROS 域 91，直接通过 pluginlib 加载插件。覆盖整机轮地支撑、正向驱动、底盘 IMU 和位姿、云台和手臂同时施力、按名乱序绑定、MIT 限幅、失能、故障复位、反馈老化和 600 + 400 µs 共同推进一步。测试 URDF 只生成在构建目录。

## 启动整机

终端 A 在编译后的同一工作空间执行。示例把本机仿真放在 ROS 域 90，acados 的动态库搜索路径仅传给这条启动命令。

```bash
cd /home/k2tok3/myk/27_engibot_k2
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90 \
LD_LIBRARY_PATH="/home/k2tok3/myk/deps/acados-v0.6.0/lib:$LD_LIBRARY_PATH" \
ros2 launch engibot_mujoco simulation.launch.py
```

按上面的命令启动时，预期日志为 `MuJoCo 4.1.0: 15 controlled joints, nq=22, nv=21`。可在最后追加 `controllers:=false`，只加载状态广播器和仿真系统。追加 `model:=arm` 改用固定基座六轴和手臂控制器，预期 `nq=6, nv=6`，此时没有底盘话题。

终端 B 核对整机接口。下面的域设置仅在当前终端有效，和终端 A 保持一致。

```bash
cd /home/k2tok3/myk/27_engibot_k2
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
ros2 control list_hardware_components
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /chassis/imu --qos-reliability best_effort --once
ros2 topic echo /engibot_mujoco/base_pose --qos-reliability best_effort --once
ros2 topic echo /dynamic_joint_states --once
```

预期一个硬件系统、一个状态广播器和四个 active 控制器。硬件侧有 90 命令、75 状态。工具也可能列出两组控制器间的引用接口。云台的六个命令保持 unclaimed，现有四个控制器均不控制云台，离线测试直接通过接口验证其力矩。

### 验证底盘和手臂

先在终端 B 请求手臂锁定，再持续发送底盘使能和低速前进。手臂服务返回 accepted 仅代表接收请求，实际使能看 `/dynamic_joint_states` 的 `error_label`。底盘需要同时收到新鲜的使能请求、速度指令、IMU 和 MPC 参考帧。

```bash
ros2 service call /arm_mit_controller/set_mode engibot_arm_controller_interface/srv/SetArmMode '{mode: 3}'
ros2 topic pub -r 20 --times 120 /swerve_mit_controller/enable_request \
    swerve_controller_interface/msg/SwerveEnableRequest '{enable: true}' >/dev/null &
enable_pid=$!
ros2 topic pub -r 20 --times 90 /swerve/cmd_vel \
    geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.2}}}' >/dev/null &
cmd_pid=$!
sleep 2
ros2 topic echo /dynamic_joint_states --once
ros2 topic echo /engibot_mujoco/base_pose --qos-reliability best_effort --once
wait "$cmd_pid"
ros2 topic pub --once /swerve/cmd_vel geometry_msgs/msg/TwistStamped '{}'
wait "$enable_pid"
ros2 topic pub --once /swerve_mit_controller/enable_request \
    swerve_controller_interface/msg/SwerveEnableRequest '{enable: false}'
ros2 service call /arm_mit_controller/set_mode engibot_arm_controller_interface/srv/SetArmMode '{mode: 0}'
ros2 topic echo /dynamic_joint_states --once
```

比较前后的世界系底盘位姿，检查轮速和八个底盘关节的使能状态。失能后施加力矩应归零，已有速度可以保留。若控制链没有输出，先检查四控制器是否均已 active、IMU 的 `frame_id` 是否为 `dummy_link`、反馈是否超过 0.1 s。原 MPC 解的有效期至多 10 ms，WSL 调度抖动可能影响跟踪。

需要同时验证 Arm Motion → MIT 时，在同一整机仿真中执行以下命令。跟随目标按六轴顺序给出，单位 rad。

```bash
ros2 service call /arm_motion_controller/set_motion_strategy \
    engibot_arm_controller_interface/srv/SetMotionStrategy '{strategy: 1}'
ros2 topic pub -r 30 --times 210 /arm_motion_controller/follow_target \
    sensor_msgs/msg/JointState \
    '{name: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], position: [0.1, 0.0, -0.1, 0.0, 0.0, 0.0]}' >/dev/null &
follow_pid=$!
sleep 1
ros2 service call /arm_mit_controller/set_mode engibot_arm_controller_interface/srv/SetArmMode '{mode: 2}'
ros2 topic echo /joint_states --once
wait "$follow_pid"
ros2 service call /arm_mit_controller/set_mode engibot_arm_controller_interface/srv/SetArmMode '{mode: 0}'
ros2 service call /arm_motion_controller/set_motion_strategy \
    engibot_arm_controller_interface/srv/SetMotionStrategy '{strategy: 0}'
```

## 源码分工

| 路径 | 用途 |
| --- | --- |
| `CMakeLists.txt`、`package.xml`、`engibot_mujoco.xml` | 固定 SDK 查找范围和运行时路径，向 hardware_interface 注册插件，安装启动文件与文档 |
| `src/model.cpp` | 从同一份 URDF 建模，加入自由基座和地面，按名匹配 qpos 与 dof 地址，交叉检查关节和限位 |
| `src/mit.hpp` | 无 ROS 和 MuJoCo 依赖的关节侧 MIT 计算，可独立复用 |
| `src/mujoco_system.hpp`、`src/mujoco_system.cpp` | 实现生命周期、六命令五状态、单一时钟和底盘反馈 |
| `launch/simulation.launch.py`、`test/test_mujoco_system.cpp` | 复用已有控制器插件和参数，提供整机和固定六轴验收入口 |
| Description 的 `urdf/engobot_urdf.xacro`、`urdf/control/mujoco_control.xacro` | 隔离仿真专属几何和控制声明，保留默认实机与 Gazebo 分支 |
| Description 的 `urdf/control/joint_interfaces.xacro`、`urdf/engibot_arm_mujoco.urdf.xacro` | 为末端声明增加默认开启的开关，复用原有六轴动力学入口。原安装规则已包含整个 urdf 目录 |

## 模型与边界

- `dummy_link` 是自由底盘，四个模块均为底盘 → 舵轴 → 驱动轮。轮轴沿局部 +Y，舵轴沿 +Z。轮距、轮径、惯量和圆柱碰撞体复用 k2 的 `geometry/swerve.xacro`。初始轮心高度取碰撞圆柱半径 0.065 m。地面为 z=0 的无限平面，采用 MuJoCo 默认接触和各向同性摩擦，未标定轮胎滑移。
- k2 的 `dummy_link` 原本没有惯量。仅 MuJoCo 分支暂用同机 `27_engibot_ref/ros2_ws/src/robot_description/urdf/robot_full_flow_gz.urdf.xacro` 中 `chassis_link` 的 32 kg、质心 (0, 0, 0.10) m 和对角惯量 (0.75, 0.95, 1.35) kg·m²。它是参考仿真值，未作实机辨识。当前整机合计约 64.093 kg。MPC 简化模型里的 15 kg 和偏航惯量 0.8 无法描述完整车体惯量，未改控制器参数。
- `dummy_link → gimbal_yaw_joint → base_link → joint_1…joint_6` 沿用 k2 挂点和惯量，保留云台原点高度 0。旋转的 `base_link` 独立计入。k2 的 `effector` 和参考工程的 `gripper_link` 均无质量、惯量和几何，仿真仅保留 `link_6` 上的固定末端帧，实机第七轴声明不变。
- 从 Humble 的 `HardwareInfo.original_xml` 直接导入 URDF，使用 SDK 的 `mjSpec` 在内存中加入自由关节和地面。保留原 URDF 的 visual 供 ROS 使用，物理导入时跳过 visual 和手臂碰撞网格，无需解析 `package://` STL。当前只覆盖轮地接触，未模拟手臂、车体外壳、末端碰撞和抓取。固定六轴直接包含 `engibot_arm_dynamic.urdf.xacro`。
- 整机按参考工程零姿启动，底盘水平，关节位置、速度、命令均为零。硬件激活只开始推进，电机初始失能，手臂会受重力运动。停用清命令和力矩、冻结状态，再激活从原位继续。cleanup 后重新 configure 或重启才回到初态。非法使能、有效指令非有限、物理警告、负周期或周期超过 100 ms 会清力矩、返回 ERROR，并将反馈年龄置为无穷、状态码置为 NaN，避免伪造达妙故障码。

## 时钟与接口

`read → update → write` 由 controller_manager 同步调用。默认 1000 Hz、`use_sim_time=false`，以实测周期累计整数纳秒，按 URDF 中 1 ms 物理步长推进，余数留到下个周期。所有轴每子步共用一次 `mj_step`，每步按最新关节状态重算力矩。目标为实时 1 倍速，不发 `/clock`。原控制器的超时与反馈年龄使用 `steady_clock`。

每轴命令为 `position / velocity / effort / kp / kd / enable`，状态为 `position / velocity / effort / feedback_age / error_label`。关节侧单位为 rad、rad/s、N·m，增益分别为 N·m/rad 和 N·m·s/rad。`reference_sequence` 仅用于控制器间传递。手臂前馈已含控制器计算的重力补偿，底盘 MIT 输出零增益。仿真不反转方向，不再换算减速比。

```text
effort = effort_ff + kp * (position_cmd - position) + kd * (velocity_cmd - velocity)
```

命令先受 `dm_motor_params.yaml` 协议范围和已有 URDF 位置、速度范围约束。合力矩取电机与 URDF 力矩上限的较小值。失能立即清力矩。使能在有效物理步后确认。状态 `effort` 为最后实际施加的关节力矩，`error_label` 为 0 失能、1 使能，`feedback_age` 为距有效物理反馈的秒数。单独读取不会刷新时间。

底盘按参考工程 200 Hz 输出世界系 `/engibot_mujoco/base_pose` 和 `/chassis/imu`。IMU 输出底盘四元数和车体系角速度，供 MPC 使用 `angular_velocity.z`，线加速度标记为不可用。无独立 IMU 噪声、偏置模型或云台 IMU 数据流。

实现依据可查 [Humble 的 URDF 解析器](https://github.com/ros-controls/ros2_control/blob/humble/hardware_interface/src/component_parser.cpp)、[控制循环](https://github.com/ros-controls/ros2_control/blob/humble/controller_manager/src/ros2_control_node.cpp) 和 [MuJoCo URDF 扩展](https://mujoco.readthedocs.io/en/stable/modeling.html#urdf-extensions)。实际 SDK 接口以本机 4.1.0 头文件为准。
