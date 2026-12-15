# Engibot 整机 MuJoCo 仿真

默认入口是 `engobot_urdf.xacro backend:=mujoco`，使用 Humble 的 `ros2_control_node` 和独立 MuJoCo 4.1.0。整机只有一个 `EngibotMuJoCo` 系统推进物理。默认 `viewer:=false`，整机和固定六轴均可无窗口运行，不打开 CAN。加上 `viewer:=true` 后，独立进程用 MuJoCo 的 `mjv_*`、`mjr_*` 和 GLFW 显示当前仿真。窗口是自定义的只读观察器，SDK 的完整 `simulate` 控制面板、拖动施力和重置仿真功能均未接入。

## 1. WSL 依赖和离线检查

Windows 终端执行 `wsl.exe -d Ubuntu-22.04 -u k2tok3`，以下命令均在该发行版的 Bash 中执行。当前工作树已按 0920 R2 更新 acados，**本次增加窗口无需重新生成**。源码中的[模型对照与静态验收](../../Description/engibot_description/README.md)给出了 ref 差异和控制参数来源。

```bash
cd "$HOME/myk/27_engibot_k2"
source /opt/ros/humble/setup.bash
export ENGIBOT_MUJOCO_ROOT="$HOME/myk/mujoco/mujoco-4.1.0"
export ACADOS_SOURCE_DIR="$HOME/myk/deps/acados-v0.6.0"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH:-}"
grep '^#define mjVERSION_HEADER' "$ENGIBOT_MUJOCO_ROOT/include/mujoco/mujoco.h"
nm -D "$ENGIBOT_MUJOCO_ROOT/lib/libmujoco.so.4.1.0" | grep -E ' (mjv_updateScene|mjr_render|mj_fwdPosition)$'
dpkg-query -W libglfw3-dev libglfw3 libgl1-mesa-dev ros-humble-std-msgs ros-humble-ament-index-cpp
printf 'DISPLAY=%s WAYLAND_DISPLAY=%s\n' "$DISPLAY" "$WAYLAND_DISPLAY"
test -d /mnt/wslg && echo 'WSLg mounted'
python3 -B src/Hardware/mujoco/test/check_viewer.py
```

期望版本宏为 `4001000`。离线脚本只展开源码 xacro、检查 STL 文件和 XML、调用 SDK 的 `mj_parseXMLString`，并用替身检查八种 launch 组合、缺少可执行文件和缺显示的回退，以及源码中唯一的 `mj_step` 调用点。它不会执行 `mj_compile`、构建、启动节点或创建图形上下文。`PASS` 不代表模型已编译、控制器已运行或窗口已显示。

窗口采用 Ubuntu 22.04 的 GLFW 3.3 X11 包，需可用的 WSLg/XWayland 或其他带 OpenGL 的 X11 显示。仅有 `WAYLAND_DISPLAY` 不足以确认可用。若上面的检查显示缺少开发包，再执行以下安装命令。`mesa-utils` 仅用于提供可选的 `glxinfo -B` 诊断。无窗口运行和下方两组 C++ 测试均可跳过图形依赖。

```bash
sudo apt update
sudo apt install libglfw3-dev libgl1-mesa-dev
# 可选，检查 OpenGL 版本和渲染器
sudo apt install mesa-utils
glxinfo -B
```

<details>
<summary>仅旧工作树或几何再次变化时重新生成 acados 源码和 JSON</summary>

使用独立 venv 的解释器，避免切换 colcon 使用的 Python。`--export-dir` 和 `--json` 都指向 MPC 的 CMake 实际读取位置。此步只生成，不调用编译选项。

```bash
cd "$HOME/myk/27_engibot_k2"
source /opt/ros/humble/setup.bash
export ACADOS_SOURCE_DIR="$HOME/myk/deps/acados-v0.6.0"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH:-}"
mpc="$PWD/src/Controller/core/swerve_mpc_controller"
out="$mpc/generated/swerve_predictive_allocator"
py="$HOME/myk/.venvs/swerve-mpc/bin/python"
"$py" -B "$mpc/model/acados_codegen.py" \
    --export-dir "$out" --json "$out/acados_ocp_swerve_predictive_allocator.json"
"$py" -B "$mpc/model/check_generated_geometry.py"
"$py" -B "$mpc/model/test_cost_scaling.py"
python3 -B src/Description/engibot_description/test/check_r2.py --pinocchio
```

待上述检查通过后再编译。旧 JSON 的轮速权重为 5.83959715×10⁻⁵，R2 应为 6.04299826×10⁻⁵。若几何失配，检查生成路径和 `generated/swerve_predictive_allocator` 下的两个离散动力学 C 文件是否同时更新。

</details>

## 2. 编译和无窗口测试

继续在第 1 节设置好环境的终端执行。首轮用 `--packages-up-to` 安装当前 R2 描述、网格和控制器。`ENGIBOT_MUJOCO_VIEWER=ON` 默认探测 GLFW，找不到时 CMake 警告并保留无窗口构建。要跳过探测可指定 `OFF`。

```bash
colcon build --base-paths src --packages-up-to engibot_mujoco \
    --cmake-force-configure --cmake-args -DBUILD_TESTING=ON \
    -DENGIBOT_MUJOCO_VIEWER=ON -DENGIBOT_MUJOCO_ROOT="$ENGIBOT_MUJOCO_ROOT" \
    -DACADOS_SOURCE_DIR="$ACADOS_SOURCE_DIR"
source install/setup.bash
lib="$(ros2 pkg prefix engibot_mujoco)/lib/libengibot_mujoco.so"
readelf -d "$lib" | grep -E 'mujoco|RPATH|RUNPATH'
ldd "$lib" | grep -E 'mujoco|not found'
viewer="$(ros2 pkg prefix engibot_mujoco)/lib/engibot_mujoco/mujoco_viewer"
if test -x "$viewer"; then
    ldd "$viewer" | grep -E 'glfw|mujoco|not found'
fi
find "$(ros2 pkg prefix --share engibot_description)/meshes/0920_r2" -name '*.stl' | wc -l
colcon test --packages-select swerve_mpc_controller engibot_mujoco \
    --event-handlers console_direct+
colcon test-result --test-result-base build/swerve_mpc_controller --verbose
colcon test-result --test-result-base build/engibot_mujoco --verbose
```

检查 `libmujoco.so.4.1.0` 是否解析到上述 SDK 的 `lib`。插件直接使用该目录的头文件和带版本的动态库，配置和编译阶段检查 `mjVERSION_HEADER`，初始化再检查 `mj_version()`。无需安装其他 MuJoCo ROS 插件或 vendor 包。

测试使用本机独立 ROS 域 91，直接通过 pluginlib 加载插件。覆盖整机轮地支撑、正向驱动、底盘 IMU 和位姿、云台和手臂同时施力、按名乱序绑定、MIT 限幅、失能、故障复位、反馈老化和 600 + 400 µs 共同推进一步。测试 URDF 只生成在构建目录。

安装目录应有 10 份 STL。`test_viewer` 通过 SDK 在内存中编译整机和固定臂模型并构建 `mjvScene`，检查网格复用、局部位姿、零姿高度、质量和惯量、碰撞过滤、状态布局、接触点及两种显示模式。`test_mujoco_system` 还核对快照中时间与关节位置、速度的配对，覆盖重新配置和订阅者离开后的继续推进。两者均不创建 GLFW 窗口。图形交互和进程退出须按下节实测。

## 3. 启动整机

终端 A 在编译后的工作空间执行。域 90 只用于本机仿真。每次只运行一条 `ros2 launch`，更换组合前先用 Ctrl+C 停止上一条。

```bash
cd "$HOME/myk/27_engibot_k2"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
export LD_LIBRARY_PATH="$HOME/myk/deps/acados-v0.6.0/lib:${LD_LIBRARY_PATH:-}"
ros2 launch engibot_mujoco simulation.launch.py viewer:=true
```

```bash
# 默认无窗口
ros2 launch engibot_mujoco simulation.launch.py
# 仅仿真、状态广播和窗口
ros2 launch engibot_mujoco simulation.launch.py viewer:=true controllers:=false
# 固定基座六轴，允许再追加 controllers:=false
ros2 launch engibot_mujoco simulation.launch.py viewer:=true model:=arm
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

### 窗口操作与退出验收

| 输入 | 作用 |
| --- | --- |
| 左键拖动、Shift + 左键拖动 | 绕观察目标旋转，Shift 切换旋转方式 |
| 右键拖动、Shift + 右键拖动 | 在竖直平面或水平面平移 |
| 滚轮、中键拖动 | 缩放 |
| R | 以当前底盘位置恢复视角，关节和仿真时间保持不变 |
| V | 在 R2 外观和半透明碰撞体间切换，整机地面保留 |
| C | 显示或隐藏当前姿态的接触点，左上角给出接触数 |
| Esc、窗口 × | 只关闭窗口，仿真继续 |

1. 默认启动确认无窗口、无 `/engibot_mujoco/viewer_*` 快照话题。再用 `viewer:=true` 启动，检查整机棋盘地面、轮组、云台、机械臂与固定夹爪。初始镜头按 R2 零姿设置，跟随底盘的世界系 X/Y 平移。窗口加载期间控制器已经可以运行，首帧可能已经受重力影响。
2. 按 V 核对轮胎圆柱和箱体，再按 C 放大观察轮地接触。执行下方底盘与手臂命令，对照 `/joint_states`、底盘位姿和窗口时间。云台没有既有控制器主动驱动，随真实仿真状态显示。
3. 分别用 Esc 和窗口 × 退出，终端 B 重查 `ros2 control list_controllers`、`ros2 topic hz /joint_states` 和 `ros2 topic hz /engibot_mujoco/base_pose`。整机四控制器和状态广播器应仍 active，时间戳应持续变化。用 Ctrl+C 结束每条 `hz` 命令。再次启动时保留窗口，在终端 A 按 Ctrl+C，确认窗口、仿真都退出。若仿真进程异常退出，launch 也会结束窗口。
4. `controllers:=false` 只检查状态广播器。`model:=arm` 只检查固定臂和关节状态，沿用原模型的无地面设置。单独执行 `env -u DISPLAY ros2 launch engibot_mujoco simulation.launch.py viewer:=true` 可验证缺显示时的日志和无窗口回退。

缺少窗口程序或 `DISPLAY` 时，launch 不创建快照流。GLFW、OpenGL 或网格加载失败时，查看窗口进程日志，主仿真仍可独立运行。若出现 `Missing installed R2 mesh`，检查已 source 的 Description 安装目录。若 `glxinfo -B` 显示 `llvmpipe`，WSLg 在用 CPU 进行软件绘制，帧率和 1 kHz 调度可能受影响。用 V 切到碰撞体可减少绘制负担。没有收到快照时显示等待提示，超过 0.5 s 没有新帧则保留上一帧并标记 `NO NEW STATE`。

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
| `src/robot_model.*`、`src/model.cpp` | 共用 URDF 解析、接触过滤、自由基座、地面和 SDK 校验。物理插件另按名绑定关节和限位 |
| `src/snapshot.hpp` | 预分配单帧时间和状态，校验布局并在观察进程恢复位置阶段数据 |
| `src/viewer_model.*`、`src/viewer.cpp` | 解析安装目录的外观资源，设置分组与材质，处理窗口、相机和渲染 |
| `test/check_viewer.py`、`test/test_viewer.cpp` | 分别核对源码配置和实际 SDK 模型、场景与接触 |
| `src/mit.hpp` | 无 ROS 和 MuJoCo 依赖的关节侧 MIT 计算，可独立复用 |
| `src/mujoco_system.hpp`、`src/mujoco_system.cpp` | 实现生命周期、六命令五状态、单一时钟和底盘反馈 |
| `launch/simulation.launch.py`、`test/test_mujoco_system.cpp` | 复用已有控制器插件和参数，提供整机和固定六轴验收入口 |
| Description 的 `urdf/engobot_urdf.xacro`、`urdf/control/mujoco_control.xacro` | 共用 R2 几何与惯量，分开声明各后端控制接口 |
| Description 的 `urdf/control/joint_interfaces.xacro`、`urdf/engibot_arm_mujoco.urdf.xacro` | 为末端声明增加默认开启的开关，复用原有六轴动力学入口。原安装规则已包含整个 urdf 目录 |

## 窗口与物理的分工

- launch 只展开一次 xacro。启用窗口时，在这次运行的内存 XML 中附加唯一 `viewer_topic`，将同一份 `robot_description` 传给两个进程。物理插件始终保留 `discardvisual=true`。窗口只在自己的 XML 副本中设置 `discardvisual=false` 和 `strippath=false`，用 ament 索引解析 `package://engibot_description/`。SDK 读取原有 `origin` 与 `scale`，10 份米制网格复用为 16 个实例，后舵和后轮保留绕局部 Z 轴的 π 旋转。外观组质量、密度、`contype`、`conaffinity` 均为零。STL 不带配色，按部件着色以辨别转动关系。
- `MujocoSystem::write()` 是唯一调用 `mj_step` 的地方。每约 10 ms 仿真时间尝试一次 `RealtimePublisher::trylock()`，成功后用 `mj_getState` 把同一物理步的 `time + qpos + qvel` 放入预分配的 `Float64MultiArray`。整机 44 个数，固定臂 13 个。忙时跳帧，发布线程处理 DDS，双方 best effort、深度 1。窗口关闭后该轻量发布器随硬件继续存在，cleanup、error、shutdown 或析构时回收。重新 configure 会按同一话题重新发布，窗口无需重启。
- 窗口进程拥有自己的 `mjModel`、`mjData` 和 OpenGL 上下文。GLFW 事件、ROS 单线程回调和渲染都在该进程主线程。先校验关节名、类型、qpos 与 dof 地址，再 `mj_setState` 和 `mj_fwdPosition`。这样接触点与显示姿态同帧，避免把上一步积分前的接触数组配到新位置。这里显示几何接触点，不推算力，也不再次积分。窗口限速约 30 帧/秒，关闭阴影和反射，网格处理、垂直同步均不进入控制回调。
- 依据为本机 SDK 的 `sample/basic.cc` 与 `include/mujoco/mujoco.h`、[MuJoCo 可视化](https://mujoco.readthedocs.io/en/stable/programming/visualization.html)、[位置阶段和碰撞检测](https://mujoco.readthedocs.io/en/stable/computation/index.html#simulation-pipeline)以及 [GLFW 主线程要求](https://www.glfw.org/docs/3.3/intro_guide.html#thread_safety)。

## 模型与边界

- R2 的 `dummy_link` 质量为 11.043117717 kg。底盘含四舵四轮 16.051073461 kg，旋转侧 `base_link` 及手臂 11.730493018 kg。全车 27.781566479 kg。悬架固定，图传在 `link_3`，夹爪在 `link_6`。仿真的 `effector_joint` 为固定帧，实机保留原活动接口。
- 只在 `src/robot_model.cpp` 的整机路径向 `mjSpec` 添加一个自由关节和 z=0 地面。URDF 根始终为 `dummy_link`。四个舵轴位于 (±0.180, ±0.185, −0.0623826894155) m，轮心沿局部 X 前后偏移 ±0.000278860091 m。轮轴 +Y，舵轴 +Z。初始抬高量从各轮的舵轴、轮心和碰撞中心高度及轮胎半径计算，底盘原点 z=0.1273826894155 m，轮心 z=0.065 m。默认接触与各向同性摩擦尚待实测。
- `HardwareInfo.original_xml` 保留 ROS 外观。物理插件通过 `discardvisual=true` 跳过外观，`inertiafromgeom=false` 保留 URDF 显式张量。4.1.0 的 `mj_parseXMLString` 静态解析得到整机 15 关节、11 圆柱、8 盒体、0 mesh，固定六轴为 3 圆柱、6 盒体、0 mesh。上述数量不含后加的地面，未执行 `mj_compile` 或仿真。
- 同一刚体和直接父子沿用默认过滤。额外屏蔽 `base_link/link_1` 组内和 `link_4/link_5/link_6` 组内的相互接触，避免固定基座融合及腕部简化体造成虚假碰撞。其他组间及对地接触保留。手指固定，仅有近似外形，未模拟开合、夹持或弹性悬架。
- 整机按参考工程零姿启动，底盘水平，关节位置、速度、命令均为零。硬件激活只开始推进，电机初始失能，手臂会受重力运动。停用清命令和力矩、冻结状态，再激活从原位继续。cleanup 后重新 configure 或重启才回到初态。非法使能、有效指令非有限、物理警告、负周期或周期超过 100 ms 会清力矩、返回 ERROR，并将反馈年龄置为无穷、状态码置为 NaN，避免伪造达妙故障码。

## 时钟与接口

`read → update → write` 由 controller_manager 同步调用。默认 1000 Hz、`use_sim_time=false`，以传入周期累计整数纳秒，按 URDF 中 1 ms 物理步长推进，余数留到下个周期。所有轴每子步共用一次 `mj_step`，每步按最新关节状态重算力矩。目标为实时 1 倍速，不发 `/clock`。原控制器的超时与反馈年龄使用 `steady_clock`。

每轴命令为 `position / velocity / effort / kp / kd / enable`，状态为 `position / velocity / effort / feedback_age / error_label`。关节侧单位为 rad、rad/s、N·m，增益分别为 N·m/rad 和 N·m·s/rad。`reference_sequence` 仅用于控制器间传递。手臂前馈已含控制器计算的重力补偿，底盘 MIT 输出零增益。仿真不反转方向，不再换算减速比。

```text
effort = effort_ff + kp * (position_cmd - position) + kd * (velocity_cmd - velocity)
```

命令先受 `dm_motor_params.yaml` 协议范围和已有 URDF 位置、速度范围约束。合力矩取电机与 URDF 力矩上限的较小值。失能立即清力矩。使能在有效物理步后确认。状态 `effort` 为最后实际施加的关节力矩，`error_label` 为 0 失能、1 使能，`feedback_age` 为距有效物理反馈的秒数。单独读取不会刷新时间。

底盘按参考工程 200 Hz 输出世界系 `/engibot_mujoco/base_pose` 和 `/chassis/imu`。IMU 输出底盘四元数和车体系角速度，供 MPC 使用 `angular_velocity.z`，线加速度标记为不可用。无独立 IMU 噪声、偏置模型或云台 IMU 数据流。

实现依据可查 [Humble 的 URDF 解析器](https://github.com/ros-controls/ros2_control/blob/humble/hardware_interface/src/component_parser.cpp)、[控制循环](https://github.com/ros-controls/ros2_control/blob/humble/controller_manager/src/ros2_control_node.cpp) 和 [MuJoCo URDF 扩展](https://mujoco.readthedocs.io/en/stable/modeling.html#urdf-extensions)。实际 SDK 接口以本机 4.1.0 头文件为准。
