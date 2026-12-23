# Engibot 整机 MuJoCo 仿真

默认入口是 `engibot_mujoco.urdf.xacro`，使用 Humble 的 `ros2_control_node` 和独立 MuJoCo 4.1.0。整机只有一个 `EngibotMuJoCo` 系统推进物理。默认 `viewer:=false`、`cameras:=false`、`world:=flat`，整机和固定六轴均可无窗口运行，不打开 CAN。加上 `viewer:=true` 后，独立进程用 MuJoCo 的 `mjv_*`、`mjr_*` 和 GLFW 显示当前仿真，窗口是自定义的只读观察器，SDK 的完整 `simulate` 控制面板、拖动施力和重置仿真功能均未接入。加上 `cameras:=true` 后，另一个独立 GLFW 窗口用 `base_link` 上的 MuJoCo 原生固定主摄像头显示第一人称画面，可与自由观察器同时运行，也可在 `viewer:=false` 下单独运行。场地由独立资源包 `engibot_worlds` 的 `scenes/<world>/scene.xml` 描述，物理、自由观察器和主摄像头共享同一份场景定义。`rmuc_2027` 还在同目录提供可选的 `visual.xml`/`assets/` 官方高面数视觉网格，只由观察器和主摄像头进程读取，物理仍只编译 `scene.xml` 的简化碰撞几何。

## 1. WSL 依赖和离线检查

Windows 终端执行 `wsl.exe -d Ubuntu-22.04 -u k2tok3`，以下命令均在该发行版的 Bash 中执行。当前工作树已按 0920 R2 更新 acados，**本次增加窗口无需重新生成**。源码中的[模型对照与静态验收](../../src/Description/engibot_description/README.md)给出了 ref 差异和控制参数来源；场地数据格式见 [engibot_worlds/README.md](../engibot_worlds/README.md)。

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
test -f simulation/engibot_worlds/scenes/test/scene.xml
test -f simulation/engibot_worlds/scenes/rmuc_2027/scene.xml
test -f simulation/engibot_worlds/scenes/rmuc_2027/visual.xml
```

期望版本宏为 `4001000`。

窗口采用 Ubuntu 22.04 的 GLFW 3.3 X11 包，需可用的 WSLg/XWayland 或其他带 OpenGL 的 X11 显示。仅有 `WAYLAND_DISPLAY` 不足以确认可用。若上面的检查显示缺少开发包，再执行以下安装命令。`mesa-utils` 仅用于提供可选的 `glxinfo -B` 诊断。无窗口运行可跳过图形依赖。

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
mpc="$PWD/src/Controller/lib/control/mpc/swerve"
out="$mpc/generated/swerve_predictive_allocator"
py="$HOME/myk/.venvs/swerve-mpc/bin/python"
"$py" -B "$mpc/generator/acados_codegen.py" \
    --export-dir "$out" --json "$out/acados_ocp_swerve_predictive_allocator.json"
"$py" -B "$mpc/model/check_generated_geometry.py"
"$py" -B "$mpc/model/test_cost_scaling.py"
```

待上述检查通过后再编译。旧 JSON 的轮速权重为 5.83959715×10⁻⁵，R2 应为 6.04299826×10⁻⁵。若几何失配，检查生成路径和 `generated/swerve_predictive_allocator` 下的两个离散动力学 C 文件是否同时更新。

</details>

## 2. 编译和无窗口运行

继续在第 1 节设置好环境的终端执行。根目录 `colcon_defaults.yaml` 仅为 build 默认选择 `src`。仿真显式加入 `simulation`，使用独立的构建和安装目录。首轮用 `--packages-up-to` 安装当前 R2 描述、场地资源和控制器。`ENGIBOT_MUJOCO_VIEWER=ON` 默认探测 GLFW，找不到时 CMake 警告并保留无窗口构建；同时跳过 `mujoco_viewer` 和 `mujoco_camera`。要跳过探测可指定 `OFF`。

```bash
colcon --log-base log_sim build --base-paths src simulation --build-base build_sim --install-base install_sim --packages-up-to engibot_mujoco engibot_description engibot_worlds \
    input_interface engibot_manager engibot_input operator_command \
    --cmake-clean-cache --cmake-args \
    -DENGIBOT_MUJOCO_VIEWER=ON -DENGIBOT_MUJOCO_ROOT="$ENGIBOT_MUJOCO_ROOT" \
    -DACADOS_SOURCE_DIR="$ACADOS_SOURCE_DIR"
source install_sim/setup.bash
lib="$(ros2 pkg prefix engibot_mujoco)/lib/libengibot_mujoco.so"
readelf -d "$lib" | grep -E 'mujoco|RPATH|RUNPATH'
ldd "$lib" | grep -E 'mujoco|not found'
viewer="$(ros2 pkg prefix engibot_mujoco)/lib/engibot_mujoco/mujoco_viewer"
if test -x "$viewer"; then
    ldd "$viewer" | grep -E 'glfw|mujoco|not found'
fi
camera="$(ros2 pkg prefix engibot_mujoco)/lib/engibot_mujoco/mujoco_camera"
if test -x "$camera"; then
    ldd "$camera" | grep -E 'glfw|mujoco|not found'
fi
find "$(ros2 pkg prefix --share engibot_description)/meshes/0920_r2" -name '*.stl' | wc -l
find "$(ros2 pkg prefix --share engibot_worlds)/scenes" \( -name 'scene.xml' -o -name 'visual.xml' \) | sort
find "$(ros2 pkg prefix --share engibot_worlds)/scenes/rmuc_2027/assets" -name 'rmuc27_*.stl' | wc -l
test -f "$(ros2 pkg prefix --share engibot_mujoco)/urdf/config/mujoco_camera.yaml" && echo camera config installed
```

检查 `libmujoco.so.4.1.0` 是否解析到上述 SDK 的 `lib`。插件直接使用该目录的头文件和带版本的动态库，配置和编译阶段检查 `mjVERSION_HEADER`，初始化再检查 `mj_version()`。无需安装其他 MuJoCo ROS 插件或 vendor 包。`engibot_mujoco` 的相机配置位于 `urdf/config/mujoco_camera.yaml`，沿用现有 `install(DIRECTORY launch urdf …)` 自动安装；`engibot_worlds` 的 `install(DIRECTORY scenes ...)` 递归安装 `scene.xml`、可选 `visual.xml` 与 `assets/`；`tools/` 不安装。

安装目录应有 10 份 STL。图形交互和进程退出须按下节实测。

## 3. 启动整机

终端 A 在编译后的工作空间执行。域 90 只用于本机仿真。每次只运行一条 `ros2 launch`，更换组合前先用 Ctrl+C 停止上一条。

```bash
cd "$HOME/myk/27_engibot_k2"
source /opt/ros/humble/setup.bash
source install_sim/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
export LD_LIBRARY_PATH="$HOME/myk/deps/acados-v0.6.0/lib:${LD_LIBRARY_PATH:-}"
ros2 launch engibot_mujoco simulation.launch.py viewer:=true
```

```bash
# 默认无窗口、flat、无相机窗口（行为与之前一致：四个控制器，不启动 manager/输入）
ros2 launch engibot_mujoco simulation.launch.py
# 仅仿真、状态广播和窗口
ros2 launch engibot_mujoco simulation.launch.py viewer:=true controllers:=false
# test 场地 + 自由观察器
ros2 launch engibot_mujoco simulation.launch.py world:=test viewer:=true
# 单独主摄像头窗口（不需要自由观察器）
ros2 launch engibot_mujoco simulation.launch.py cameras:=true
# test 场地同时打开自由观察器和主摄像头
ros2 launch engibot_mujoco simulation.launch.py world:=test viewer:=true cameras:=true
# RMUC 2027 官方场地：自由观察器 + 第一人称相机 + 整机操作（默认 gamepad_input，无键盘终端）
ros2 launch engibot_mujoco simulation.launch.py world:=rmuc_2027 viewer:=true cameras:=true operator:=true
# 固定基座六轴，允许再追加 controllers:=false；world 参数对固定臂不加载地面
ros2 launch engibot_mujoco simulation.launch.py viewer:=true model:=arm

# 显式整机操作入口：六控制器 + 唯一 engibot_manager + 默认 gamepad_input（gamepad:=true et08:=false）
ros2 launch engibot_mujoco simulation.launch.py operator:=true viewer:=true
# 默认 WSL NAT 时把 gamepad_input 绑定到 WSL 私有 IPv4（Windows 脚本 --target 使用同一地址）
ros2 launch engibot_mujoco simulation.launch.py operator:=true gamepad_bind:=172.30.98.229 gamepad_peer:=172.30.96.1
# 可选 ET08（默认不启用；指定串口设备）或关闭 gamepad
ros2 launch engibot_mujoco simulation.launch.py operator:=true et08:=true et08_port:=/dev/et08
ros2 launch engibot_mujoco simulation.launch.py operator:=true gamepad:=false et08:=true
```

`world` 取值为已安装的 `engibot_worlds/scenes/<world>/scene.xml`，当前为 `flat`、`test` 和 `rmuc_2027`，未知场地在 launch 阶段抛出 `Unknown world '...'` 并列出路径，不会启动节点。`cameras` 只接受 `false|true`。`world` 只对整机模型生效，`model:=arm` 保持原固定臂无地面行为。`cameras:=true` 时如果 `mujoco_camera` 未编译（无 GLFW）或 `DISPLAY` 未设置，launch 打印 `Cameras disabled...` 并回退为无窗口，不创建快照话题；`viewer:=true` 同理打印 `Viewer disabled...`。固定臂也可以打开相机窗口，但画面没有地面。`world:=rmuc_2027` 的视觉清单若有声明文件缺失，观察器/相机进程在启动时抛出带缺失文件完整路径和 `visual.xml` 路径的错误并被禁用（物理继续无窗口运行）。

按上面的命令启动时，预期日志为 `MuJoCo 4.1.0: 15 controlled joints, nq=22, nv=21`。可在最后追加 `controllers:=false`，只加载状态广播器和仿真系统。追加 `model:=arm` 改用固定基座六轴和手臂控制器，预期 `nq=6, nv=6`，此时没有底盘话题。`operator:=true` 必须同时满足 `model:=robot controllers:=true`；它不改变上面默认/`model:=arm`/`controllers:=false`/`viewer` 行为。整机入口不会自动使能：manager 初始无源失能；默认 `gamepad:=true` 启动唯一 `gamepad_input`，需先用中立状态按一次 A 才使能（首次接管先输出一拍失能中立帧，下一拍起使能）；B 立即失能清零；ET08 仍需 SD2 中立释放后再 SD1 使能。各控制器只加载自带的正式基础 YAML：整机 `model:=robot` 且 `controllers:=true` 时先配置机械臂与底盘下层，再配置对应上层；`operator:=true` 时同样先配置云台下层再配置云台上层；`mhe:=true` 的 `mhe.yaml` 在所有基础 YAML 之后单独覆盖底盘上层。`model:=arm` 或 `controllers:=false` 不加载底盘基础 YAML。`operator` 参数只决定是否启动管理器、输入节点和原云台控制器组合，不改变各控制器默认的正式话题（上层 `/robot/command`、MIT 下层 `/robot/enable`）。Manager 每拍由同一仲裁快照先发布 `/robot/enable` 再发布 `/robot/command`。`gamepad_input` 默认只绑定回环 `127.0.0.1:9876`；WSL 镜像网络下 Windows 脚本默认 `--target 127.0.0.1` 即可，默认 NAT 网络下用 `wsl.exe -d Ubuntu-22.04 -u k2tok3 hostname -I` 查 WSL 私有 IPv4，通过 `gamepad_bind:=<WSL_IP>`（可选 `gamepad_peer:=<Windows 宿主机网关>`）启动本节点，并在 Windows 端用 `--target <WSL_IP>`；脚本只允许回环/私有/链路本地 IPv4 目标，不暴露公网。Windows 采集脚本为 `src/Management/input/gamepad/tools/gamepad_capture.py`，标准库 `ctypes` 调用 `XInputGetState`，100 Hz 单播 UDP，可经 WSL 共享路径由 Windows Python 直接运行。`keyboard_input` 的启动、订阅、授权回退和优先级已暂时断开，源码保留。

终端 B 核对整机接口。下面的域设置仅在当前终端有效，和终端 A 保持一致。

```bash
cd /home/k2tok3/myk/27_engibot_k2
source /opt/ros/humble/setup.bash
source install_sim/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
ros2 control list_hardware_components
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /chassis/imu --qos-reliability best_effort --once
ros2 topic echo /engibot_mujoco/base_pose --qos-reliability best_effort --once
ros2 topic echo /dynamic_joint_states --once
```

默认入口预期一个硬件系统、一个状态广播器和四个 active 控制器。硬件侧有 90 命令、75 状态。工具也可能列出两组控制器间的引用接口。默认四个控制器不控制云台，云台六个命令保持 unclaimed；只有 `operator:=true` 依次额外加载 `gimbal_mit_controller`、`gimbal_motion_controller`，此时是六个 active 控制器加状态广播器，并同时运行唯一 `engibot_manager_node`。

整机 operator 入口在终端 B 核对命令链路和控制器：

```bash
ros2 control list_controllers
ros2 topic hz /robot/command          # 50 Hz，Ctrl+C 结束
ros2 topic echo /robot/command --once
ros2 topic info /robot/command -v
ros2 topic hz /robot/enable           # 50 Hz，Ctrl+C 结束
ros2 topic echo /robot/enable --once
ros2 topic info /robot/enable -v
```

默认空闲时 `/robot/command` 的 `source` 为空、`swerve_epoch=0`、`gimbal_epoch=0`、`arm_epoch=0`、`gantry_epoch=0`、`sequence` 每帧递增；`/robot/enable` 的 `session` 为正整数、`sequence` 每帧递增、四通道 epoch 均为 0。默认操作入口为 `gamepad_input`（`/input/gamepad/raw`），Windows 端脚本发送原始 XInput；manager 同时订阅 `/input/et08/raw`，`source_priority` 默认 `['gamepad', 'et08']`。游戏手柄规则：中立状态（两摇杆在 0.06 径向死区内、扳机 0、LB/RB/X/Y/十字键未按、B 未按）按一次 A 使能，无需按键时序；首次切源先输出一拍失能中立帧（两路四通道 epoch 均为 0），下一拍 `/robot/command` 的 `swerve_epoch/gimbal_epoch/arm_epoch` 与 `/robot/enable` 对应通道都变为非零新代次（`gantry_epoch` 保持 0），同一快照 `sequence` 下 `swerve_manual_control`、`gimbal_manual_control`、`arm_manual_control` 同时为真，底盘车体系平移和转向、臂 `TELEOP`、云台单轴速度。映射：左杆 `vx=LY*3 m/s, vy=-LX*3 m/s`（径向死区 0.06、线性重标定、二维模长≤1）；右杆 `vx=RY*0.2, vy=-RX*0.2`（base_link）；扳机 `arm_vz=(RT-LT)*0.2`；LB/RB 云台 yaw `+/-2 rad/s`（左正右负）；十字键左右 yaw `+/-0.5 rad/s`（左正右负）、上下末端抬头/低头（base_link 右手系，抬头为 -0.5、低头为 +0.5 rad/s）；X/Y 滚转 `+/-0.5 rad/s`；相反键/扳机抵消。回中立即零运动请求但保留使能、三 manual 标志、模式与已授权通道 epoch，臂保持 TELEOP/Tracking 目标。持续推杆/按键保持活跃；在线空闲超过 `idle_timeout_s`（默认 0.5 s）且无其他活跃源接管时保留授权、模式和通道 epoch 并以同源零速度心跳继续；有活跃 ET08 时可被接管，切源先输出一拍失能中立帧并撤销旧授权，之后需重新按 A。B 优先于 A（同帧以 B 为准），失能事件跨 tick 锁存且每 tick 检查电平；Windows 发送端在 B 按下沿与连接断开跳变时递增 `disable_seq` 并随所有后续帧传到 manager，因此仅采到 B 的那帧或断开帧在 UDP/ROS 丢失也会在下一帧撤销授权，而普通单帧丢失且 `disable_seq` 不变不会误停；接收端重复心跳不刷新 manager 活性。离线、200 ms 心跳超时、`receiver_session` 或发送会话变化、快速重连、切源和 manager 重启都会撤销旧授权且不回放旧使能，需重新按 A。ET08 保持原行为，通过 SD 档位边缘完成接管和显式释放/使能（SD2 中立 -> SD1）；同一全局授权下 ET08 切换 SA 时，swerve/gimbal 撤选归零、机械臂保持非零锁姿代次并在进入手动臂选择时换新，切回再选换新代次；未手动选臂时 `/robot/command` 的 `arm_manual_control=false`、`arm_mode=ARM_LOCK`，但 `arm_epoch` 仍非零以提供空闲锁姿参考。键盘启动、订阅、授权回退和优先级暂时断开，源码保留。

### test 场地布局与轮地摩擦

`test` 场地范围和全部几何来自 `simulation/engibot_worlds/scenes/test/scene.xml`，物理、自由观察器和主摄像头使用同一份数据。范围 x ∈ [-3.6, 4.8]，y ∈ [-3.0, 3.0]，顶面 z=0；地面由 5 条相邻有限箱体组成，**不叠加同高无限平面**，所有水平接缝在 y = -2.2、-1.2、1.2、2.2 精确相接。

| 区域 | 位置与尺寸 | 材质 / 轮地滑动摩擦 | 说明 |
| --- | --- | --- | --- |
| 中央出生区 | y ∈ [-1.2, 1.2] 的整条正常路面，覆盖出生原点 | `normal` / 1.0 | 空旷，最近障碍为通道入口角点 (0.45, -1.3)，距原点约 1.376 m |
| 彩色分区路面 | 北侧 y ∈ [1.2, 2.2]；南侧 y ∈ [-2.2, -1.2]；外侧两条正常路面 y ∈ [-3.0, -2.2] 与 [2.2, 3.0] | `slippery` / 0.5（蓝）；`rough` / 1.2（橙）；`normal` / 1.0（灰） | 5 条有限地面箱体，材料颜色区分 |
| 上坡道与平台（+X） | 坡道顶面从 (1.8, 0) 到 (3.0, 0.15)，宽 1.6；平台 x ∈ [3.0, 4.2]，宽 1.6，顶面 z=0.15 | `normal` / 1.0 | 坡度 7.125°，坡道顶面与地面和平台顶面精确相接 |
| 低台阶（-X） | x ∈ [-2.4, -1.8]，y ∈ [-0.6, 0.6]，顶面 z=0.03 | `normal` / 1.0 | 3 cm 台阶，低于轮半径 6.5 cm 和底盘最小离地约 8.54 cm |
| 狭窄通道（-Y） | 两墙内侧面 x = ±0.45，净宽 0.90，y ∈ [-2.3, -1.3]，高 0.25 | `normal` / 1.0 | 零姿碰撞足迹宽约 0.569 m，单侧余量约 0.166 m |
| 机械臂工作台（+Y） | 台面顶 z=0.35，x ∈ [-0.7, 0.3]，y ∈ [1.45, 2.10]，四条 5 cm 方腿 | `normal` / 1.0 | 位于湿滑色带上，供机械臂接近和遮挡检查 |

摩擦目标值 1.0/0.5/1.2 和 `condim=3` 是示例值，非实测。`world_model` 为四个轮碰撞体与每个场地 geom 建立显式接触对，把材质摩擦写入轮地接触对的切向两方向并保持扭/滚转默认值，不设置 `solref/solimp`，也不修改 geom 默认摩擦、优先级或 solver 参数；其他机器人 geom 对场地的接触仍按原混合规则。零姿碰撞包络由 Description xacro 的车体、舵和轮碰撞几何计算，最大水平半径约 0.406 m，出生净空大于 0.9 m；正 X（坡道/平台）、负 X（台阶）、正 Y（工作台）、负 Y（通道）均有对应设施。

### rmuc_2027 官方场地（RMUC2027_V1.0.0.stp）

`rmuc_2027` 的 `scene.xml` 有 107 个有限箱体（无 `plane`）、材质 `normal`（friction 1.0、condim 3，示例值）和暂定红方出生 `(x=9.70, y=0.0, z=0.0, yaw=π)`，朝向场地中心 -X；蓝方候选为 `(-9.70, 0.0, 0.0, yaw=0)`。物理模型只有 19 个机器人碰撞 geom + 107 个场地箱体（126 geom），无 mesh（`nmesh == 0`），显式轮地接触对 428 个。

地面复核为沿 Y 的双坡屋脊，不是平面：上表面 `z(y) = -0.000999 - 0.026186 |y|` m（y=0 中线约 -0.000999 m，y=±8.0016 m 两端约 -0.210533 m，拟合残差 ≤0.001 m），背面/底面为水平面约 -0.301 m；`verify_scene.py` 独立输出 `[ground-evidence]`。出生 yaw=π 时四轮世界 y=±0.185 m 对称，轮心下地面顶面均为 -0.005843 m，**四轮对地高度差为 0**；`spawn z=0` 时轮心线处初始离地约 5.843 mm（轮宽外缘约 6.17 mm），落地只产生垂直小落距，不产生滚转偏差。出生点最近非地面代理约 1.09 m，相对 0.406 m 机器人水平包络余量约 0.68 m。完整来源、生成命令、碰撞近似误差、四轮/地面原始证据和局限见 `simulation/engibot_worlds/scenes/rmuc_2027/README.md`。

视觉侧 `visual.xml` 含 12 个量化颜色材质和 78 个二进制 STL 分块（2,454,017 面、117.02 MiB，单块 2～180,000 面，顶点烘焙到世界系且 `pos/quat` 为单位位姿）。`make_viewer_model()` 通过 `load_visual_scene()` 校验清单并在启动时用 `ViewerMeshes::add_stl()` 一次读入 VFS，添加 12 个视觉材质、78 个 mesh 资产和挂到 `world` 的 78 个视觉 geom；全部 mesh 资产设 `mjMESH_INERTIA_SHELL`（78 块静态检查显示 76 块开放薄壳、30 块非流形、1726 个退化三角形，但均满足 SDK 壳惯量条件：最小 4 顶点、最小 2 面、最小面积 0.00517 m²、特征值正且 A+B≥C）。有 `visual.xml` 时，查看器/相机副本把 `scene.xml` 的 107 个碰撞代理放入 `collision_group=2`：正常视觉只画 95 个视觉网格（17 机器人外观 + 78 场地），按 `V` 切到 Collision 后只画 126 个代理（19 机器人碰撞 + 107 场地），二者不叠加、代理不被 CAD 遮盖；`flat`/`test` 无 `visual.xml` 保持原 group 0 行为。物理插件不读取 `visual.xml`/STL，`MujocoSystem::load_model()` 仍拒绝 `nmesh != 0`。

### 窗口操作与退出验收

自由观察窗口（`viewer:=true`）操作不变：

| 输入 | 作用 |
| --- | --- |
| 左键拖动、Shift + 左键拖动 | 绕观察目标旋转，Shift 切换旋转方式 |
| 右键拖动、Shift + 右键拖动 | 在竖直平面或水平面平移 |
| 滚轮、中键拖动 | 缩放 |
| R | 以当前底盘位置恢复视角，关节和仿真时间保持不变 |
| V | 在 R2 外观与碰撞体之间切换：`flat`/`test` 保留 group 0 地面；`rmuc_2027` 正常视觉显示 95 个 CAD/机器人视觉网格，碰撞模式显示 126 个碰撞代理且不画 CAD |
| C | 显示或隐藏当前姿态的接触点，左上角给出接触数 |
| Esc、窗口 × | 只关闭窗口，仿真继续 |

主摄像头窗口（`cameras:=true`）是独立只读第一人称窗口：只响应 Esc 或窗口 × 关闭，不提供鼠标旋转/平移/缩放；禁用接触点、力、关节、坐标系、COM、凸包等调试标记，显示世界场地和 R2 外观网格（`rmuc_2027` 显示 78 个 CAD 场地块，不画 107 个代理），关闭阴影和反射，允许真实机械臂遮挡。`configure_camera_options()` 保留 `geomgroup[0]`（flat/test 地面）和 `geomgroup[visual_group]`，开启 `mjVIS_TEXTURE` 与 `mjVIS_STATIC`（后者缺失会被 `mjv_addGeoms` 丢弃 `world` 静态场地），关闭 collision 组；`mjv_updateScene()` 始终调用 `mjv_makeLights()` 构建头灯/模型光源，`mjVIS_LIGHT` 仅控制光源装饰几何，不参与实际光照。窗口初始 1280×720，并用 GLFW 宽高比约束保持 16:9；关闭该窗口不影响物理或其他窗口。未设置 `DISPLAY`、缺少可执行文件或 GLFW/OpenGL 初始化失败时有明确日志并回退/退出，仿真继续无窗口运行。

相机固定在 `base_link`（随 `gimbal_yaw_joint` 实际旋转），安装参数来自 `simulation/mujoco/urdf/config/mujoco_camera.yaml`，经 `mujoco_control.xacro` 写入 hardware 参数，物理、Viewer 和相机进程解析同一份 `robot_description`。当前值为**临时示例，未实测**：位置 `(0.350, 0.0, 0.160)` m（在 `base_link` 系），四元数 `[0.5, 0.5, -0.5, -0.5]`，把 MuJoCo 相机局部 -Z 对准 `base_link` +X（车头前方）、局部 +Y 对准 +Z（上方），垂直视场 60°，分辨率 1280×720，刷新 30 Hz。相机位于车体和肩部外观包络之外；Viewer/相机模型设置 `vis.map.znear = 0.001`，近裁剪距离约为 `0.001 × stat.extent`（`test` 场地约 5 mm；`rmuc_2027` 加入整场视觉网格后 `stat.extent` 变为约 32–45 m 量级，近裁剪约 0.032–0.045 m，仍小于相机到机身前端的约 0.292 m 净空；默认远裁剪 `100 × extent` 覆盖场地）。图像读取与时间戳只预留接口：`SceneRenderer::read_image()` 填充 `CameraImage{time,width,height,rgb}`，`SceneRenderer::timestamp()` 返回当前快照仿真时间；未实现 ROS 图像发布、图传或多摄像头，实时物理路径不渲染、不阻塞、不新增 `mj_step`。

1. 默认启动确认无窗口、无 `/engibot_mujoco/viewer_*` 快照话题。再用 `viewer:=true` 启动，检查整机棋盘地面、轮组、云台、机械臂与固定夹爪。初始镜头按 R2 零姿设置，跟随底盘的世界系 X/Y 平移。窗口加载期间控制器已经可以运行，首帧可能已经受重力影响。
2. 按 V 核对轮胎圆柱和箱体，再按 C 放大观察轮地接触。执行下方底盘与手臂命令，对照 `/joint_states`、底盘位姿和窗口时间。云台没有既有控制器主动驱动，随真实仿真状态显示。
3. 分别用 Esc 和窗口 × 退出，终端 B 重查 `ros2 control list_controllers`、`ros2 topic hz /joint_states` 和 `ros2 topic hz /engibot_mujoco/base_pose`。整机四控制器和状态广播器应仍 active，时间戳应持续变化。用 Ctrl+C 结束每条 `hz` 命令。再次启动时保留窗口，在终端 A 按 Ctrl+C，确认窗口、仿真都退出。若仿真进程异常退出，launch 也会结束窗口。
4. `controllers:=false` 只检查状态广播器。`world:=test` 检查灰/蓝/橙分区、坡道平台、3 cm 台阶、0.90 m 净宽通道和机械臂工作台；V 切换碰撞体时静态场地保留材质颜色。`world:=rmuc_2027` 检查官方 CAD 地面双坡、107 代理隐藏时的 78 块场地视觉、按 V 切到代理视图无 CAD 遮盖、出生点红方机器人在观察器初始焦点内、第一人称窗口看到场地和机器人外观，以及 `operator:=true` 启动唯一 manager、默认 gamepad_input 与六控制器且不启动键盘终端。`cameras:=true` 检查第一人称固定视角、云台 yaw 转动时画面朝向跟随、手臂进入视野时的真实遮挡，并在关闭相机窗口后确认 `/joint_states` 继续更新；同时开 `viewer:=true cameras:=true` 检查两个窗口都订阅同一次运行的同一快照流，关闭任一窗口物理不中断。`model:=arm` 只检查固定臂和关节状态，沿用原模型的无地面设置；相机仍可单独打开。单独执行 `env -u DISPLAY ros2 launch engibot_mujoco simulation.launch.py cameras:=true viewer:=true` 可验证缺显示时的日志和无窗口回退。

缺少窗口程序或 `DISPLAY` 时，launch 不创建快照流。GLFW、OpenGL 或网格加载失败时，查看窗口进程日志，主仿真仍可独立运行。若出现 `Missing installed R2 mesh`，检查已 source 的 Description 安装目录；若出现 `Unknown world`，检查 `engibot_worlds` 安装目录的 `scenes/<world>/scene.xml`；若出现 `Missing declared visual mesh file`，检查安装目录的 `scenes/rmuc_2027/visual.xml` 与对应 `assets/` 文件（错误会同时打印两者路径）。若 `glxinfo -B` 显示 `llvmpipe`，WSLg 在用 CPU 进行软件绘制，帧率和 1 kHz 调度可能受影响。用 V 切到碰撞体可减少绘制负担。没有收到快照时显示等待提示，超过 0.5 s 没有新帧则保留上一帧并标记 `NO NEW STATE`。

### 验证底盘和手臂（整机 operator 入口）

整机只保留正式控制链，`operator` 参数只决定是否启动管理器、输入节点和原云台控制器组合：上层运动、模式和参考代次只通过 `/robot/command` 进入，下层电机授权只通过 `/robot/enable` 进入已加载的控制链。云台由 `gimbal_motion_controller` 单独收取 `/robot/command` 并写相对角速度参考，`gimbal_mit_controller` 从 `EnableReceiver` 收取 `/robot/enable` 并核对参考槽 4 后负责执行；机械臂和底盘同样由上层写参考、下层独立查授权。`/robot/enable` 只含 `session/sequence/四通道 epoch`（整机入口当前加载三个 MIT 下层，`gantry_epoch` 为 Manager 保留通道），不含运动、模式或手柄信息。旧调试模式及其话题/服务已移除，任何 `operator` 参数值下都只创建正式 `/robot/command`、`/robot/enable` 和链式引用接口。

在 Windows 终端启动采集脚本：`python \\wsl.localhost\Ubuntu-22.04\home\k2tok3\myk\27_engibot_k2\src\Management\input\gamepad\tools\gamepad_capture.py --target 127.0.0.1 --port 9876`（默认 NAT 网络改用 `--target <WSL 私有 IP>` 且 WSL 端 `gamepad_bind:=<同一 IP>`）。中立状态按 A（首拍切源中立，下一拍使能）-> 推左杆观察底盘车体系平移 -> 推右杆观察臂 TELEOP 末端平移 -> 按 RT/LT 观察末端升降 -> 按 LB/RB 观察云台 yaw 速度 -> 按十字键左右观察末端偏航、上下观察抬头/低头 -> 按 X/Y 观察滚转 -> 松开所有输入回中，确认零运动请求且已授权通道 epoch/三 manual 标志保留 -> 按 B 立即失能清空两路四通道 epoch -> 重新按 A 得到更大通道代次。静止超过 `idle_timeout_s` 且无其他活跃源接管时授权保留，零速度心跳继续，再推杆无需重新按 A；ET08 活跃时可接管，旧手柄授权撤回。每一步在终端 B 观测：

```bash
ros2 topic echo /robot/command --once
ros2 topic echo /robot/enable --once
ros2 topic echo /dynamic_joint_states --once
ros2 topic echo /joint_states --once
ros2 topic echo /engibot_mujoco/base_pose --qos-reliability best_effort --once
ros2 topic hz /joint_states
```

预期：按 A 后（首拍切源中立帧两路四通道 epoch 均为 0，下一拍起）`/robot/command` 与 `/robot/enable` 来自同一快照，`sequence` 相同、swerve/gimbal/arm 三路已授权通道 epoch 非零且逐通道一致（`gantry_epoch` 保持 0）；`/robot/command` 中 `source=gamepad`，`swerve_manual_control/gimbal_manual_control/arm_manual_control=true`，`arm_mode=2`（TELEOP）；`/robot/enable` 的 `session` 为 Manager 正整数会话，三路已授权通道 epoch 与 `/robot/command` 对应字段相同（`gantry_epoch` 保持 0）。左杆推满约 `chassis_twist` 3 m/s（右推 vy=-3 m/s），右杆推满臂 vx/vy 约 0.2 m/s（base_link），RT/LT 满量程臂 vz 约 +/-0.2 m/s，LB/RB 云台 `gimbal_yaw_rate` 约 +/-2 rad/s，十字键左右臂 wz +/-0.5 rad/s、上下抬头 -0.5 / 低头 +0.5 rad/s，X/Y 滚转 +/-0.5 rad/s，相反键抵消；回中后各速度/角速度为 0 但仍使能且三 manual/模式/已授权通道 epoch 保留（`gantry_epoch` 保持 0），臂保持 TELEOP/Tracking 目标。按 B 后立即 `/robot/command` 四通道 epoch=0、速度清零且 `/robot/enable` 四通道 epoch=0；重新按 A 得到三路已授权通道更大的新代次（同机 manager 重启后的首个授权也应严格大于旧值，旧心跳/旧 A 按住不能自动使能；`gantry_epoch` 保持 0）。底盘按车体系速度运动；云台默认保持，非零 yaw_rate 切换为速度控制，无 pitch 执行、无上层稳定器。手臂 TELEOP 用 `base_link` 末端速度经 `CartesianStrategy` + Pinocchio 限位限速生成参考，Arm MIT 处于 Tracking；robot 链路含 15 槽（尾槽 `execution_mode`，0=释放、1=重力、2=跟踪、3=手动锁姿、4=未手动选中时的空闲锁姿），下层独立核对 `EnableReceiver` 的 `arm_epoch` 与参考槽 13 后才允许非零使能；失能/超时/缺少参考/换代时控制器锁姿或失能并打印原因。若链路无输出，检查六控制器是否 active、`/input/gamepad/raw` 是否持续更新且 `is_online=true`、`/robot/command` 与 `/robot/enable` 是否 50 Hz、两路同一通道 epoch 是否一致、IMU `frame_id` 是否为 `dummy_link`、反馈是否超过 0.1 s，以及 `/robot/command` 的 epoch/sequence 是否变化。原 MPC 解有效期至多 10 ms，WSL 调度抖动可能影响跟踪。

无输入、Manager 未启动或未授权时只走正式链的失能路径：上层只从 `/robot/command` 取引用，无有效命令时不产生可执行参考；下层只从 `/robot/enable` 取授权，缺失、过期、零 epoch 或代次不符时清空旧输出并保持失能/原安全状态。不存在调试回退入口，也不会自动使能。

整车移动时域估计默认关闭。整机控制器启动命令可追加 `mhe:=true`，在底盘上层基础 YAML 之后单独覆盖底盘上层的 `config/mhe.yaml`，在仿真中启用异步估计与修正。它使用上一步施加的关节力矩和当前编码器、陀螺仪反馈，不订阅仿真位姿。固定臂和 `controllers:=false` 不加载底盘链，不能打开该选项。估计与修正的单独开关、诊断含义及复现实验见 [整车 MHE 说明](../../src/Controller/lib/estimation/mhe/swerve/README.md)。

云台上下层的参数归属、参考槽顺序、有效零速和失能的区别见 [Controller 说明](../../src/Controller/README.md)。更改 `joint` 或 `command_timeout_s` 时应同步两份云台 YAML。自定义 `operator_command_topic`、`max_yaw_rate` 写在上层；正式下层参数 `enable_topic` 默认 `/robot/enable`，`command_timeout_s` 用于检查 Manager 授权新鲜度；`enable_timeout_s` 仅用于机械臂和云台 MIT 等待本地电机使能确认，下层不再有 `operator_command_topic`。底盘两份基础 YAML `swerve_mit_controller.yaml` 与 `swerve_mpc_controller.yaml` 覆盖模式、话题、超时、跟踪增益和功率等常用参数；`joints` 固定八轴表只在 `swerve_reference.hpp` 中定义，不写入 YAML；底盘没有独立使能确认超时，`mhe.*` 仍只放在独立的 `mhe.yaml`。

旧 `OperatorCommand.msg` 字段与新增 `EnableCommand.msg` 不兼容：必须清理 CMake 缓存后统一重建 `input_interface`、`operator_command`、`engibot_manager` 和六个控制器并同时重启，新旧节点不能混跑。通道代次依赖同机单调微秒时钟加 last+1 下限；正常进程重启不复用旧代次，系统重启会重置单调时钟不保证跨重启唯一，超过 `2^53-1` 时失能。

## 源码分工

| 路径 | 用途 |
| --- | --- |
| `CMakeLists.txt`、`package.xml`、`engibot_mujoco.xml` | 固定 SDK 查找范围和运行时路径，向 hardware_interface 注册插件，安装启动文件和文档 |
| `src/robot_model.*`、`src/model.cpp` | 共用 URDF 解析、接触过滤、轮碰撞体命名、自由基座与出生位姿、相机创建；物理插件另按名绑定关节和限位 |
| `src/world_model.*`、`../engibot_worlds` | 场地资源包读取、校验、`world_directory()` 安装路径和静态 geom/材质/显式轮地接触对构建；`flat`/`test`/`rmuc_2027` 数据与格式说明 |
| `src/snapshot.hpp`、`src/render.*` | 预分配单帧时间和状态、布局校验、位置阶段恢复；窗口共用的场景渲染（`maxgeom=512`、关闭阴影/反射）与预留图像接口 |
| `src/viewer_model.*`、`src/viewer.cpp`、`src/camera.cpp` | 解析机器人外观和场地 `visual.xml`/STL（仅查看器/相机副本，VFS + shell inertia）、材质与分组、相机选项和初始视角；自由观察窗口和固定主摄像头第一人称窗口 |
| `src/mit.hpp` | 无 ROS 和 MuJoCo 依赖的关节侧 MIT 计算，可独立复用 |
| `src/mujoco_system.hpp`、`src/mujoco_system.cpp` | 实现生命周期、六命令五状态、单一时钟和底盘反馈 |
| `launch/simulation.launch.py` | 复用已有控制器插件，提供整机、固定六轴、场地/相机和显式 `operator:=true` 六控制器 + 唯一 manager + 默认 gamepad_input（可选 ET08）入口；控制器只加载各自正式基础 YAML（上层默认 `/robot/command`，MIT 下层默认 `/robot/enable`），并按先下层后上层的顺序配置 |
| 本包的 `urdf/engibot_mujoco.urdf.xacro`、`urdf/control/mujoco_control.xacro` | 共用 R2 几何与惯量，分开声明各后端控制接口；MuJoCo 后端输出相机配置 |
| 本包的 `urdf/config/mujoco_camera.yaml` | 临时主摄像头安装与渲染参数，沿用现有 urdf 目录安装 |
| Description 的 `urdf/control/joint_interfaces.xacro`、本包的 `urdf/engibot_arm_mujoco.urdf.xacro` | 为末端声明增加默认开启的开关，复用原有六轴动力学入口。原安装规则已包含整个 urdf 目录 |

## 场地加载接口与 RMUC 2027 视觉资源接入

- 场景目录固定为 `engibot_worlds/scenes/<world>/scene.xml`，同目录可选 `visual.xml` 与 `assets/`。`world` 通过 launch 参数选择并写入 `robot_description` 的 hardware 参数 `world`；缺省 `flat`。`world_model::world_directory(name)` 统一校验名称并解析安装路径，`load_world(name)` 解析并严格校验 `version`、`name`、`spawn`、`materials`、`geoms`，未知或损坏场地抛出带路径的错误；`MujocoSystem::on_init()` 捕获并记录 `Model error: ...` 后返回 ERROR。物理解析器仍只接受 `box` 和 `plane`；`add_world(spec, scene)` 统一创建静态 geom、材质和轮地显式接触对，物理和查看器/相机模型都调用同一函数，物理侧 `nmesh == 0` 为硬约束。
- 场地视觉清单 `visual.xml` 只在 `viewer_model` 中读取：`load_visual_scene(scene_dir)` 无可选文件时返回空场景（`flat`/`test` 行为不变），存在时严格校验版本/名称/材质唯一性/相对路径存在/二进制 STL 头与 `faces` 一致/1～200000 面/位姿与 rgba；缺失声明文件会抛出含缺失文件完整路径和 `visual.xml` 路径的错误。`ViewerMeshes::add_stl()` 在查看器/相机启动时一次性把 STL 读入 VFS（`mj_addBufferVFS`），不进入物理加载或实时控制/渲染循环的磁盘读取；`make_viewer_model()` 添加视觉材质、mesh 资产（`inertia=mjMESH_INERTIA_SHELL`）和挂到 `world` 的视觉 geom（group 1，`contype=conaffinity=0`，`mass=density=0`，保留清单原有 material/rgba，不被机器人配色覆盖）。
- 当可选视觉存在时，查看器/相机副本把 `scene.xml` 的代理 geom 设为 `collision_group=2`；`viewer` 的 `V` 在视觉组 1 与碰撞组 2 间切换，`camera.cpp` 通过 `configure_camera_options()` 只显示 group 0（flat/test 地面）与视觉组 1，并启用 `mjVIS_TEXTURE`、`mjVIS_STATIC`；`mjv_updateScene()` 始终构建头灯/模型光照，`mjVIS_LIGHT` 仅控制光源装饰几何。`SceneRenderer` 的 `maxgeom=512` 覆盖 221 个模型 geom（正常视觉 95、碰撞模式 126），`flat`/`test` 仍沿用原 group 0 与棋盘地面行为。
- 当前官方场地 `rmuc_2027` 的 `scene.xml`/`visual.xml`/`assets/` 已按上述约定放置，安装由 `engibot_worlds` 的 `install(DIRECTORY scenes ...)` 自动完成；生成工具在 `engibot_worlds/tools/rmuc_2027/`，不随包安装。详尽的来源、转换、格式、误差和使用限制见 `engibot_worlds/scenes/rmuc_2027/README.md`。

## 窗口与物理的分工

- launch 只展开一次 xacro。启用任一窗口时，在这次运行的内存 XML 中附加唯一 `viewer_topic`，将同一份 `robot_description`（含 `world`）传给物理、Viewer 和主摄像头进程。物理插件始终保留 `discardvisual=true`。窗口只在自己的 XML 副本中设置 `discardvisual=false` 和 `strippath=false`，用 ament 索引解析 `package://engibot_description/`。SDK 读取原有 `origin` 与 `scale`，10 份米制网格复用为 16 个实例，后舵和后轮保留绕局部 Z 轴的 π 旋转。外观组质量、密度、`contype`、`conaffinity` 均为零。STL 不带配色，按部件着色以辨别转动关系；场地静态 geom 在 `flat`/`test` 保持场景材质颜色和 group 0；有 `visual.xml` 的 `rmuc_2027` 在窗口副本中改为 group 2 代理，另从清单加载 78 个场地视觉网格到 group 1，物理无场地视觉网格。
- `MujocoSystem::write()` 是唯一调用 `mj_step` 的地方，整机 1 ms 步长不变。每约 10 ms 仿真时间尝试一次 `RealtimePublisher::trylock()`，成功后用 `mj_getState` 把同一物理步的 `time + qpos + qvel` 放入预分配的 `Float64MultiArray`。整机 44 个数，固定臂 13 个。忙时跳帧，发布线程处理 DDS，双方 best effort、深度 1。窗口关闭后该轻量发布器随硬件继续存在，cleanup、error、shutdown 或析构时回收。重新 configure 会按同一话题重新发布，窗口无需重启。
- 自由观察窗口和主摄像头窗口各自拥有自己的 `mjModel`、`mjData` 和 OpenGL 上下文，共用 `SceneRenderer` 的快照应用和渲染代码。GLFW 事件、ROS 单线程回调和渲染都在各自进程主线程。先校验关节名、类型、qpos 与 dof 地址，再 `mj_setState` 和 `mj_fwdPosition`。这样接触点、相机位姿与显示姿态同帧，避免把上一步积分前的接触数组配到新位置。这里显示几何接触点，不推算力，也不再次积分。窗口限速约 30 帧/秒，关闭阴影和反射，网格处理、垂直同步均不进入控制回调；`cameras` 窗口固定使用 `mjCAMERA_FIXED` 与模型主相机，不绑定鼠标/缩放，通过 `configure_camera_options()` 禁用调试标记但保留 `mjVIS_TEXTURE` 与 `mjVIS_STATIC`（保持世界视觉显示），保持 16:9 宽高比，仅渲染时读取快照，不推进物理。
- 依据为本机 SDK 的 `sample/basic.cc` 与 `include/mujoco/mujoco.h`、[MuJoCo 可视化](https://mujoco.readthedocs.io/en/stable/programming/visualization.html)、[位置阶段和碰撞检测](https://mujoco.readthedocs.io/en/stable/computation/index.html#simulation-pipeline)以及 [GLFW 主线程要求](https://www.glfw.org/docs/3.3/intro_guide.html#thread_safety)。

## 模型与边界

- R2 的 `dummy_link` 质量为 11.043117717 kg。底盘含四舵四轮 16.051073461 kg，旋转侧 `base_link` 及手臂 11.730493018 kg。全车 27.781566479 kg。悬架固定，图传在 `link_3`，夹爪在 `link_6`。仿真的 `effector_joint` 为固定帧，实机保留原活动接口。
- `src/robot_model.cpp` 只向 `mjSpec` 添加一个自由关节、轮碰撞体命名、轮半径抬升和出生位姿（x/y/z/yaw），不再添加场地；`src/world_model.cpp` 负责场地平面/有限箱体、材质、出生点和显式轮地接触对。URDF 根始终为 `dummy_link`。四个舵轴位于 (±0.180, ±0.185, −0.0623826894155) m，轮心沿局部 X 前后偏移 ±0.000278860091 m。轮轴 +Y，舵轴 +Z。初始抬高量从各轮的舵轴、轮心和碰撞中心高度及轮胎半径计算，底盘原点 z=0.1273826894155 m，轮心 z=0.065 m。物理 `flat` 默认仍是单个无限平面，和原行为一致；`test` 为有限箱体，无叠加同高平面；`rmuc_2027` 为 107 个有限箱体（双坡地面，无平面）和 428 个显式轮地接触对，`nmesh == 0`。
- `HardwareInfo.original_xml` 保留 ROS 外观。物理插件通过 `discardvisual=true` 跳过外观，`inertiafromgeom=false` 保留 URDF 显式张量。4.1.0 的 `mj_parseXMLString` 静态解析得到整机 15 关节、11 圆柱、8 盒体、0 mesh，固定六轴为 3 圆柱、6 盒体、0 mesh；场地 geom、材质和相机在 spec 阶段按数据添加。物理 `nmesh == 0` 在 `load_model()` 检查。上述数量未执行 `mj_compile` 或仿真。
- 同一刚体和直接父子沿用默认过滤。额外屏蔽 `base_link/link_1` 组内和 `link_4/link_5/link_6` 组内的相互接触，避免固定基座融合及腕部简化体造成虚假碰撞。其他组间及对地接触保留。场地显式轮地接触对只覆盖四个轮碰撞体与场景 geom，不添加其他碰撞对；摩擦目标值和非实测说明见 `engibot_worlds/README.md`。手指固定，仅有近似外形，未模拟开合、夹持或弹性悬架。
- 整机按参考工程零姿启动，底盘水平，关节位置、速度、命令均为零。硬件激活只开始推进，电机初始失能，手臂会受重力运动。停用清命令和力矩、冻结状态，再激活从原位继续。cleanup 后重新 configure 或重启才回到初态。非法使能、有效指令非有限、物理警告、负周期或周期超过 100 ms 会清力矩、返回 ERROR，并将反馈年龄置为无穷、状态码置为 NaN，避免伪造达妙故障码。

## 时钟与接口

`read → update → write` 由 controller_manager 同步调用。默认 1000 Hz、`use_sim_time=false`，以传入周期累计整数纳秒，按 URDF 中 1 ms 物理步长推进，余数留到下个周期。所有轴每子步共用一次 `mj_step`，每步按最新关节状态重算力矩。目标为实时 1 倍速，不发 `/clock`。原控制器的超时与反馈年龄使用 `steady_clock`。

每轴命令为 `position / velocity / effort / kp / kd / enable`，状态为 `position / velocity / effort / feedback_age / error_label`。关节侧单位为 rad、rad/s、N·m，增益分别为 N·m/rad 和 N·m·s/rad。`reference_sequence` 仅用于控制器间传递；`enable_epoch` 槽由上层转交 Manager 对应通道代次，机械臂下层参考固定 15 槽并在尾部包含 `execution_mode`（0=释放、1=重力、2=跟踪、3=手动锁姿、4=未手动选中时的空闲锁姿）。手臂前馈已含控制器计算的重力补偿，底盘 MIT 输出零增益。仿真不反转方向，不再换算减速比。

```text
effort = effort_ff + kp * (position_cmd - position) + kd * (velocity_cmd - velocity)
```

命令先受 `dm_motor_params.yaml` 协议范围和已有 URDF 位置、速度范围约束。合力矩取电机与 URDF 力矩上限的较小值。失能立即清力矩。使能在有效物理步后确认。状态 `effort` 为最后实际施加的关节力矩，`error_label` 为 0 失能、1 使能，`feedback_age` 为距有效物理反馈的秒数。单独读取不会刷新时间。

底盘按参考工程 200 Hz 输出世界系 `/engibot_mujoco/base_pose` 和 `/chassis/imu`。IMU 输出底盘四元数和车体系角速度，供 MPC 使用 `angular_velocity.z`，线加速度标记为不可用。无独立 IMU 噪声、偏置模型或云台 IMU 数据流。

实现依据可查 [Humble 的 URDF 解析器](https://github.com/ros-controls/ros2_control/blob/humble/hardware_interface/src/component_parser.cpp)、[控制循环](https://github.com/ros-controls/ros2_control/blob/humble/controller_manager/src/ros2_control_node.cpp) 和 [MuJoCo URDF 扩展](https://mujoco.readthedocs.io/en/stable/modeling.html#urdf-extensions)。实际 SDK 接口以本机 4.1.0 头文件为准。

## MuJoCo 主摄像头配置

`urdf/config/mujoco_camera.yaml` 保存仿真主摄像头的临时安装和渲染参数，由 `urdf/control/mujoco_control.xacro` 在仿真入口中读入并写入 `robot_description` 的 hardware 参数，随现有 `install(DIRECTORY launch urdf …)` 安装到 `share/engibot_mujoco/urdf/config/`。相机由 `engibot_mujoco` 的 `robot_model` 挂到实际随云台 yaw 旋转的 `base_link`；位置和四元数为示例值，未实测，注释说明了 MuJoCo 相机局部 -Z 视轴和 +Y 朝上的轴向约定。分辨率 1280×720、垂直视场 60°、显示频率 30 Hz；自由观察器、主摄像头和物理共享 `engibot_worlds` 的同一场景定义。硬件和 Gazebo 后端不包含该 MuJoCo 相机参数。

## MuJoCo 关节摩擦与阻尼

`urdf/config/arm_joint_dynamics.yaml` 是机械臂六轴的唯一参数源，`urdf/config/gimbal_joint_dynamics.yaml` 是云台 `gimbal_yaw_joint` 的唯一参数源。`engibot_description/urdf/geometry/arm.xacro` 仅在传入非空 `dynamics_file` 时读取前者，并在 `joint_1`～`joint_6` 的 `<joint>` 内各生成一个 `<dynamics damping="..." friction="..."/>`；`engibot_description/urdf/geometry/gimbal.xacro` 同样仅在传入非空 `dynamics_file` 时读取后者，只为 `gimbal_yaw_joint` 生成一个，云台不进入机械臂的六轴循环。整机入口 `engibot_mujoco.urdf.xacro` 同时传入臂与云台的参数文件，固定臂入口 `engibot_arm_mujoco.urdf.xacro` 只打开臂且不含云台。硬件、Gazebo 和 `engibot_arm_dynamic.urdf.xacro`（Pinocchio 控制模型及其安装的 `engibot_arm_dynamic.urdf`）保持 `include_dynamics=false`，不含任何 `<dynamics>`；轮、舵、夹爪和 `effector_joint` 不变，不重复注入。MuJoCo 官方 main `src/xml/xml_urdf.cc:438-441` 将 URDF `dynamics` 的 `damping` 写入 `pjoint->damping`、`friction` 写入 `pjoint->frictionloss`，编译后对应 `mjModel` 按关节 dof 的 `dof_damping` 与 `dof_frictionloss`；单位分别为 N·m·s/rad 与 N·m，均为关节输出侧。J1～J6 的 `gear_ratio` 均为 1（外部传动 1:1，ref/k2 的 `arm_control.xacro`/`joint_interfaces.xacro` 均未覆盖默认值），云台 `gimbal_yaw_joint` 在 `joint_interfaces.xacro` 显式设为 1.0，四驱的 0.821 不适用于手臂或云台，不叠乘内部减速比。

| 关节 | 电机型号（`motor_type`） | `gear_ratio` | URDF effort N·m | frictionloss (URDF `friction`) N·m | damping (URDF `damping`) N·m·s/rad | 来源与可信度 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `joint_1` | DM6248P | 1 | 97 | 0.3512336196347991 | 1.8730653503706878 | ref 旧 `arm6_identified.yml` `fc`/`fv` 对称项；试仿真初值，低可信度，未验证 |
| `joint_2` | DM10010 | 1 | 150 | 0.6319999957840692 | 3.2058474570798388 | 同上 |
| `joint_3` | DM8009 | 1 | 40 | 0.2 | 1.0 | OpenArm V1 `motor_DM8009` 类（注释称实机 DM8009P）；DM8009 同系列近似，非精确匹配、非实测 |
| `joint_4` | DM4310 | 1 | 7 | 0.04 | 0.9 | OpenArm V1 `motor_DM4310` 类；型号匹配的仿真参考，非实测 |
| `joint_5` | DM4310 | 1 | 7 | 0.04 | 0.9 | 同上 |
| `joint_6` | DMG6220 | 1 | 2.7 | 0.08757704686980465 | 0.2550102807410262 | ref 旧 `arm6_identified.yml` `fc`/`fv` 对称项；试仿真初值，低可信度，未验证 |

云台 `gimbal_yaw_joint`（`motor_type=DM8009`，`gear_ratio=1.0`，continuous 无 URDF 限位）由 `gimbal_joint_dynamics.yaml` 单独配置：frictionloss (URDF `friction`) 0.2 N·m、damping (URDF `damping`) 1.0 N·m·s/rad。依据与 J3 相同，为 OpenArm V1 `motor_DM8009` 的 DM8009 同系列仿真近似，非精确匹配、非实测；不加入上表六轴，也不作为第七轴混入机械臂循环。

- 型号来自 `engibot_description/urdf/control/joint_interfaces.xacro:154-214` 的 `motor_type` 与 `engibot_description/urdf/config/dm_motor_params.yaml` 的协议量程（J1 p/v/t=3.14159/20/120，J2 3.14159/20/200，J3 3.14159/45/54，J4/J5 3.14159/30/10，J6 3.14159/45/10）；仓库内没有电机铭牌或 BOM 直接证据，仍需与实际固件核对。OpenArm V1 的一手来源为 `v1/components/common.xml:21-35` 与 `v1/components/right_arm.xml:28,39,49,61,73,85,97`：`motor_DM8009` 为 0.20/1.0、`motor_DM4340` 为 0.10/0.9、`motor_DM4310` 为 0.04/0.9；这些是 V1 项目仿真默认/参考值而非厂家实测，注释写明阻尼参考 motor readouts、gearbox contributions unconfirmed。k2 手臂没有 DM4340，不按轴序套用；云台 `gimbal_yaw_joint` 的 `motor_type=DM8009` 来自 `engibot_description/urdf/control/joint_interfaces.xacro:142-151`，与 J3 采用同一 DM8009 同系列近似依据。
- J1/J2/J6 的 ref 旧拟合来自 `27_engibot_ref/ros2_ws/src/arm_identification_controller/model/arm6_identified.yml:48-59`（4 轨迹 SDP/LMI，500 Hz、120k 样本）。核对：`arm6_model.json:74-118` 的关节顺序/限位/effort 与 k2/ref 一致，`arm6_sympybotics_model.py:7-21` 的 DH 行均为 `q + 常数`（关节速度和轴序同号）；ref `validate_identified_export.py:27-32` 与 `replay_arm_ekf.py:61-68` 的摩擦为逐关节对角 `fv*dq + fc*sign(dq) + fo`，`fv` 单位 N·m·s/rad、`fc`/`fo` 单位 N·m（`27_engibot_temp/audit_dynamics/20260927_0148/audit_report.md` 参数定义），`fv`/`fc` 为正的阻力幅值且可按轴独立取用；硬件 `motor_system.cpp:923-930,1105-1140` 以 `direction*gear_ratio` 换算反馈与命令，手臂 `gear_ratio=1`，因此数值是输出端软件 SI 口径，但没有独立轴端力矩传感器校准，且旧 DH 惯量帧不相同、被现行 URDF loader 拒绝（`model/README.md:36-43`、`docs/arm_ekf_offline_validation.md:18-27,71-75`）。这里只复制 `fc`/`fv` 数值作试仿真，不加载旧 DH 模型，不使用其余轴拟合、`fo`、armature 或 EKF 拟合。旧拟合 `fc*sign(v)` 是库仑摩擦幅值，而 MuJoCo `frictionloss` 是可在速度为零时也起作用（保持）的干摩擦约束；MuJoCo 无 `fo` 偏置，符号项映射为干摩擦约束属于工程近似，不宣称已验证物理一致。
- 遥操速度上限取自 `src/Controller/core/arm/arm_motion_controller/config/arm_motion_controller.yaml` 的 `teleop_joint_velocity_limit = [2.0, 1.5, 2.0, 3.0, 3.0, 3.0]` rad/s。按 `frictionloss + damping * v_teleop` 静态估算：J1 4.097 N·m（97 的 4.22%）、J2 5.441（3.63%）、J3 2.200（5.50%）、J4 2.740（39.14%）、J5 2.740（39.14%）、J6 0.853（31.58%）；腕部比例较高，URDF 速度上限处 J4/J5 的阻尼项约 18.90 N·m（>7）、J6 约 8.10 N·m（>2.7）。该静态对比只估算被动摩擦/阻尼项，不含重力、惯量、加速度、实际饱和与接触，不能据此宣称偏摆已消除；需编译后做零值对照和实机/仿真验证。云台 yaw 的 0.2 N·m / 1.0 N·m·s/rad 同为同系列仿真近似，未实测，也不在本表六轴估算内。
- 回到零值对照：备份 `urdf/config/arm_joint_dynamics.yaml` 与 `urdf/config/gimbal_joint_dynamics.yaml`，把六轴和云台 `gimbal_yaw_joint` 的 `friction` 与 `damping` 全部改为 `0.0`（保留键和 xacro），重新编译 `engibot_mujoco` 后展开 `engibot_mujoco.urdf.xacro` 和 `engibot_arm_mujoco.urdf.xacro`，确认整机七个、固定臂六个 `<dynamics damping="0.0" friction="0.0"/>`（或编译后 `mjModel` 的对应 `dof_damping`/`dof_frictionloss` 全为 0），再用相同遥操轨迹与当前值比较；恢复原值并重编译。硬件、Gazebo、Pinocchio 的展开结果始终不含 dynamics。
