# Gazebo Fortress 整机物理仿真

入口为 `engibot_robot.launch.py variant:=gazebo`。`mock` 保留原 MockSystem，适合无图形的接口和状态机检查。`hardware` 保留 GuardedCanSystem 和原配置要求。`gazebo` 由 Gazebo 模型插件创建唯一的 `/controller_manager`，由 `MitSimSystem` 占有一套 16 轴接口。统一控制器仍是唯一运行中的命令所有者，两个 spawner 只配置到 inactive。ET08 串口默认关闭，机内 IMU 和关节状态来自仿真。少量共享代码变更处理 Humble Controller Manager 已用 YAML 自动声明参数的情形，已有参数和默认值均由 `Profile::load` 按原规则读取。已装配的旧 mock 工作区保持原样。 [三种入口](launch/engibot_robot.launch.py#L15) · [唯一仿真 Manager](../engibot_gazebo_reference/urdf/robot_gazebo.urdf.xacro#L22) · [Humble 2.53.1 参数与时钟](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/controller_manager.cpp#L2518-L2548)

## 从本地 ref 借用什么

| 职责 | ref 实际路径 | v3 实现 |
| --- | --- | --- |
| Fortress 启动和观察 | `robot_bringup/launch/gz_full_flow_et08.launch.py:41–100,151–172` 使用 `ign gazebo`、实体生成、时钟/IMU/真值桥接与 inactive spawner | 保留服务器与 UI 分离、暂停起步和单向桥接。默认没有自动场景、步骤发布或控制器切换，用户先解暂停再显式激活。 |
| 力矩执行 | `robot_description/urdf/robot_full_flow_gz.urdf.xacro:103–136` 用 stock GazeboSimSystem 声明 15 个 effort。`robot_controller/src/arm/arm_controller.cpp:1108–1145` 和云台 `gimbal_controller.cpp:539–546` 在仿真分支算力矩 | 保留 v3 六个命令字段，`MitSimSystem` 在仿真边界算力矩，继承 v3 统一授权、模式与看门狗。16 轴包含默认禁用且无夹持几何的 effector。 |
| 轮组接触、世界真值与 IMU | 同一 ref 模型 `55–102,137–184` 用球形接触、WheelSlip 与真值/IMU | 使用 k2 的轮距、半径和轴方向，仿真专用惯量和简化接触。不启用未标定的滑移模型，保留真值和随云台旋转的 IMU。 |

[本地 ref 启动](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/robot_bringup/launch/gz_full_flow_et08.launch.py#L41) · [本地 ref 模型](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/robot_description/urdf/robot_full_flow_gz.urdf.xacro#L55) · [本地 ref arm 力矩分支](/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/robot_controller/src/arm/arm_controller.cpp#L1105)

## 接口、物理和时间

- 以正式 motor xacro 固定顺序生成 16 轴。前左、后左、后右、前右的 wheel 4 轴，再按同序 steer 4 轴，接 yaw、arm 1–6、effector。单位采用 URDF 轴上的 rad、rad/s、N·m，比例 1、零位 0。轮轴 `+Y` 在舵角零位正转对应车体 `+X` 前进，舵轴和云台轴 `+Z`，arm 1 轴是局部 `−Z`，arm 2–6 及 effector 是各关节的局部 `+Z`。轴和旋转原点取正式 URDF。 [生成、轴与命令顺序](tools/stage_workspace.py#L150) · [k2 四轮模型](../../../Description/engibot_description/urdf/swerve.xacro#L24) · [k2 臂模型](../../../Description/engibot_description/urdf/arm.xacro#L86)
- 命令顺序为 `position / velocity / effort / kp / kd / enable`。只有接受一次完整的 96 个命令句柄切换、后端及控制器均 active、反馈有效且 `enable=1` 时，输出 `τ = clamp(effort + kp·(q_ref−q) + kd·(dq_ref−dq), ±τ_max)`。角度分支的选取由原控制器负责。超限按仿真力矩上限截断。轮、舵、云台上限是 2、2.5、3 N·m；臂按原示教配置与 URDF effort 两者较小值，末端预置上限 1 N·m，默认仍禁用。切换回 inactive 会清空命令及力矩。状态顺序为 `position / velocity / effort / feedback_age / error_label`。effort 来自求解器传递的关节 wrench 在轴上的投影。有效采样时 age 为 0 s，丢失则给 NaN、无穷大、状态 2。状态 0/1 表示本仿真后端未输出/接受使动力矩。 [原生关节适配](../engibot_gazebo_reference/src/mit_sim_system.cpp) · [官方 0.7.21 读回投影与 effort 写法](https://github.com/ros-controls/gz_ros2_control/blob/0.7.21/gz_ros2_control/src/gz_system.cpp#L646-L686) · [Fortress 消费关节力矩](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/physics/Physics.cc#L1817-L1835)
- 固定仿真步长 5 ms（200 Hz）。每步 `PreUpdate` 用上一轮命令写力矩。推进物理后，满足周期才在 `PostUpdate` 读关节、更新控制器。`/world/engibot_v3/clock` 只向 ROS 的 `/clock` 桥接。Manager、控制器、RSP 和操作映射用仿真时间。原 ET08 接收/映射采用单调时钟判断是否断流，控制器同时查接收时间与 ROS stamp。暂停时仿真时间停止而墙钟继续。后端发现 sim 时间停滞，或步进间隔超过 200 ms 墙钟时，将力矩清零，恢复后须先在推进中收到所有 `enable=0`；持续收到物理 ET08 时也要把 SD 拨回 2，再在摇杆居中时拨到 1。时间倒退锁存后端停用，重启整场恢复。控制器状态只在更新期间发布，暂停中界面可能还显示上次状态。 [官方 Manager 周期](https://github.com/ros-controls/gz_ros2_control/blob/0.7.21/gz_ros2_control/src/gz_ros2_control_plugin.cpp#L486-L534) · [桥接语法与类型](https://github.com/gazebosim/ros_gz/blob/0.244.26/ros_gz_bridge/README.md) · [v3 操作与时效](../../../Controller/core/refactor_reference/engibot_operator_reference/src/et08_operator.cpp#L41)
- `base_link` 上的 100 Hz IMU 和旋转基座同向。Fortress 以初始朝向为参考，新场景零 yaw 生成，桥接保留仿真 stamp、统一 frame 为 `base_link`。四轮反馈继续产生 `/engibot_reference/odom`，表示滚动运动学估计。`/engibot_gazebo/ground_truth` 单独显示 `world → dummy_link` 的三维模型位姿，桥不发布真值 TF。对比位移前先对齐起点。MANUAL 不依赖世界 yaw，SPIN/FOLLOW 和启用世界 yaw 的云台在 IMU 无效后按原控制器策略停用。 [仿真模型](../engibot_gazebo_reference/urdf/robot_gazebo.urdf.xacro#L12) · [Fortress IMU 参考位姿](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/imu/Imu.cc#L202-L228) · [Fortress 里程计插件](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/odometry_publisher/OdometryPublisher.cc#L160-L220)

仿真假设。轮心 z 为 −0.090 m，半径 0.065 m，底座从 z=0.160 m 水平生成，有 5 mm 落地余量。轮子保留圆柱外观，以同半径球接触。地面和轮接触摩擦系数填写 0.8，DART 实际接触/滑移待验。底盘近似为 8 kg、0.446 × 0.365 × 0.06 m 的箱体，舵壳和轮体分别假定 0.60、0.35 kg，effector 用 0.05 kg 占位惯量。arm 维持 CAD 碰撞几何和 URDF 惯量，控制器保留独立的 k2 六轴动力学参数，二者未作负载辨识。默认无自碰撞，IMU 无噪声模型，电机增益/力矩为示教值，无电流、温升、制动、齿隙估计。停驱动后仍可滑行，臂可能因重力下垂；模型初始姿态与接触稳定性是首场验收项。 [仿真资产生成](tools/stage_gazebo.py) · [世界](../engibot_gazebo_reference/worlds/engibot_v3.sdf)

## 用户执行：依赖、装配与启动

只读盘点时 WSL 有 **Gazebo Classic 11.10.2**，没有 Fortress。ref 源码能确认 Fortress 的 Sim 6 / Transport 11 / Msgs 8 接口，未记录原安装补丁号。当前 Humble Jammy apt 候选为 Fortress 1.0.3、Sim 6.18.0、`gz_ros2_control` 0.7.21、`ros_gz` 0.244.26。 [Gazebo Fortress 安装](https://gazebosim.org/docs/fortress/ros_installation/) · [Humble 自定义仿真系统](https://control.ros.org/humble/doc/gz_ros2_control/doc/index.html#advanced-custom-gz-ros2-control-simulation-plugins)

```bash
sudo apt install ignition-fortress ignition-tools ros-humble-gz-ros2-control \
  ros-humble-ros-gz-sim ros-humble-ros-gz-bridge
source /opt/ros/humble/setup.bash
cd /home/k2tok3/myk/27_engibot_k2
python3 -B src/Bringup/refactor_reference/engibot_robot_bringup_reference/tools/stage_workspace.py \
  ~/engibot_v3_gazebo_ws --with-gazebo
cd ~/engibot_v3_gazebo_ws
colcon build --packages-up-to engibot_gazebo_reference --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
export ROS_DOMAIN_ID=33 IGN_PARTITION=engibot_v3_reference
ros2 launch engibot_robot_bringup_reference engibot_robot.launch.py variant:=gazebo headless:=true
```

同一 ROS 域中只启动一个 v3 实例。需要 GUI 时用 `headless:=false`，或在另一 WSL 终端设相同 `IGN_PARTITION` 后执行 `ign gazebo -g -v 3`。需使用 ET08 接收机的用户可显式传 `use_et08:=true et08_device:=/dev/实际设备`，并停用下面的模拟消息流。屏幕上两个控制器应为 inactive。请在另一终端加载同一环境，解暂停、核对接口后手动激活：

```bash
source /opt/ros/humble/setup.bash
source ~/engibot_v3_gazebo_ws/install/setup.bash
export ROS_DOMAIN_ID=33 IGN_PARTITION=engibot_v3_reference

ign service -s /world/engibot_v3/control --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean --timeout 3000 --req 'pause: false'
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 control switch_controllers --activate joint_state_broadcaster engibot_robot_reference --strict
```

### 用户执行：连续 ET08 样本

下例在当前仿真域复用 `robot_interface/msg/Et08Data`，连续发送，保持两阶段授权间隔远低于 200 ms。前进样本 `rocker_r1=-180`，随后切 arm TELEOP 演示 `base_link` 中的小幅 z 速度，并最终释放 SD。效应器维持 inactive。

```bash
python3 - <<'PY'
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from robot_interface.msg import Et08Data

rclpy.init()
node = rclpy.create_node("gazebo_et08_replay")
pub = node.create_publisher(Et08Data, "/et08_data", qos_profile_sensor_data)
try:
    for seconds, switches, sticks in [
        (1.0, (2, 2, 2), (0, 0)),       # SA/SC/SD: drive/manual/release
        (0.6, (2, 2, 1), (0, 0)),       # 全居中后授权
        (1.0, (2, 2, 1), (-180, 0)),    # +x 小速度
        (0.5, (2, 2, 1), (0, 0)),
        (0.7, (1, 1, 1), (0, 120)),     # arm TELEOP 小幅 z
        (0.6, (1, 1, 2), (0, 0)),       # 释放
    ]:
        sa, sc, sd = switches
        rocker_r1, rocker_l1 = sticks
        msg = Et08Data(sa=sa, sb=2, sc=sc, sd=sd, is_online=True,
                       rocker_r1=rocker_r1, rocker_l1=rocker_l1)
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.02)
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

在各自终端观察 `/clock`、`/joint_states`、`/engibot_gazebo/imu`、`/engibot_reference/control_status`、`/engibot_reference/odom` 和 `/engibot_gazebo/ground_truth`。应看到先无驱动，许可后低速前进，切臂时底盘参考归零且臂按当前关节位置出发。若臂静止，检查姿态是否已因重力落到软件限位以及状态反馈。暂停可将上述解暂停命令的 `pause: false` 改成 `pause: true`。在运动中暂停、断流并恢复，核查旧力矩未恢复且需要重新拨 SD。若要停止，运行 `ros2 control switch_controllers --deactivate engibot_robot_reference --strict`，再退出 launch。

本轮仅静态核对包、XML/Python/YAML、桥接、接口和正式基线，首次构建、插件装载、实机无关的物理验收和 WSLg UI 均待用户运行。交互框架图由 Windows 桌面版本更新。
