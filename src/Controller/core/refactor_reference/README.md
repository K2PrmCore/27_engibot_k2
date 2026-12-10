# Controller 参考稿

先沿一个周期读 Motion、MIT、Hardware 接口，再回看服务如何改变状态。Motion 负责产生六轴位置和速度参考，MIT 按模式把参考和测量状态变成电机命令。两个控制器都从 Hardware 直接读测量状态。MIT 导出的 reference 句柄是自己的输入、Motion 的输出。Humble 在配置阶段导出并排序控制链，激活阶段检查被依赖的下游控制器。 [控制器开发指南](https://control.ros.org/humble/doc/ros2_controllers/doc/writing_new_controller.html) · [Humble 控制器链](https://control.ros.org/humble/doc/ros2_control/controller_manager/doc/controller_chaining.html) · [Controller Manager 2.53.1 配置和排序](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/controller_manager.cpp#L824-L867)

## 功能对照

`ref` 表示 `/home/k2tok3/myk/27_engibot_ref/ros2_ws/src`。

| 功能 | 本地 ref 证据 | v3 现状 | 参考稿 |
| --- | --- | --- | --- |
| 输入和执行分层 | `robot_bringup/launch/arm_controller.launch.py:28–61` 启动单体 `ArmController`，`robot_controller/src/arm/arm_controller.cpp:646–736` 在同一更新中处理模式、反馈和重力 | Motion 写 `arm_mit_controller/<joint>/position`、`velocity`，MIT 独占五个 Hardware 命令句柄 | 保留这条 v3 边界，激活按名绑定固定大小索引，保留句柄名称和顺序 |
| 位置保持和末端 MIT | `robot_controller/src/arm/arm_controller.cpp:681–695,727–740` 切到 LOCK 时锁存测量值，运行重力模型 | Motion 的 Hold 与 MIT 的 Locking 各自锁存。MIT 另有 Disable、Gravity、Tracking | 保留各模式及进入顺序。六轴测量全通过有限值检查后才替换测量帧，命令仍整组六轴先校验后写 |
| 示教目标接入 | `robot_controller/src/arm/arm_controller.cpp:499–514,661–680,1246–1267` 用 `/tele/joint_states`、`tele_joint_1..6` 和接收时刻，并额外检查 manual、LOCK 和使能权限 | Follow 是可选策略，代码错读 `MotionTarget` 字段，激活后没有任何输入给 `followtarget` 赋值 | 修正字段。`follow_topic` 显式设为同名话题才创建订阅，回调按名校验、重排并给固定大小快照加接收时间。保留原服务、算法和周期返回语义 |
| 笛卡尔遥操作 | `robot_controller/src/arm/arm_controller.cpp:105–109,132–217,488–490` 接收 `TwistStamped`，带关节上下限、测量误差处理和工作区防积分饱和 | `cartesian_strategy.cpp:67–94,156–169` 只有休眠的算法，未加入目标、选择器及构建。现代码用单边裕量同时生成正负限速，无法推断每轴上下界 | 先确认 v3 指令坐标系、允许范围、失联后重置与权限，再接线。当前可评审的 Follow 和 Hold 继续使用原算法 |
| 轨迹和末端动作 | `arm_moveit_config/config/moveit_controllers.yaml:3–19` 将六个 `joint_1..6` 连到 `follow_joint_trajectory`。`config/ros2_controllers.yaml:6–25` 使用位置接口。`robot_controller/src/arm/gripper_controller.cpp:78–136` 有独立的末端命令及授权 | 轨迹策略文件为空，`TRAJECTORY`、`CARTESIAN` 枚举存在但服务拒绝；末端 `effector_joint` 只有模型及 Hardware | 保留接口常量和接受范围。轨迹需要独立定义时间点、容差、取消和持有策略，末端机构需要标定及授权契约 |

正式服务定义逐字保留。`/arm_motion_controller/set_motion_strategy` 接受 `HOLD=0` 和 `FOLLOW=1`。`/arm_mit_controller/set_mode` 接受 `MODE_DISABLE=0`、`MODE_GRAVITY=1`、`MODE_TRAJECTORY=2`、`MODE_LOCK=3`；这里 `MODE_TRAJECTORY` 是选择 Tracking 的历史命名。响应 `accepted/message` 确认模式请求已写入原子请求槽，周期线程随后才处理切换和有效性检查。同一周期内连续请求时，周期线程只取读到的最新值。 [SetMotionStrategy](engibot_arm_controller_interface_reference/srv/SetMotionStrategy.srv) · [SetArmMode](engibot_arm_controller_interface_reference/srv/SetArmMode.srv)

## 沿第二轴走一个周期

1. 正式 Bringup 配置为 200 Hz，两个控制器由 spawner 配置为 inactive。人工激活链时，下游 MIT 要 active 或与 Motion 一同切换。MIT 激活时把位置 reference 初始化为测量值、速度为零并选 Disable。Motion 激活时用测量值进入 Hold。Hold 固定 `engibot_arm_joint_2/position` 对应的关节角位置，每周期写其 reference 并令速度为零。 [MIT 生命周期](arm_mit_controller_reference/src/arm_mit_controller.cpp#L149) · [Motion 更新](arm_motion_controller_reference/src/arm_motion_controller.cpp#L127)
2. 显式连入示教话题且选择 Follow 之后，`JointState.name` 中 `tele_joint_2` 的唯一位置在 `JointState.position` 中取出，单位 rad。它对应 YAML 第二轴 `engibot_arm_joint_2`。按本地示例要求六轴位置均唯一、有限，忽略消息的 `velocity`、`effort` 和 `header.stamp`。示教和被控轴的零位、正方向须符合这份逐轴对应关系。基于单调接收时钟，样本须在本次激活之后收到且至多 0.2 s（可配置）。策略用更新时刻和周期推进原五次多项式，原 `0.5 rad/s` 限制影子目标步长，属于同步算法参数。 [示教回调](arm_motion_controller_reference/src/arm_motion_controller.cpp#L292) · [Follow 策略](arm_motion_controller_reference/src/strategies/follow_strategy.cpp) · [Humble JointState 格式](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/JointState.msg)
3. 该轴的 `position`（rad）、`velocity`（rad/s）写入 MIT reference。MIT 处于 Tracking 时还要求 chained mode 且六轴 reference 全为有限值。它读取该轴测量位置、速度、扭矩，求重力矩并乘 `gravity_gains` 后写 `effort`（N·m），同时输出配置的 `kp`、`kd` 和两项参考。Gravity 发送当前角度、零速度、零 `kp`、配置的阻尼和重力前馈。Locking 用进入模式时锁存的角度与配置增益。Disable 输出五项零值。 [Tracking 输出](arm_mit_controller_reference/src/modes/tracking_mode.cpp#L12) · [MIT 计算与写出](arm_mit_controller_reference/src/arm_mit_controller.cpp#L320)
4. 正式 Hardware 的第二轴接收 ID 为 `0x12`，并按电机 ID、长度及载荷识别反馈。`DMMotor` 将方向取反后的 `position/velocity/effort` 写回状态句柄，下个周期供两控制器读。若 Hardware 具备独立使能且允许发 MIT 帧，命令由 `DMMotor` 限幅、转换方向并发往该轴 `0x02`。额外的温度及状态码通过动态关节状态观察。 [Hardware 读写](../../../Hardware/engibot_hardware/src/devices/dm_motor_interface.cpp#L203) · [Description 映射](../../../Description/refactor_reference/README.md)

## 无效输入和停机语义

Motion 已有的周期失败路径适用于非法周期、非法测量或策略输出无效，返回 `ERROR` 并保留上次写入的 reference。参考稿的无样本、名称重复或遗漏、非有限目标、过期目标都进入这一分支。随后新有效样本可继续被已选的 Follow 消费。参考时钟判断接收年龄，无法判断发布端缓存的年龄。订阅使用 SensorDataQoS 且只保留一个待处理样本。参考稿的 Motion 包声明直接使用的 Humble `sensor_msgs` 与 `realtime_tools`，两者已在本机安装。回调与周期交换的是数值快照，Humble `RealtimeBuffer` 的实时读尝试加锁，竞争时使用旧快照。Follow 切换直接用 `MotionState` 给已分配的同步状态赋值，去掉原来在 update 切入时构造的三个临时 vector。 [realtime_tools 2.15.0 的缓冲实现](https://github.com/ros-controls/realtime_tools/blob/2.15.0/include/realtime_tools/realtime_buffer.hpp#L100-L140)

MIT 的非法状态、重力计算失败、Tracking reference 无效或输出非法也返回 `ERROR`。2.53.1 的 Controller Manager 在此记录控制器错误，并继续该轮到 `write()`。MIT deactivation 的五项清零与 Hardware 的 `enable` 槽独立。有限的测量值也可能是初始化的零或上轮保留值；正式驱动只按缺反馈周期告警。Follow 的有限值检查和驱动的协议限幅各管一层，机械关节限位仍没有在这条策略链闭合。Hardware 过温直接失能，同发送 ID 的清错和失能覆盖顺序仍由 Hardware 决定。接实机前须确定谁独占 `enable`、掉线后保持还是断力、何时允许重新接收示教及是否要人工复位。ref 的共享权限与丢失后退回 LOCK 依赖另一套控制器，此处保留 v3 的策略与 Hardware 所有权。 [Controller Manager 更新结果](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/controller_manager.cpp#L2061-L2088) · [Humble 周期](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/ros2_control_node.cpp#L106-L128)

## 设计取舍

Humble 的 ForwardControllersBase 在激活时按完整名确认资源，并清理 inactive 时缓存的旧命令。正式 Motion 用 `控制器名/关节名` 匹配句柄前缀，但 MIT 实际用 `控制器名` 作为前缀、用 `关节名/字段` 作为接口名。参考 Motion 用 `get_name()` 比对完整名称，在激活时记住索引；Hardware 状态句柄仍按关节和字段匹配。Follow 用激活时刻过滤旧样本，实时读取端和 executor 回调无需同步清空同一个容器。单体控制器更容易把授权、参考和停止集中到一处。现有双控制器允许用同一 MIT 执行层接不同的参考产生器，代价是必须明确参考过期和链两侧的故障处理。 [Humble 2.53.1 句柄名称](https://control.ros.org/humble/doc/api/hardware__interface_2include_2hardware__interface_2handle_8hpp_source.html#l00060) · [ForwardControllersBase 激活与读取](https://github.com/ros-controls/ros2_controllers/blob/humble/forward_command_controller/src/forward_controllers_base.cpp#L78-L128)

MoveIt 的接线需要 action 类型、名称空间和关节列表与服务端一致。Humble JointTrajectoryController 接六轴轨迹并定义抢占和路径/目标容差，默认使用自己的硬件接口配置。v3 的 `MODE_TRAJECTORY` 只消费两项 reference；现有策略服务不能替代 action。 [MoveIt Humble 控制器配置](https://moveit.picknik.ai/humble/doc/examples/controller_configuration/controller_configuration_tutorial.html#moveit-controller-interfaces) · [Humble JointTrajectoryController 的 action](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html#actions)

## 逐文件对照

在 `/home/k2tok3/myk/27_engibot_k2` 执行。循环只显示每一份对应文件的差异。存在差异时 `git diff --no-index` 返回 1。`package.xml` 和 `CMakeLists.txt` 展示采纳后对正式包的声明，目录由 `COLCON_IGNORE` 隔离。集成时按正式头文件路径恢复三个 `*_reference` include 前缀，保持既有插件 XML 名和 ROS 服务包名。MIT 的模型默认路径需与动力学参考稿配套，也可用原有的两个路径参数显式指定已核验的文件。

```bash
cd /home/k2tok3/myk/27_engibot_k2/src/Controller/core
for package in arm_mit_controller arm_motion_controller engibot_arm_controller_interface; do
    draft="refactor_reference/${package}_reference"
    while IFS= read -r file; do
        relative=${file#"$draft"/}
        formal=${relative/include\/"${package}_reference"\//include\/"$package"\/}
        git diff --no-index -- "$package/$formal" "$file"
    done < <(find "$draft" -type f | sort)
done
```
