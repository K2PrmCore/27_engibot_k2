# Hardware 接口重构参考稿

基线 Git HEAD 为 `012554262a46f3c736b14c25a223d8b953ed41ba`。以制作时正式包的工作树作为逐文件对照基线，保留了当时 `dm_motor_interface.hpp` 和 `ros2_control_hw_interface.hpp` 中已有的排版调整。空的 `COLCON_IGNORE` 将参考稿隔离在 colcon 包发现范围之外。本目录包含五份完整源码，统一位于 `engibot_hardware_reference/`。

## 草稿路径和 VS Code 定位

草稿自有头文件统一放在 `engibot_hardware_reference/include/engibot_hardware_reference/`，使用 `engibot_hardware_reference/` 作为 include 前缀，并采用独有的 `ENGIBOT_HARDWARE_REFERENCE_` 头文件护栏。正式基类仍声明 `get_target_receive_headers()`，草稿基类声明 `get_receive_can_ids()`。旧路径相同，在同一工作区中可能把草稿派生类定位到正式基类，导致 `override` 提示。

系统接口继续从正式包使用 `engibot_hardware/transport/SocketCAN_FD.hpp`，该头文件再引入同目录的 `can_io_result.hpp`。草稿沿用 `engibot_hardware` 命名空间、类名和 ROS 插件符号，依赖正式版传输层和 ROS 头文件。它是供审阅的源码副本，空的 `COLCON_IGNORE` 保持包发现隔离。

在 VS Code 的 WSL 工程窗口打开草稿的 [dm_motor_interface.hpp](engibot_hardware_reference/include/engibot_hardware_reference/devices/dm_motor_interface.hpp)，把光标放在 `class DMMotor : public CANDeviceInterface` 的 `CANDeviceInterface` 上，按 **F12**。核对跳转文件为 [草稿 can_device_interface.hpp](engibot_hardware_reference/include/engibot_hardware_reference/devices/can_device_interface.hpp)，并确认其中声明了 `get_receive_can_ids()`。根工作区原有的 `includePath` 已包含递归搜索项。 [VS Code C++ 头文件搜索设置](https://code.visualstudio.com/docs/cpp/customize-cpp-settings) · [VS Code 跳转到定义](https://code.visualstudio.com/docs/editing/editingevolved#_go-to-definition)

## 三层职责

| 层 | 参考稿中的职责 |
| --- | --- |
| `EngibotCanDeviceHardwareInterface` | 实现 Humble 的 `SystemInterface`，拥有 `SocketCanBus`，协调生命周期、控制器接口导出和周期读写。配置时向每个驱动获取接收 CAN ID，建立从接收 CAN ID 到设备下标列表的分发表。 |
| `CANDeviceInterface` | 定义驱动的生命周期、接收 CAN ID、帧处理和控制器接口契约。通过 `get_receive_can_ids()` 报告用于分发的 CAN ID 列表。配置和激活回调允许返回空帧列表，硬件系统负责发送回调实际生成的帧。 |
| `DMMotor` | 报告 `master_id` 作为接收 CAN ID，识别达妙反馈并编解码 MIT 命令与状态。收到候选帧时，继续检查原始 `frame.can_id`、8 字节长度及数据首字节低四位的 `slave_id`。 |

## 本轮调整

- 驱动初始化接收父日志器、`rclcpp::Clock::SharedPtr` 和 `ComponentInfo`。唯一调用原先同时传入 `joint.name` 和 `joint`，现在设备名称统一取 `ComponentInfo.name`，驱动用这个名称创建原有的子日志器。硬件系统仍持有 `hardware_node_`，用它提供日志器和时钟并维持原有时间源。驱动只保留子日志器和同一时钟实例的共享指针，原有节流日志的时钟和阈值由此延续。
- `on_configure()` 依次打开 SocketCAN、准备设备配置、发送配置帧。`prepare_device_configuration()` 按设备顺序调用 `configure()`，收集该设备的帧，随后登记它报告的接收 CAN ID，再重置它的反馈诊断。两个临时输出容器在同一轮遍历中复用，每次交给驱动前都清空。每个驱动可以在配置时决定接收 CAN ID，帧按设备顺序和驱动输出顺序追加。准备失败时本次打开的 SocketCAN 随局部对象释放，发送失败仍先尝试失能全部设备，再关闭总线。
- 若正式包后续采用本稿，C++ 调用方需要改用 `initialize(parent_logger, clock, info)`，驱动的声明、覆写和调用方需要同步迁移到 `get_receive_can_ids()`。驱动不再保存或锁定 Node 弱引用，无调用的 `get_node()` 已移除。配置和激活回调仍允许输出零帧，达妙继续使用其原有帧行为。

## 达妙驱动内部调整

1. 状态与命令各用一组内嵌的具名 `double` 字段。字段在默认构造时为零，`on_init()` 成功路径中原位归零，已导出的 `value_ptr` 因此继续指向同一字段。ROS 状态接口名称与顺序仍为 `position`、`velocity`、`effort`、`temperature`、`temperature_rotor`、`error_label`，命令接口仍为 `position`、`velocity`、`effort`、`kp`、`kd`、`enable`。两处 `effort` 分别绑定反馈扭矩和命令扭矩，`enable` 仍存 `double`，写出时按原规则转为 `bool`。两组接口句柄在导出时原位构造，适用于 Humble 的不可复制 `CommandInterface`。项目中没有 `DMMotor` 派生类，硬件系统只保存初始化成功的驱动，因此删除了仅用于诊断向量元素不足的四处检查。 [Humble StateInterface](https://control.ros.org/humble/doc/api/classhardware__interface_1_1StateInterface.html) · [Humble 句柄源码](https://github.com/ros-controls/ros2_control/blob/humble/hardware_interface/include/hardware_interface/handle.hpp#L27-L139)
2. 反馈直接从 8 字节载荷取出设备 ID、状态码和位置、速度、扭矩的原始值，去掉了 `MotorFeedBackTypeDef` 的临时位域存储。原来的 CAN ID、长度、载荷设备 ID 检查和量化换算、温度、方向处理均沿用。参考工程 `/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/damiao_socketcan_hardware/src/mit_protocol.cpp:135` 也用移位与掩码解码，本稿沿用本项目的换算方式。C++ 位域的分配和对齐由实现定义，直接写出字节索引和位宽能清楚对应协议。 [C++ 工作草案 class.bit](https://eel.is/c++draft/class.bit)
3. 删除没有调用方的 `MITControlFrameData`。发送沿用原来的 `double` 转 `float`、限幅、方向变换、量化和按字节打包。同一发送 ID 的帧覆盖顺序保持为命令、适用的使能、清错、失能，过温仍直接输出失能帧。
4. `MotorStatus` 和 `motor_status_name()` 只在驱动实现文件内使用。稀疏状态码、日志文本和未知状态的 `UNKNOWN_ERROR` 保持原值，`%s` 直接接收字符串字面量的 `const char*`，省去临时字符串和 `.c_str()`。

## 读周期反馈

硬件系统中的每条设备记录用 `std::unique_ptr<CANDeviceInterface> driver_` 独占驱动，并保存这条设备的两项读周期诊断。硬件系统承担周期统计，因为驱动只接收分发给自己的帧，无法自行得知哪些周期没有帧。

- `received_valid_feedback_` 在每次硬件 `read()` 开始时清零。该设备的驱动至少一次返回 `CanProcessResult::SUCCESS` 时置真。这里的有效反馈指驱动成功识别和处理，帧仍可能携带电机故障码。
- `cycles_without_valid_feedback_` 在完成帧分发后更新。收到有效反馈就归零，否则加一，达到第 1001 个无有效反馈的读周期时告警并重新计数。没有帧的周期参加统计，SocketCAN 读错误提前返回的周期跳过统计。驱动返回 `NOT_FOR_ME` 不计为有效反馈，返回 `ERROR` 沿用报错日志并继续分发。

## 行为和兼容性

- 移除对旧选项 `target_receive_headers` 的解析和合并。原先硬件层先给关节继承硬件级默认参数，再把关节参数中按空白字符分隔的 CAN ID 与驱动报告的 CAN ID 求并集。现在该键被忽略，外部配置即使填写额外 ID，也只按驱动报告分发。旧版会因该键中的非法 token 在初始化时报错，草稿不再检查该键。项目当前只实例化 `DMMotor`，它总是报告一个 `master_id`。正式工程的 arm、gimbal 和 swerve Xacro 都通过 `damiao_macro.xacro` 设置 `master_id` 和 `slave_id`，没有使用旧键。
- 移除「空列表时把所有帧交给该驱动」的回退。驱动查询失败仍沿用配置失败。驱动查询成功但报告空列表时，硬件系统现在记录具体关节并返回配置失败；接入该硬件系统的驱动需要覆盖基类默认查询并报告至少一个接收 CAN ID。这个约束让遗漏的路由配置在启动时可见。
- 同一驱动重复报告的 ID 会去重，同一接收 CAN ID 仍能路由给所有声明它的驱动。查表保留 `CAN_EFF_MASK` 和 `std::uint16_t` 范围检查，SocketCAN 批量接收输出的帧原样传给驱动。该表只负责用户态分发，SocketCAN 的收包和过滤行为沿用正式版。
- 保留 `read_all_frames` 的可选布尔配置和缺省值 `false`。该选项决定每批是否保留同一 `frame.can_id` 的全部帧，作用于分发之前。缺省模式每个 ID 只保留最后一帧，因此同一个硬件读周期收到两个共享 ID 的电机反馈时，较早一帧可能已被 SocketCAN 去重逻辑替换。设为 `true` 会将该批帧逐帧分发，驱动再按载荷中的 `slave_id` 判断是否接收。这里沿用原来的取舍。
- 保留设备回调及实际发送。达妙的 configure 和 activate 生成零帧，deactivate、cleanup 和 shutdown 生成失能帧。失能重发参数 `disable_send_times` 和 `disable_send_interval_ms` 直接控制 `shutdown` 阶段的发送，继续保留缺省的 5 次和 10 ms。控制器命令与状态接口名称、使能判定和失败时的失能路径沿用正式版。

## 设计依据

- 正式工程的 `src/Hardware/engibot_hardware/src/system/ros2_control_hw_interface.cpp` 在 `on_init()` 构造 `DMMotor`，`configure_devices()` 构建分发表。驱动报告接收 CAN ID 和处理反馈的实现分别位于 `src/Hardware/engibot_hardware/src/devices/dm_motor_interface.cpp:368` 和 `:203`，收包去重位于 `src/Hardware/engibot_hardware/src/transport/SocketCAN_FD.cpp:484`。配置依据见 `src/Description/engibot_description/urdf/{arm_control,gimbal_control,swerve_control,damiao_macro}.xacro`。
- 本地参考工程 `/home/k2tok3/myk/27_engibot_ref/ros2_ws/src/damiao_socketcan_hardware/src/motor_system.cpp:631` 展示系统层管理 SocketCAN 和停机过程，`:885` 处先按总线与 `master_id` 筛候选，再检查载荷中的电机 ID。协议字段解码见同一包的 `src/mit_protocol.cpp:135`。参考工程在 `motor_system.cpp:1231` 拒绝同总线重复 `master_id`，本草稿沿用正式工程把同 ID 分发给多个候选驱动的规则。驱动单独报告接收 CAN ID、系统维护读周期诊断是本工程的设计。
- ROS 2 Humble 的硬件组件文档和 `SystemInterface` 源码说明硬件插件的生命周期与接口导出。Controller Manager 源码给出每轮 `read → update → write` 的顺序。 [Humble 硬件组件指南](https://control.ros.org/humble/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html) · [Humble SystemInterface](https://github.com/ros-controls/ros2_control/blob/humble/hardware_interface/include/hardware_interface/system_interface.hpp#L32-L78) · [Humble Controller Manager 循环](https://github.com/ros-controls/ros2_control/blob/humble/controller_manager/src/ros2_control_node.cpp#L106-L128)

## 逐文件对照

在 WSL 中运行以下只读命令。第一个路径为正式包的当前工作树文件，第二个路径为草稿。每条 `git diff --no-index` 在存在差异时返回状态码 1。

```bash
cd /home/k2tok3/myk/27_engibot_k2/src/Hardware
formal=engibot_hardware
draft=refactor_reference/engibot_hardware_reference

git diff --no-index -- "$formal/include/engibot_hardware/system/ros2_control_hw_interface.hpp" \
  "$draft/include/engibot_hardware_reference/system/ros2_control_hw_interface.hpp"
git diff --no-index -- "$formal/src/system/ros2_control_hw_interface.cpp" \
  "$draft/src/system/ros2_control_hw_interface.cpp"
git diff --no-index -- "$formal/include/engibot_hardware/devices/can_device_interface.hpp" \
  "$draft/include/engibot_hardware_reference/devices/can_device_interface.hpp"
git diff --no-index -- "$formal/include/engibot_hardware/devices/dm_motor_interface.hpp" \
  "$draft/include/engibot_hardware_reference/devices/dm_motor_interface.hpp"
git diff --no-index -- "$formal/src/devices/dm_motor_interface.cpp" \
  "$draft/src/devices/dm_motor_interface.cpp"
```

## 现有实现可打磨处

- `dm_motor_interface.cpp:123` 的 CAN ID 解析用 `std::stoi(..., nullptr, 0)`，可以接受数字后的额外字符。`slave_id_` 先存入 `uint8_t`，再判断是否超过 15，窄化后可能掩盖异常值。严格校验会改变既有配置的接受范围，本轮沿用现有规则。
- `dm_motor_interface.cpp:364` 起用 `insert_or_assign()` 为同一发送 CAN ID 依次写入命令和适用的使能、清错、失能帧。覆盖次序决定实际发出的帧，属于现有电机控制策略，本轮保留该次序。

## 核对范围

本轮以源码和逐文件差异核对了初始化、反馈读入、命令写出、接口导出、状态日志及直接调用方。编译、测试、部署、上板和 CAN 通讯未执行，接口和 CAN 行为待运行时验证。

草稿制作前，正式工作树已有两个头文件的本地改动，以及根目录下 `mpc.md` 和 `robotic.md` 的删除。路径调整前后的 HEAD、跟踪文件差异、暂存区差异及根目录 `.vscode` 配置校验值一致。
