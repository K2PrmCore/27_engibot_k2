# 待办事项

## CAN 设备接口与多态

- [ ] 完善 CAN 设备的统一管理方式，使硬件系统能够通过 `CANDeviceInterface` 管理符合该接口契约的不同设备。

### 当前情况

- `DMMotor` 已继承 `CANDeviceInterface`，并实现读写、使能、失能等虚函数。
- `src/Hardware/engibot_arm_hardware/include/engibot_arm_hardware/system/ros2_control_hw_interface.hpp` 中，设备容器目前是 `std::vector<std::shared_ptr<DMMotor>>`。
- `src/Hardware/engibot_arm_hardware/src/system/ros2_control_hw_interface.cpp` 的初始化过程直接创建 `DMMotor`，因此管理层当前绑定达妙具体类型，不能直接在同一容器装配仅继承 `CANDeviceInterface` 的其他设备。
- 当前六轴都是达妙设备，这种实现能够服务现有需求；达妙不同型号可继续通过参数区分，不需要仅为型号差异拆分类。

### 后续考虑

- 评估以基类指针保存设备，并在初始化阶段集中选择和创建具体设备，使系统生命周期、读写流程面对统一接口。
- 结合实际扩展需要选择普通工厂或 `pluginlib`；动态插件不是实现多态的前提。
- 明确设备类型配置与达妙 `motor_type` 型号参数的区别；现有 `motor_type` 用于达妙型号及限制参数，并非通用设备类型选择。
- 核对基类对 `can_frame`、按 CAN ID 保存发送帧等约定是否满足未来设备的协议和通信需求。
- 区分 `ros2_control` 加载硬件系统插件，与硬件系统内部创建 CAN 设备这两个层次。

参考：WSL 的 `/home/k2tok3/myk/engibot_rebuild/ws/src/Engibot_Hardware/core/engibot_candevice_hardware_interface/` 已有基类容器和设备插件加载方式，可用于对照；引入前仍需核对当前工程的接口与行为。

## 机械臂控制模式与硬件使能的协调

- [ ] 设计并实现机械臂控制模式与硬件使能两条路径之间的协调。

### 当前情况

- MIT 控制器通过 `/arm_mit_controller/set_mode` 接收模式请求；硬件层通过 `/arm/enable` 接收电机使能或失能请求，两条路径当前相互独立。
- 当前 `DisableMode` 输出零值 MIT 控制命令，不发送达妙电机失能帧；请求硬件失能也不会自动切换控制器模式。
- `/arm/enable` 保存最后收到的使能请求，当前没有话题消息超时自动失能的逻辑；请求状态、控制器实际模式和电机反馈状态需要区分。
- 重力补偿保留在下游 MIT 控制层：Gravity、Locking、Tracking 等模式可共享重力前馈，再按各自模式生成 MIT 命令。

### 后续考虑

- 明确管理层如何协调模式请求和电机使能/失能请求，以及切换顺序、失败处理和反馈确认。
- 明确重新使能时如何处理此前保留的控制模式和目标，避免误以为硬件失能会自动清除它们。
- 明确 `DisableMode` 的对外语义和命名，区分零控制输出与电机驱动器已确认失能。
- 评估是否需要使能消息心跳或超时处理，以及反馈失联时的状态处理。
- 可对照 WSL `engibot_rebuild` 的 `engibot_manager` 模式/使能协调逻辑，以及 `2027_engibot` 的使能心跳处理；根据当前架构确定具体方案。

> **勘误（2026-12-20）：** 当前源码没有 `/arm/enable` 话题，`/engibot/enable`（`enable_topic`）也无读取者。实机和仿真都通过逐关节 `enable` 命令接口表达使能：实机恰好 `1` 使能，`0` 与非法值发送失能帧；仿真只接受 `0` 或 `1`，其他值报错。固定臂实机启动另需显式传入已核实的 `can_port`。
