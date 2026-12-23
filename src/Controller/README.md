# Controller

从一次控制周期看，硬件先提供状态，上层把目标变成参考量，下层校验参考量和真实反馈，再写硬件命令。上层和下层通过 ros2_control 的 reference 接口传值，同一周期内不经过额外 ROS 话题。Manager 每 20 ms 由同一次仲裁快照发布两路：`/robot/command`（`OperatorCommand`，仅上层订阅）携带运动、模式与各通道参考代次，`/robot/enable`（`EnableCommand`，仅 MIT 下层订阅）只携带会话、序号和四通道授权代次，不含运动、模式或手柄信息；Manager 先发布 enable。上层不订阅 enable，下层不订阅 command 或解析原始意图。底盘的 MPC、可选 MHE 各有自己的工作线程。
## 正式目录和入口

原先直接放在 `core` 的五个包按子系统整体下移一层。包名、插件标识、节点名、头文件前缀不随源码目录变化。每个表格单元中的包和类组成插件标识，例如 `gimbal_motion_controller/GimbalMotionController`。

| 源码目录 | 上层包 / 类 | 下层包 / 类 | C++ 命名空间 |
| --- | --- | --- | --- |
| `core/arm` | `arm_motion_controller/ArmMotionController` | `arm_mit_controller/ArmMitController` | `engibot_arm_controller` |
| `core/swerve` | `swerve_mpc_controller/SwerveMpcController` | `swerve_mit_controller/SwerveMitController` | `engibot_controller` |
| `core/gimbal` | 新增 `gimbal_motion_controller/GimbalMotionController` | `gimbal_mit_controller/GimbalMitController` | `engibot_controller` |

- `common/controller_base` 导出头文件包 `engibot_controller_base`，完整说明见 [控制器基类说明](common/controller_base/README.md)。[UpperControllerBase](common/controller_base/include/engibot_controller_base/upper_controller_base.hpp) 统管 ROS 生命周期编排、中文异常日志与按名接口绑定；[`MotionControllerBase<MotionSpec>`](common/controller_base/include/engibot_controller_base/motion_controller_base.hpp) 与 `MitControllerBase` 同层，三个上层通过各自模块内的 `GimbalMotionSpec`、`ArmMotionSpec`、`SwerveMotionSpec` 派生，统一命令快照、代次/会话边界、参考槽绑定/解绑、整帧写入、序号/代次编码和释放协议。基类生命周期自动完成激活前解绑旧参考、清命令通道快照与重绑，停用先释放参考再解绑清通道，清理时释放订阅；[UpperJointStates](common/controller_base/include/engibot_controller_base/upper_joint_states.hpp) 统一绑定上层关节四状态接口。三个 MIT 下层都派生自 [MitControllerBase](common/controller_base/include/engibot_controller_base/mit_controller_base.hpp)，后者再公开派生自 [LowerControllerBase](common/controller_base/include/engibot_controller_base/lower_controller_base.hpp)，统一授权、参考/反馈顺序、使能选择和写入错误处理。Humble 加载类型分别为 `controller_interface::ControllerInterface` 和 `controller_interface::ChainableControllerInterface`。直接通过 pluginlib 加载云台下层时也要换用后者。
- `common/operator_command` 是原来放在算法库旁的独立包，保留 `operator_command/...` 头文件、命令缓存、话题和单位，并新增下层 `operator_command/enable_receiver.hpp`。六个控制器包通过包依赖使用它。[命令契约](common/operator_command/README.md)约定两路话题分工、会话、序号、四通道代次、Arm 执行模式常量和失效语义。
- `lib/control/engibot_control/include/engibot_control` 导出轻量算法接口与算法，正式接口说明、单关节约定与手算核对见 [算法接口说明](lib/control/engibot_control/README.md)，速查与调用片段见下文[五类算法接口与调用示例](#五类算法接口与调用示例)；[算法基类样本](../../reference/src/Controller/lib/control/algorithm_base_sample/README.md)仅作历史只读参考，不参与正式构建。`lib/model/arm`（包名 `arm_dynamics`）提供 `ArmModel` 机械臂模型，`lib/model/swerve/swerve_parameters.py` 为 MPC 与 MHE 共享的底盘几何、物理参数和时限源定义，`lib/control/mpc/swerve`（包名 `swerve_mpc_solver`）提供底盘 MPC 数学求解器、模型、生成器和生成源码，`lib/estimation/mhe/swerve`（包名 `swerve_vehicle_mhe`）是独立的 [整车估计器](lib/estimation/mhe/swerve/README.md)。[上下层 Controller 基类样本](../../reference/src/Controller/reference/controller_base_sample/README.md)是云台拆分前的历史只读参考，不在正式依赖链中；当前目录、插件和参考量以本文件与已安装头文件为准。
- 上层 `on_init → on_configure → on_activate` 分别完成参数声明、实际配置与接口绑定。`on_configure()` 统一捕获派生 `configure_controller()` 抛出的 `std::invalid_argument`/`std::runtime_error`，打印中文 `RCLCPP_ERROR` 并返回 `ERROR`；三套上层不再混用返回码或内部 try-catch。`MotionControllerBase::update()` 为 final 单拍入口；`UpperControllerBase`/`MotionControllerBase` 按固定顺序调度 `clear_reference_slots()`、`prepare_activation()`、`activate_controller()`、激活失败回滚、停用先 `release_reference()` 再 `deactivate_controller()`/`finish_deactivation()`，以及清理时 `cleanup_controller()`/`finish_cleanup()`。派生只保留状态接口绑定、策略/求解器/MHE/IMU 订阅管理；机械臂 `on_error()` 只调用 `on_deactivate()` 保留命令接收器订阅，重激活后可恢复。下层统一在导出时分配槽位，激活和撤销时清命令、清参考和历史。Humble 的 `update()` 为 final。`LowerControllerBase` 统一以 final 实现 `update_reference_from_subscribers()`，清空引用槽并返回 OK；各派生类不再重写该回调。三套 MIT 下层不再声明或定义 `update_and_write_commands`，统一由 `MitControllerBase` 的 final 版本调度，派生只实现六个私有 override、各自的 `on_set_chained_mode`、生命周期和清理逻辑。

## 一个周期中的参考量

下层导出前缀为控制器名，上层由 `MotionControllerBase::bind_reference_interfaces()` 按完整名称绑定唯一命令接口；命令名来自各模块 Spec 对 `*_reference.hpp` 的引用，状态接口仍由具体控制器声明和绑定。表中槽位从 0 计。整帧写入入口先校验全部槽位、代次和序号容量，再先写数据、后写 `reference_sequence` 和 `enable_epoch`，失败不留半帧。这两个计数经过 double 传递，整数上限为 2⁵³−1；`enable_epoch` 槽由上层转交本子系统在 `OperatorCommand` 中拿到的通道代次（底盘 `swerve_epoch`、云台 `gimbal_epoch`、机械臂 `arm_epoch`、龙门 `gantry_epoch`），保持精确整数转换。下层另从 `/robot/enable` 的 `EnableReceiver` 独立取得同一通道授权；只有授权新鲜、非零且与参考槽相等才允许非零使能。操作意图编号 `kChassis*`/`kArm*` 与精确整数上限的唯一 C++ 来源是 `src/RosInterface/input_interface/include/input_interface/command_constants.hpp`：`operator_command` 与 Manager 用 using 保留旧名，Manager 的 `kMaxChannelEpoch` 是旧别名；`operator_command.hpp` 和 `manager_node.cpp` 用 static_assert 对照真实生成的 `OperatorCommand::CHASSIS_*`/`ARM_*` 常量。消息布局、编号、协议与仲裁保持不变。

三套子系统的参考接口名、顺序、数量和模式常量分别定义在对应 MIT 下层包的头文件 `gimbal_mit_controller/include/gimbal_mit_controller/gimbal_reference.hpp`、`swerve_mit_controller/include/swerve_mit_controller/swerve_reference.hpp`、`arm_mit_controller/include/arm_mit_controller/arm_reference.hpp` 中，由上下层共同引用。底盘的八个固定关节名集中在 `swerve_reference.hpp` 的 `joint_names`；机械臂接口常量（`joint_count`、同步标志 −1、精确整数上限）在 RosInterface 的 `arm_controller_interface/include/arm_controller_interface/arm_constants.hpp`，旧的 `arm_controller_interface/arm_reference.hpp` 作为转发头保留。底盘基础参数文件是 `core/swerve/swerve_mpc_controller/config/swerve_mpc_controller.yaml` 和 `core/swerve/swerve_mit_controller/config/swerve_mit_controller.yaml`。

| 子系统 | 参考接口和单位 | 收到参考后的处理 |
| --- | --- | --- |
| 机械臂 | 0–11 按 joint_1 至 joint_6 交错写 position、velocity，单位 rad、rad/s；12 为参考序号（上层从 1 开始递增，−1 是请求下层从实测位置重新同步的标志），13 为授权代次（Manager `arm_epoch`）；尾部第 15 槽（索引 14）为 `execution_mode`，固定约定 0=释放、1=重力、2=跟踪、3=Hold 锁姿（手动锁与空闲锁同码，旧值 4 非法），上下层共用 `arm_mit_controller/include/arm_mit_controller/arm_reference.hpp` 的槽位与模式常量；接口常量 `joint_count`、`max_reference_sequence` 等来自 RosInterface 的 `arm_controller_interface/arm_constants.hpp`，旧 `arm_controller_interface/arm_reference.hpp` 为转发头 | 下层从 `EnableReceiver(Channel::Arm)` 独立取授权并核对槽 13；保留 −1 同步请求。手动退出后沿用全局授权：Manager 保持非零 `arm_epoch` 且 `arm_manual_control=false`，上层必须发 `execution_mode=3` Hold 参考，手动锁姿与空闲锁姿同码；同一 `SA=1` 下 `SC=1/2` 与 `SC=3` 交接保持原 `arm_epoch`；离开 `SA=1` 后重新进入手动臂选择（含隐藏撤选再选）才分配新 `arm_epoch`，下层换代当拍丢弃参考槽并失能一拍，下一拍再接受新代次。`arm_epoch=0` 表示上层没有新参考，上层把参考槽清成 NaN，并不写 `execution_mode=0`；`execution_mode=0` 只是显式释放编码，不保证实际发送。有效授权下上层参考中断、过期或残帧由下层回退到 Hold（锁姿），下层撤权仍只由 `/robot/enable` 授权决定。授权缺失、过期、撤权、换代或参考不符时清参考缓存；电机故障在同一授权代次切模式或交权不能复位，只有 `/robot/enable` 真正新的非零 `arm_epoch` 允许重新确认；跟踪故障同代连续 Track 不恢复，须先合法递增 Hold 或 Gravity 再双 −1 握手、首拍实测零速、后续跟踪；越限消耗序号但旧目标新鲜时沿用、超时才退 Hold，序号回退立即退 Hold。 |
| 底盘 | 0–3 驱动轮 effort，4–7 转向 effort，均为 N·m。两组都按左前、左后、右后、右前排列（固定关节名在 `swerve_reference.hpp`）；8 为序号，9 为授权代次（Manager `swerve_epoch`） | 下层从 `EnableReceiver(Channel::Swerve)` 独立取授权并核对槽 9；`command_timeout_s` 判 Manager 授权新鲜度，底盘没有独立的使能确认超时。只缓存同一有效授权下更新且完整的帧。未选中时 Manager 发 `swerve_epoch=0`；撤权、过期、换代或参考不符清旧输出和缓存，换代当拍丢弃槽并失能。下层仍独立检查使能回执与反馈。 |
| 云台 | 0 为 `gimbal_yaw_joint/velocity`，相对 yaw 角速度 rad/s。1、2 为原命令稳态接收时间的整秒和纳秒余数；3 为序号，4 为授权代次（Manager `gimbal_epoch`） | 下层从 `EnableReceiver(Channel::Gimbal)` 独立取授权并核对槽 4；`command_timeout_s` 同时检查 Manager 授权新鲜度和参考中原始命令接收时间，`enable_timeout_s` 只作为等待电机使能确认的超时（与机械臂下层一致，底盘无此确认超时）。缺拍只能在命令和参考两个时限内保持。授权失效、撤权、过期或换代清旧输出和缓存，不依赖上层释放帧；换代当拍丢弃槽并失能。 |
机械臂上层已移除 `MotionStrategyBase`、`MotionTarget` 与策略指针，改为独立具体值类型 `CartesianMotion` 和 `JointTrajectoryMotion`：`motion_types.hpp` 提供共享值类型和拆分后的 `CartesianTarget`/`JointTrajectoryTarget` 输入，正式控制器只持有 `CartesianMotion`，`JointTrajectoryMotion` 保留供直接调用。`CartesianMotion` 通过 `Kinematics` 调正运动学、`LOCAL_WORLD_ALIGNED` 空间雅可比，并使用独立算法 `engibot_control::solve_dls_ik` 求阻尼最小二乘逆解；`CartesianMotion::configure()` 预存硬/软限位与逐轴有效速度上限，运行期不再重复配置检查。下层通过 `Dynamics` 求重力，`ArmModel`（由原 `ArmDynamicsModel` 更名，位于 `lib/model/arm`）同时实现 `KinematicsBase` 与 `DynamicsBase`，保留 Pinocchio 配置、坐标系和每个实例独立的 `pinocchio::Data` 缓存，RNEA 与摩擦计算仍分开；下层执行模式去虚类后按三态物理阻抗直接计算，Track 保持仅重力前馈。没有给几何和动力学添加虚构的时间步或重置。

底盘上层在原 MPC 线程用 `WheelObserver : ObserverBase` 保留轮速滤波和转角展开（观测器自己持有历史，输出不承担输入历史；输入、半径、周期或下一状态非有限时返回 `false` 且不推进历史），再用 `Solver : VelocityControlLaw` 经 `ControlLawBase::compute` 求解；`Solver::compute` 返回 `bool`，原始 acados 状态码通过独立的 `SolverDiagnostics` 输出保留，原工作线程据此判定成功并打印状态码。可选整车估计只修正求解入口，独立保存的编码器历史也用于转向分支选择，MHE 修正不污染实测历史。实时循环仍用最新反馈做首步插值、功率和力矩保护。模式决策、ROS 接收和异步 MPC 调度留在 core，数学求解器、模型、生成器、生成源码和生成依赖迁至 `lib/control/mpc/swerve`。底盘 MIT 下层只执行原命令及保护逻辑。

### 三套上层的每拍流程

公共层在 [motion_controller_base.hpp](common/controller_base/include/engibot_controller_base/motion_controller_base.hpp) 提供 `MotionControllerBase<MotionSpec>`。三套 Spec 分别位于 [gimbal_motion_spec.hpp](core/gimbal/gimbal_motion_controller/include/gimbal_motion_controller/gimbal_motion_spec.hpp)、[arm_motion_spec.hpp](core/arm/arm_motion_controller/include/arm_motion_controller/arm_motion_spec.hpp)、[swerve_motion_spec.hpp](core/swerve/swerve_mpc_controller/include/swerve_mpc_controller/swerve_motion_spec.hpp)，将上层 `Target`/`Reference` 直接内嵌为 `MotionSpec::Target`/`MotionSpec::Reference`（不再定义 `GimbalReference`/`SwerveReference`/`ArmTarget`/`ArmReference` 等与下层同名的顶层类型，内部按需复用现有 `MotionOutput`/`CartesianTarget`/`BodyVelocity`/`JointValues`），并声明槽位数（统一引用现有 `count`）、`reference_sequence`/`enable_epoch` 槽位、`Channel`、名字函数、槽位编码和释放策略，不复制槽位数字或依赖其他模块算法；底盘 spec 只包含实际类型所在的 `engibot_control/control/mpc/swerve/swerve_types.hpp` 并完整限定 `engibot_control::swerve_mpc` 类型。公共头只依赖 `UpperControllerBase` 与 `operator_command`，不依赖具体控制器或 lib。

激活前，基类 `prepare_activation()` 自动解绑旧参考、清空命令通道并调用 `bind_reference_interfaces()`：按 `mit_controller_name_` 前缀和 Spec 名字建立完整接口名，经 `UpperControllerBase::bind_interface()` 查找唯一句柄，句柄可乱序，缺项、重名或槽数不符都使激活失败；机械臂和底盘的状态接口由各自 `activate_controller()` 中的 `bind_interfaces()` 校验并绑定（机械臂经 `UpperJointStates`，底盘按自身状态槽顺序）。公共层统一声明 `mit_controller_name`、`operator_command_topic`、`command_timeout_s`，持有唯一命令接收器 `OperatorCommandReceiver` 和 `uint64_t reference_sequence_`；普通激活/停用切换不回零序号。

`MotionControllerBase::update()` 是三套上层统一的 final 每拍入口，单向执行：

1. 先执行既有绑定与连续释放序号耗尽保护（未绑定或耗尽仍按原规则释放并返回 `ERROR`），再只读取一次 `/robot/command` 快照并在本拍局部保存；`is_fresh` 统一检查新鲜度并按 Spec 的 `Channel` 提取代次，`epoch = fresh ? snapshot_epoch(snapshot) : 0`（无符号代次不再重复判大于零），同时归一化 `session`、记录 `boundary_changed` 并更新 `last_command_epoch_`/`last_command_session_`。若 `epoch == 0`，基类直接调用 `on_invalid_command()`、`release_reference()` 并返回 OK，不调用 `read_target()`/`compute_reference()`/`commit_reference()`，因此模块阶段只在指令新鲜且通道代次有效时执行；不读取 `/robot/enable` 或下层授权。
2. 有效指令才进入模块两阶段：三套上层的 `read_target()` 都只解析本拍操作命令生成 `Target`，状态接口读取与参考计算统一放在 `compute_reference()` 内（包括底盘 IMU、反馈与车体系限幅）。两阶段返回 `bool`：`true` 表示本阶段成功，`false` 表示撤回本拍参考（模式/边界不满足、异步结果未就绪、反馈或算法失败等）；`update()` 用 `||` 短路按顺序执行，任一步返回 `false` 时由基类 `release_reference()` 按策略释放并返回 OK。`on_invalid_command()` 默认无动作，只由基类在 `epoch == 0` 的统一拒绝路径调用：云台不覆写，机械臂停止策略，底盘转调既有 `invalidate_input()`；等待与算法失败不经过该钩子，是否实际作废底盘 generation 仍由派生 `invalidate_input()` 决定。
3. 两阶段都成功才交给基类唯一整帧提交入口 `commit_reference(reference, context.epoch)`：目标与参考不携带 epoch，当拍 epoch 只由基类从 `CommandContext` 显式注入并保留必需的精确转换；模块 Spec 的 `encode()` 按既有槽位写入实际载荷，基类统一校验数值、绑定槽位、序号容量和精确转换，然后先写载荷、再写 `reference_sequence` 和 `enable_epoch` 并递增序号。提交失败不写半帧，也不把失败当作有效零目标；提交失败调用 `on_reference_rejected()` 后走统一 `release_reference()`，序号耗尽返回 `ERROR`。公共参数读取返回精确错因（`mit_controller_name`、`operator_command_topic`、`command_timeout_s`），三套上层不重复校验。

释放协议由 Spec 的 `release_policy` 明确区分，物理清理和槽位写入分开（`on_reference_exit()` 仅在活动参考退出时执行物理失效）：

| 上层源码 | 命令 / 状态接口数 | 释放策略与行为 |
| --- | --- | --- |
| [云台](core/gimbal/gimbal_motion_controller/src/gimbal_motion_controller.cpp) | 5 / 0 | `ZeroFrameContinuous`：失效期间每拍写零速、零时间戳、`epoch=0` 的零帧并递增序号；有效零速保留原命令时间和代次。 |
| [机械臂](core/arm/arm_motion_controller/src/arm_motion_controller.cpp) | 15 / 24 | `ClearSlots`：所有参考槽置为 NaN，不消耗序号；有效帧序号可到 `2^53-1`，写失败停策略并清 NaN。 |
| [底盘](core/swerve/swerve_mpc_controller/src/swerve_mpc_controller.cpp) | 10 / 28，MHE 使用力矩反馈时 10 / 36 | `ZeroFrameOnExit`：活动跟踪退出时只写一次零力矩、`epoch=0` 并递增序号，随后停止刷新；物理 `observer_->invalidate()` 在 `on_reference_exit()` 中执行。 |

云台和底盘的释放协议保留最后一个精确序号（`2^53-1`）用于显式零释放帧，正常写入到 `2^53-2` 为止；机械臂没有显式序号释放帧，正常写入可到 `2^53-1`。云台 `ZeroFrameContinuous` 的序号预留由基类 `update()` 入口统一判定：耗尽时写最后一帧零释放后返回 ERROR，之后不再写槽；底盘 `ZeroFrameOnExit` 仍只在活动参考退出时写一次；机械臂不消费释放序号。云台首拍、换会话/代次和失效路径按 `ZeroFrameContinuous` 释放零帧后按原规则写入；机械臂无效指令经 `on_invalid_command()` 停止笛卡尔运动后清 NaN；底盘无效指令经 `on_invalid_command()` 转入 `invalidate_input()` 后按 `ZeroFrameOnExit` 释放；未绑定时 `update()` 返回 ERROR 且不写槽。机械臂保留 `execution_mode=3` Hold（手动锁与空闲锁同码）、`-1` 重同步（通过基类窄访问函数读取导出序号槽）、`CartesianMotion` `enter/exit` 顺序以及 `on_error` 只撤销激活、保留命令接收器订阅的行为；Hold/Gravity 每拍由上层发实测角与零速，Hold 唯一锁点归下层首次真正 Apply Hold。底盘在 `compute_reference()` 内完成 IMU 读取、车体系速度限幅与反馈校验，保留 epoch 切换立即作废旧 generation 与旧参考并在同拍提交新任务、等待有效解（阶段返回 `false` 只撤回本拍参考，不清空等待任务也不递增 generation）、拒绝旧解、`tracking` 退出只释放一次、`compute_target` 返回 false 时按无效输入撤回；MHE、MPC 时序和工作线程启停顺序不变。

### 五类算法接口与调用示例

五类基类都在 `engibot_control`，正式目录见 [算法接口说明](lib/control/engibot_control/README.md)，[算法基类样本](../../reference/src/Controller/lib/control/algorithm_base_sample/README.md)仅作历史参考。下表按当前源码区分已接入控制器的实现与仅库可用的实现。

| 入口 | 具体实现及接入位置 |
| --- | --- |
| 控制律 [ControlLawBase](lib/control/engibot_control/include/engibot_control/control/control_law_base.hpp) 和 [JointControlLaw](lib/control/engibot_control/include/engibot_control/control/joint_control_law.hpp) | [JointPid](lib/control/engibot_control/include/engibot_control/control/pid/joint_pid.hpp)、[JointStateFeedback](lib/control/engibot_control/include/engibot_control/control/state_feedback/joint_state_feedback.hpp)、[solve_joint_lqr](lib/control/engibot_control/include/engibot_control/control/state_feedback/joint_lqr.hpp)、[ComputedTorqueLaw](lib/control/engibot_control/include/engibot_control/control/computed_torque/computed_torque_law.hpp)、[Solver](lib/control/mpc/swerve/include/swerve_mpc_solver/swerve_mpc_solver.hpp)。`ArmMitController` 调用单个 `switch` 的 `ArmControlLaw` 生成 Gravity/Tracking/Hold 三态物理阻抗命令，`SwerveMpcController` 调用工作线程 `Solver`，其余仅库可用，`ComputedTorqueLaw` 未作默认 |
| 动力学 [DynamicsBase](lib/control/engibot_control/include/engibot_control/dynamics/dynamics_base.hpp) | [ArmModel](lib/model/arm/include/arm_dynamics/arm_model.hpp) 提供重力、RNEA、ABA 与独立摩擦。`ArmMitController` 调用 `compute_gravity`，RNEA、ABA 与摩擦仅库可用 |
| 运动学 [KinematicsBase](lib/control/engibot_control/include/engibot_control/kinematics/kinematics_base.hpp) | 同一 [ArmModel](lib/model/arm/include/arm_dynamics/arm_model.hpp) 提供 FK 与空间雅可比，DLS 由独立 [solve_dls_ik](lib/control/engibot_control/include/engibot_control/kinematics/inverse/dls_ik.hpp) 提供，[CartesianMotion](core/arm/arm_motion_controller/src/cartesian_motion.cpp) 在跟踪调用 |
| 观测器 [ObserverBase](lib/control/engibot_control/include/engibot_control/estimation/observer_base.hpp) | [WheelObserver](lib/control/engibot_control/include/engibot_control/estimation/wheel/wheel_observer.hpp) 同步在 `Solver::compute` 中调用，[SwerveVehicleMhe](lib/estimation/mhe/swerve/include/swerve_vehicle_mhe/swerve_vehicle_mhe.hpp) 经 `VehicleObserver` 异步接入，开启 `mhe.enabled` 后使用；`SwerveVehicleMhe` 保持 `submit/try_get` 与线程、时间戳和代次语义，不套同步基类 |
| 轨迹 [TrajectoryBase](lib/control/engibot_control/include/engibot_control/trajectory/trajectory_base.hpp) 和 [QuinticTrajectory](lib/control/engibot_control/include/engibot_control/trajectory/quintic/quintic_trajectory.hpp) | `TrajectoryBase` 提供 `set_trajectory(start,goal,duration)` 与 `sample(time,point) const`；[JointTrajectoryMotion](core/arm/arm_motion_controller/src/joint_trajectory_motion.cpp) 作为独立具体值类型实现六轴定时轨迹（基于 [QuinticTrajectory](lib/control/engibot_control/include/engibot_control/trajectory/quintic/quintic_trajectory.hpp)，未接入当前控制器）；`QuinticTrajectory` 本身是通用五段标量轨迹查询 |

机械臂运动值类型位于 `motion_types.hpp`、`cartesian_motion.hpp` 和 `joint_trajectory_motion.hpp`：`CartesianMotion::enter(state)`、`exit()`、`update(state, target, dt, output)` 与 `JointTrajectoryMotion::enter(state)`、`exit()`、`update(state, target, dt, output)` 均为具体成员函数，输入分别为 `CartesianTarget` 与 `JointTrajectoryTarget`；不再有虚基类或策略指针。`CartesianMotion` 退出时清 `pose_ready_`，退出后未重新 `enter` 的 `update` 返回 `false`。

控制律公共入口是 `ControlLawBase::compute`，模板参数只保留 `State`、`Reference`、`Output`、`Context...`，统一返回 `bool` 表示本拍成功；`JointControlLaw` 另提供 `reset()`。`JointPid`、`JointStateFeedback` 和 `solve_joint_lqr` 目前仅库使用，LQR 只在配置期用 `solve_joint_lqr` 求增益，运行期复用 `JointStateFeedback`。`Solver::compute` 返回 `bool`，原始 acados 状态码由独立 `SolverDiagnostics` 参数保留（`compute` 成功时状态码为 `0`，非法输入为 `-1`），原工作线程的精确状态判定和告警语义不变。`DynamicsBase` 扩展纯虚后自定义派生要实现全部四个，Arm 输入类型已变（`MotionTarget` 已移除，改用 `CartesianTarget`/`JointTrajectoryTarget`），依赖它们的二进制需要重编。

`WheelObserver` 实现同步 `ObserverBase::reset()` 与 `bool update(feedback, dt, estimate)`：观测器内部完整持有滤波/解缠历史，输出不承担输入历史，可连续传入不同输出对象；反馈、`dt`、半径或下一状态非法时返回 false、清输出且不推进历史，复位后下一拍按首拍直接赋值。`SwerveVehicleMhe` 是异步边界，实时侧只 `submit`，工作线程 `try_get`。

状态是当拍的状态量，时间是独立的持续量。`dt` 是每拍控制周期，`t` 是五次段从起点开始的经过时间，`age_s` 是底盘 `tracking_effort` 所接受计划距采样时刻的年龄且在 `[0, prediction_dt]` 内，三者不要混用。

下面是同一个 `JointControlLaw &` 调用点替换 PID 与状态反馈的写法，LQR 增益配置期求得后也构造 `JointStateFeedback` 交给它，详细说明见 [算法接口说明](lib/control/engibot_control/README.md)。

```cpp
#include "engibot_control/control/pid/joint_pid.hpp"
#include "engibot_control/control/state_feedback/joint_state_feedback.hpp"

bool step_joint(
    engibot_control::JointControlLaw & law,
    const engibot_control::JointState & state,
    const engibot_control::JointReference & reference,
    double dt_s, double & tau_cmd)
{
    engibot_control::JointOutput out{};
    if (!law.compute(state, reference, dt_s, out)) {
        tau_cmd = 0.0;
        return false;
    }
    tau_cmd = out.tau;
    return true;
}

void run_joint_control()
{
    engibot_control::JointPid pid{4.0, 10.0, 1.0, 0.03};
    engibot_control::JointStateFeedback feedback{4.0, 1.0};
    const engibot_control::JointState state{0.5, 0.2};
    const engibot_control::JointReference reference{1.0};
    double tau_cmd = 0.0;
    step_joint(pid, state, reference, 0.04, tau_cmd);
    step_joint(feedback, state, reference, 0.04, tau_cmd);
    pid.reset();
}
```

五次段用 `set_trajectory` 设一次，之后按 `t` 查询。

```cpp
#include "engibot_control/trajectory/quintic/quintic_trajectory.hpp"

void run_quintic()
{
    engibot_control::QuinticTrajectory segment;
    const engibot_control::TrajectoryPoint start{0.0, 0.0, 0.0};
    if (!segment.set_trajectory(start, 1.0, 2.0)) {
        return;
    }
    double t_s = 0.0;  // 新段从 0 开始，每拍按有效 dt 累加到 t_s 后查询
    engibot_control::TrajectoryPoint point{};
    if (segment.sample(t_s, point)) {
        // 使用 point.position、point.velocity、point.acceleration
    }
}
```

### 三套 MIT 下层的共同写法

三套 MIT 下层共用 [mit_joint_interfaces.hpp](common/controller_base/include/engibot_controller_base/mit_joint_interfaces.hpp)（命名空间 `engibot_controller::mit`）和 [mit_controller_base.hpp](common/controller_base/include/engibot_controller_base/mit_controller_base.hpp)。`Joint` 保存关节名以及 `command`、`state` 两组具名接口索引（`int`，`-1` 表示未绑定），实际值用 `JointCommand`、`JointFeedback` 表达，不混入回调时间、整帧序号或授权逻辑。接口名、激活时绑定、反馈校验和每拍六项写入由公共函数完成，索引使用前检查范围；写入先检查单轴六个索引，失效时不部分写入，由各自清空整组输出并返回 ERROR。授权接收由独立 `EnableReceiver` 完成，不混入 `JointCommand`。

三套 MIT 下层都公开派生自 `engibot_controller::MitControllerBase<JointCount, ReferenceT>`（`JointCount` 分别为 `gimbal_reference::joint_count` 1、`swerve_reference::joint_count` 8、机械臂 `joint_count` 6），基类再继承 `LowerControllerBase`。`joints_`、`enable_receiver_`、三个超时成员、`sequence_watermark_` 及 `reset_sequence_watermark`、`reset_authorization` 都由基类持有，派生不得重声明；各派生只定义自己的纯数据结构 `ReferenceCache reference_cache_`（含 `uint64_t epoch{}`、`mit::TimePoint accepted_at{}`、`Reference reference{}` 及各自需要的字段）并实现非 override 的 `void clear_reference_cache()`；后者只清参考缓存，绝不修改 `sequence_watermark_`。

#### 从基类到三实现的并列阅读路线

先读基类 [mit_controller_base.hpp](common/controller_base/include/engibot_controller_base/mit_controller_base.hpp) 的公共类型、六个受保护钩子和唯一的 final 每拍流程，再按同一顺序并列读三套实现（每套都先看类外参考结构和 `ReferenceCache`，再看六个私有 override 与各自生命周期、绑定）：

1. 云台 1 轴：[gimbal_mit_controller.hpp](core/gimbal/gimbal_mit_controller/include/gimbal_mit_controller/gimbal_mit_controller.hpp) → [gimbal_mit_controller.cpp](core/gimbal/gimbal_mit_controller/src/gimbal_mit_controller.cpp)
2. 底盘 8 轴：[swerve_mit_controller.hpp](core/swerve/swerve_mit_controller/include/swerve_mit_controller/swerve_mit_controller.hpp) → [swerve_mit_controller.cpp](core/swerve/swerve_mit_controller/src/swerve_mit_controller.cpp)
3. 机械臂 6 轴：[arm_mit_controller.hpp](core/arm/arm_mit_controller/include/arm_mit_controller/arm_mit_controller.hpp) → [arm_mit_controller.cpp](core/arm/arm_mit_controller/src/arm_mit_controller.cpp)

#### 共同接口与每拍流程

基类在 `protected` 提供继承类型 `Reference = ReferenceT`、`JointCommands = std::array<mit::JointCommand, JointCount>`、`JointFeedbacks = std::array<mit::JointFeedback, JointCount>`，以及 `Feedback{valid, all_enabled, fault, enable_lost, joints}`、`Authorization{authorized, changed, epoch, new_generation}`、`SequenceWatermark{epoch, sequence}`（`sequence=0` 表示未消费，机械臂的 `-1` 只保留为链上请求重同步标志）。`Reference` 只保存上层参考量：云台 `velocity`、底盘 `effort`、机械臂 `mode` + `target`；不得把 `JointCommand.enable` 或参考缓存当作授权有效性。六个受保护的非 const `virtual` 纯虚函数按固定顺序声明，并由各派生同名 override：

```cpp
void on_authorization_boundary(mit::TimePoint now, const Authorization & authorization);
bool read_reference(mit::TimePoint now, const Authorization & authorization, Reference & reference);
Feedback read_feedback();
mit::Action update_enable(
    mit::TimePoint now, bool reference_valid, const Feedback & feedback);
bool compute_commands(
    mit::Action action, const Reference & reference, const Feedback & feedback,
    double dt, JointCommands & commands);
void on_command_error(mit::TimePoint now);
```

`write_commands` 是受保护的非纯虚函数，默认逐轴调用 `mit::write_joint_command`；仅机械臂可按需覆盖并在整组校验后委托基类。`MitControllerBase::update_and_write_commands` 是唯一的 final 实现，三派生不再声明或定义它，每拍统一为：

1. 取 `now = mit::SteadyClock::now()`、`dt = period.seconds()`；基类读取 `enable_receiver_.read_epoch(now, command_timeout_s_)`，超过 `2^53-1` 的值归零，`new_generation = 非零且不同于记住的最后非零代次`，`changed = new_generation` 或活跃性变化；这里不改序号水位。
2. 初始化 `Reference reference{}`、`Feedback feedback{}`、`action = Disable`。若 `changed` 或未授权，先清空导出参考槽，再调用 `on_authorization_boundary(now, authorization)`；该拍不读参考、不读反馈、不进入 `update_enable`。
3. 只有已授权稳态（`authorized && !changed`，此时必有非零授权代次）才先调用 `read_reference` 得到 `reference_valid`；仅参考有效时读取 `read_feedback`，再调用 `update_enable(now, reference_valid, feedback)`，派生不再重复判断授权。
4. 所有路径最后都先声明 `JointCommands commands{}`，再依次 `compute_commands`、`write_commands`；任一返回 false 就调用 `clear_commands()`、`on_command_error(now)` 并返回 `ERROR`，否则返回 `OK`。派生在边界、撤权、失效和错误钩子内清理自己的 `ReferenceCache`、序号水位和模式锁存；`reset_authorization()` 清基类记住的最后非零代次与活跃性，`reset_sequence_watermark(epoch)` 清水位。

三套下层只使用 `/robot/enable` 的 `EnableReceiver` 授权和链式参考接口；授权入口只在基类，派生不直接读取 epoch。`bind_joint_interfaces` 在激活时绑定一次，机械臂保留六轴整帧校验、四种模式、−1 重同步、重力补偿、跟踪前馈与故障/失去使能锁存。

#### 三套 MIT 下层的必要差异

| 项目 | 云台（1 轴） | 底盘（8 轴） | 机械臂（6 轴） |
| --- | --- | --- | --- |
| 参考结构 | `GimbalReference{std::array<double, gimbal_reference::joint_count> velocity{}}`；链式槽 0 为速度，槽 1/2 为原命令 steady 时间戳，槽 3/4 为序号和 `gimbal_epoch`；`ReferenceCache` 另存原始命令接收时间等特有字段 | `SwerveReference{std::array<double, swerve_reference::joint_count> effort{}}`；槽 0–7 为驱动/转向力矩，槽 8/9 为序号和 `swerve_epoch`，固定关节名仍集中在 `swerve_reference.hpp` | 15 槽参考：0–11 为交错 position/velocity，槽 12 为序号（`-1` 请求重同步），槽 13 为授权代次，槽 14 为 `execution_mode`（0 释放、1 重力、2 跟踪、3 Hold；手动锁与空闲锁同码）；`ReferenceCache` 另存请求/目标记录等特有状态 |
| 反馈 | 单轴完整反馈（位置、速度、力矩、年龄、错误码）放入 `joints[0]`；`valid` 表示反馈有效且无故障，`all_enabled` 表示确认使能，`fault` 区分故障；反馈无效时清输出并回 `Disable` | 只读取 8 轴的 `feedback_age` 和 `error_label`，不读运动状态；任一轴反馈无效或故障即整组无效，八轴全部确认才 `all_enabled` | 读取 6 轴完整反馈并逐轴保存确认状态；已确认轴掉到 0 置 `enable_lost`，反馈无效/故障使整组 `Disable`，`all_enabled` 表示全组确认 |
| 使能与掉使能 | 三态 `Disabled → Enabling → Enabled` 请求：等待硬件确认失能后才 `Hold` 请求使能，确认后 `Apply` 在零速时锁存实测角并用 mit_kp、mit_kd 保持，非零速仅使用 mit_kd；掉使能、故障或使能确认超时清空输出、废弃旧参考并等待新参考 | 授权、参考和使能反馈都有效时，任一轴未确认就整组 `Hold` 重新请求使能（各轴写使能且零力矩），按公共使能期限确认；八轴全确认后 `Apply` 输出参考力矩；故障/反馈无效清输出，恢复后授权和参考仍有效即可沿用参考 | 六轴使能动作 `mit::Action::Hold` 等待全组确认，确认前即校验重力计算但不进入 Gravity/Hold/Tracking 执行模式；反馈无效、故障、已确认轴掉使能或 `enable_timeout_s_` 确认超时整组清零并锁存故障；`Apply` 后才执行三态物理阻抗（Gravity、Hold、Tracking，Track 保持仅重力前馈） |
| 超时 | `command_timeout_s_` 同时检查 Manager 授权新鲜度（基类 `EnableReceiver`）与参考中原始命令接收时间；`reference_timeout_s_` 检查缓存参考；`feedback_timeout_s_` 检查反馈；`enable_timeout_s_` 只等待电机使能确认 | `command_timeout_s_` 检查 Manager 授权新鲜度；`reference_timeout_s_` 检查缓存参考新鲜度；`feedback_timeout_s_` 检查各轴使能回执年龄；按公共使能期限确认 | `command_timeout_s_` 检查 Manager 授权新鲜度；`reference_timeout_s_` 限制参考/目标保持并触发状态机回退；`feedback_timeout_s_` 检查反馈；`enable_timeout_s_` 等待全组使能确认 |
| 模式与锁存 | 无跨拍控制模式；授权边界、撤权、过期、失效和写入失败丢弃缓存与参考槽并回到禁用状态，旧命令不能复活 | 无跨拍控制模式；只缓存当前有效授权下更新且完整的 effort 帧；授权边界、撤权、过期、失效和写入失败清缓存与输出，换会话/普通序号不触发换代；**维持 Hold 重新请求**使能 | 下层跨拍执行失能/Gravity/Hold/Tracking；Hold 锁点由下层首次真正 Apply Hold 捕获，上层 Hold/Gravity 仍逐拍发实测角与零速。电机故障在同一授权代次切模式或交权不能复位，只有 `/robot/enable` 真正新的非零 `arm_epoch` 允许重新确认；跟踪故障同代连续 Track 不恢复，须先合法递增 Hold 或 Gravity 再双 −1 握手、首拍实测零速、后续跟踪；越限消耗序号但旧目标新鲜时沿用、超时才退 Hold，序号回退立即退 Hold；**不改变 `-1` 重同步与首帧锁实测位置/零速度语义** |

机械臂下层跨拍保持失能、Gravity、Hold 或 Tracking 执行模式。跟踪超时退回 Hold 时，六轴已使能就用 `Apply` 输出 Hold 增益和重力前馈。使能动作 `mit::Action::Hold` 仅用于等待使能确认，不等同于执行模式 Hold。云台失能时直接清零输出。

### 云台配置和启停

- 上层独占云台的 `/robot/command` 订阅，参数含 `operator_command_topic` 和 `max_yaw_rate`（见 [上层配置](core/gimbal/gimbal_motion_controller/config/gimbal_motion_controller.yaml)）。下层订阅 `/robot/enable`，参数 `enable_topic` 默认 `/robot/enable`，`command_timeout_s` 检查 Manager 授权新鲜度并判断参考中原始命令接收时间，`enable_timeout_s` 只等待电机使能确认；下层不读取 `operator_command_topic`，也不使用 `OperatorCommandReceiver` 或解析原始意图。`joint` 和 `command_timeout_s` 在两层保持一致。`mit_controller_name` 指向实际下层实例。反馈、参考、使能超时与 `mit_kp`、`mit_kd` 由 [下层配置](core/gimbal/gimbal_mit_controller/config/gimbal_mit_controller.yaml)管理。
- 新会话、通道授权改变或失效、撤权或失能先释放，清除点以前的输入不能再次使能。新的有效命令先等待硬件确认失能，再以当前位置、零增益请求使能。收到使能反馈后，有效零速保持 enable=1 和原 kd。超时、故障、失能及反馈过期清零六个命令并等待新输入。
- [MuJoCo 启动文件](../../simulation/mujoco/launch/simulation.launch.py)先装各下层，再装各上层，使用同一 spawner 的 `--activate-as-group`。Humble 根据借用关系在每拍先更新生产者。停机先停上层、再停下层，或同组停用。固定臂只加载机械臂链，默认整机加载机械臂和底盘，`operator:=true` 再加载云台链及机器人配置。关闭 controllers 后只加载状态广播器。`mhe:=true` 仅适用于带控制器的整机。

## 两路接口迁移与限制

- 旧 `OperatorCommand.msg` 的 `actuation_enabled`、`enable_epoch` 已被移除，改为 `swerve_epoch`、`gimbal_epoch`、`arm_epoch`、`gantry_epoch`；新增六字段 `EnableCommand.msg`，下层改订 `/robot/enable` 并使用 `operator_command/enable_receiver.hpp` 的 `EnableReceiver`。新旧消息与参数不兼容，不能混跑。
- 重建时先清理所选包 CMake 缓存并重建 `input_interface`、`operator_command`、`engibot_manager` 及六个控制器，再同时启动 manager 与控制器；旧端点或旧参数文件不会自动回退，始终要求有效授权。上层只订阅 command、下层只订阅 enable，两路普通 `sequence` 各自校验回退，不要求时时相等。
- 四个通道代次独立：全局授权变更、重启（正常同机单调时钟下）及底盘撤选再选分配新代次；撤权归零，不因每拍或普通速度变化更换。机械臂在全局授权期间始终有非零 `arm_epoch`，手动退出未手动选中时沿用该授权并发送 `execution_mode=3` Hold 参考（手动锁与空闲锁同码）；同一 ET08 `SA=1` 下 `SC=1/2` 与 `SC=3` 交接双方保有已获代次（`arm_epoch` 不变，已获 `gantry_epoch` 也保留），离开 `SA=1` 后重新进入才为机械臂分配新代次，下层换代当拍丢弃槽并失能一拍；已获 `gantry_epoch` 在同一全局授权内不因撤选、`SA=2` 或重入清零，只有失败闭合（fail-closed）或撤权后的新全局授权才要求重新显式居中 `SA=1 SC=3` 选择并分配新代次；溢出 `2^53-1` 时失能。正常进程重启依赖同机单调时钟不复用旧代次；系统重启会重置单调时钟，不保证跨重启唯一。
- 参数含义按职责区分：`command_timeout_s` 继续判断正式话题新鲜度（上层看 `/robot/command`，下层经 `EnableReceiver` 看 `/robot/enable`）；云台和机械臂下层的 `enable_timeout_s` 表示等待电机确认使能；底盘没有独立的使能确认超时。
- 机械臂 `arm_epoch=0` 表示上层没有新参考：上层把链式参考槽清成 NaN，并不写 `execution_mode=0`；`execution_mode=0` 只是共享参考常量中的显式释放编码，不保证实际发送。有效授权下参考中断、过期或残帧由下层回退（如跟踪退回 Hold）；下层撤权只由 `/robot/enable` 的 `EnableReceiver` 独立决定。Arm 参考序号从 1 开始递增，−1 为请求下层从实测位置重新同步的标志。

## 在 WSL 中验证

旧 CMake 缓存可能指向迁移前目录。以下命令从工作区根执行，先做模型一致性检查，再清理所选包的 CMake 缓存并构建。`roots` 只列出本次需要扫描的包目录（不扫描整个 `src` 或 `Controller`），`colcon list/build` 都只在 `"${roots[@]}"` 内发现包；已有 MPC 生成文件按原样随包移动，CMake 读取 JSON 中的求解器名并使用当前源码目录。不要依赖旧生成 Makefile 中记录的工作区路径。

```bash
cd "$HOME/myk/27_engibot_k2"
source /opt/ros/humble/setup.bash
export ACADOS_SOURCE_DIR="$HOME/myk/deps/acados-v0.6.0"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH:-}"
py="$HOME/myk/.venvs/swerve-mpc/bin/python"
# roots 相对 WSL 工作区根 $HOME/myk/27_engibot_k2，只列本次需要的包目录
roots=(
    src/RosInterface/arm_controller_interface
    src/RosInterface/input_interface
    src/Description/engibot_description
    src/Controller/common/controller_base
    src/Controller/common/operator_command
    src/Controller/lib/control/engibot_control
    src/Controller/lib/control/mpc/swerve
    src/Controller/lib/model/arm
    src/Controller/lib/estimation/mhe/swerve
    src/Controller/core/arm
    src/Controller/core/gimbal
    src/Controller/core/swerve
)
"$py" -B src/Controller/lib/control/mpc/swerve/model/check_generated_geometry.py
"$py" -B src/Controller/lib/estimation/mhe/swerve/model/check_vehicle_mhe.py
colcon list --base-paths "${roots[@]}"
colcon build --base-paths "${roots[@]}" --cmake-clean-cache \
    --cmake-args -DACADOS_SOURCE_DIR="$ACADOS_SOURCE_DIR"
source install/setup.bash
```

模型生成、开关与独立观测要求见 [MHE 说明](lib/estimation/mhe/swerve/README.md)。整机依赖和所有启动组合的检查命令见 [MuJoCo 说明](../../simulation/mujoco/README.md)。
