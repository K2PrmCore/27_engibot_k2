# v3 控制链阅读顺序

比较基线为 WSL `/home/k2tok3/myk/27_engibot_k2` 工作树，HEAD `299d6d2d6ee3da572138d7fd7c64ed828390b78d`。工作前跟踪文件与普通未跟踪文件无待处理差异。已有忽略目录 `.vscode/`、`debug/`、`reference/` 和 `temp.md` 未作为正式链路。用本地 ref 验证功能边界，WSL 安装的 Humble Controller Manager 和 Controller Interface 为 2.53.1，Pinocchio 为 4.0.0。

## 阅读顺序

1. 从 Hardware 的反馈解码、命令句柄及停机路径入手。已有 Hardware 参考稿供比较，本轮分析以正式实现为准。 [Hardware 参考稿](../../../Hardware/refactor_reference/README.md)
2. 先读 MIT 的激活、模式和写出，再逆着 reference 找 Motion 的 Hold 与 Follow。对照正式服务字段和两个 YAML 的六轴顺序。 [Controller 参考稿](README.md)
3. 向下核对 Description 的机构、坐标和七个 arm Hardware 关节，再沿第二轴测量角回到动力学库。 [Description 参考稿](../../../Description/refactor_reference/README.md) · [Arm Dynamics 参考稿](../../lib/refactor_reference/README.md)
4. 回到 Bringup，按 launch、模型、Controller Manager 和 spawner 确认实际入口和初始状态。 [Bringup 参考稿](../../../Bringup/refactor_reference/README.md)

## 跨层契约

| 方向 | 首个示例字段 | 坐标与时序 |
| --- | --- | --- |
| Hardware 到控制器 | `engibot_arm_joint_2/position`、`velocity`、`effort` | 关节坐标，rad、rad/s、N·m。正式 Hardware 解码、按 `direction` 换号，再把状态供两控制器同时读取 |
| Motion 到 MIT | `arm_mit_controller/engibot_arm_joint_2/position`、`velocity` | 同一关节坐标与六轴顺序，每轴依次 position、velocity。`read → Motion.update → MIT.update → write` 的管理器标称周期 5 ms |
| MIT 到 Hardware | `engibot_arm_joint_2/{position,velocity,effort,kp,kd}` | MIT 输出五项；第六项 `enable` 独立，当前 arm 控制器无人认领。`DisableMode` 写五项零值 |
| 动力学支路 | `q[1]` → `g(q)[1]` → `effort` | 以六轴模型根坐标的负 Z 重力计算，按关节顺序输出 Nm 并作比例缩放 |
| 向上反馈 | `/joint_states` 与 `/dynamic_joint_states` | 状态广播走独立路径。RSP 使用 `/joint_states` 与 URDF 计算 `/tf` 和 `/tf_static` |
| 只到 Hardware 的分支 | `front_left_steer2dummy_joint`、`gimbal_yaw_joint`、`engibot_arm_effector_joint` | v3 有相应几何、CAN 映射和句柄。当前唯一 launch 只加载 arm 六轴控制器和 broadcaster，后三条执行链缺少对应的控制器接线 |

打开交互框架图选择分支、查看命令/反馈、周期或生命周期，并点节点或连线定位源码。 [v3 控制框架图](v3_control_framework.html)

## 尚待决定和验证

工作树中的包名、Xacro 入口、六轴名称、重力模型文件、Motion reference 句柄匹配与 Follow 字段是实际断点，参考稿分别给出修正。正式驱动尚未消费模型中的 `/engibot/enable` 声明。是否采用 ref 的共享使能、授权丢失时如何处置旧 reference、是否需重新请求模式，须先定义。底盘的电机侧与轮侧标度、云台的世界/车体 yaw 及 IMU 时效、末端的机构标定也需要独立确认。

静态核对覆盖三个 Hardware 模型分支的 16 个关节、Motion 到 MIT 的 12 个 reference 完整名、MIT 到 Hardware 的 30 个命令句柄、两份逐字保留的服务定义及图文的本地源码链接。在相同 HEAD 上，正式跟踪文件及暂存区内容校验值与制作前一致。

用户集成后可先验证编译、Xacro 展开、mock 插件加载与控制器切换，再分别验证真实 CAN 反馈、周期和停机。构建与 mock 命令列在 Bringup 参考稿。图的 JavaScript 已做语法检查，Orca 内嵌样式和实际浏览器交互待打开核对。
