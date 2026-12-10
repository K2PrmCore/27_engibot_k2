# Bringup 参考稿

Bringup 决定装配哪个 URDF、启动哪些进程及用哪份参数。当前 v3 只有机械臂 launch。它设置 Controller Manager 的 200 Hz 周期和三个插件实例，控制器本身负责控制策略。参考稿把原来不存在的两项包依赖改为 `engibot_description` 与 `engibot_hardware`，并解析实际存在的 `urdf/arm.urdf.xacro`。 [正式 launch](../engibot_arm_bringup/launch/engibot_arm.launch.py#L8) · [参考 launch](engibot_arm_bringup_reference/launch/engibot_arm.launch.py#L9) · [参考依赖](engibot_arm_bringup_reference/package.xml#L12)

## 功能对照

`ref` 表示 `/home/k2tok3/myk/27_engibot_ref/ros2_ws/src`。

| 功能 | 本地 ref 证据 | v3 现状 | 参考稿 |
| --- | --- | --- | --- |
| 选 URDF 并连接 Controller Manager | `robot_bringup/launch/arm_controller.launch.py:9–32` 从包 share 查找 arm，展开后传给 RSP 与管理器。`swerve_gimbal_test.launch.py:36–48` 则用 description 话题转接 | arm launch 使用的话题 remap 合适，但路径仍是旧包与旧文件名 | 查找正式 Description share，传一个明确的 arm 前缀。沿用现有 remap，RSP 向 `/robot_description` 提供 URDF |
| 配置并启动控制器 | `robot_bringup/launch/arm_controller.launch.py:34–61` 用 spawner 起两个插件，ref 的 Arm 依赖自己的使能权限 | `controllers.yaml:1–12` 给出 200 Hz 和实例。两个 arm spawner 已传 `--inactive` 和各自 `--param-file` | 保持插件类型、实例名称、各自 YAML 及 inactive。继续独立启动只读 broadcaster |
| 独立、整机和模拟接入 | `robot_bringup/launch/swerve_gimbal_test.launch.py:100–125` 分别组织 broadcaster 与底盘/云台。`robot_description/urdf/gimbal_control.xacro:9–15` 提供 mock 分支 | v3 已有多个 Description 入口，arm 控制宏也支持 `use_fake_hardware`，但 arm launch 没有传入该参数 | 将已有 mock 选择接到 arm launch，缺省沿用实机插件。无已确认控制器和权限契约的底盘、云台继续停在模型和 Hardware 边界 |

## 从启动到周期

1. `arm_prefix:=engibot_arm_` 让几何与 `ros2_control` 都声明 `engibot_arm_joint_1..6`，以及同样带前缀的第七关节。`robot_state_publisher` 以 transient local 发布 `/robot_description`。管理器收到首份描述后初始化资源并创建服务，spawner 通过 `/controller_manager` 完成加载和配置。模型、包或插件无效时，不能完成这条准备路径。 [RSP 3.0.3 README](https://github.com/ros/robot_state_publisher/blob/3.0.3/README.md#L4-L24) · [Controller Manager 2.53.1 描述订阅及服务](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/controller_manager.cpp#L352-L389) · [Humble spawner 配置与切换](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/controller_manager/spawner.py#L227-L263)
2. 软件控制器 inactive 与 Hardware lifecycle 分别管理。无显式初始状态覆盖时，Humble 管理器会尝试激活 Hardware。这里保持原 Hardware policy。`--inactive` 仅让两个 arm 控制器配置后停在 inactive；手动激活链时，下游 MIT 要 active 或一起被请求激活。已 active 的 MIT 若需切换 chained mode，Humble 会把它加入本次停用与重新激活列表，MIT 的激活默认值会重新生效。未声明的句柄、尺寸/名称不匹配、模型初始化失败都会阻止正确连接。 [Hardware 初始 lifecycle](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/controller_manager.cpp#L436-L498) · [已激活控制器的重启](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/controller_manager.cpp#L1092-L1114) · [链式依赖激活](https://github.com/ros-controls/ros2_control/blob/2.53.1/controller_manager/src/controller_manager.cpp#L2206-L2266)
3. `joint_state_broadcaster` 读取已提供的测量句柄，第二轴 `position`（rad）、`velocity`（rad/s）、`effort`（N·m）通过 `/joint_states` 供 RSP，后者用 URDF 的第二轴几何计算 TF。`/dynamic_joint_states` 可提供正式驱动额外的温度和错误码。典型命令路径是 Motion 的 `position/velocity` reference 经 MIT 到第二轴 Hardware，电机使能由 Hardware 的独立句柄决定。生命周期切换和命令失败细节见控制器稿。 [Humble joint_state_broadcaster](https://control.ros.org/humble/doc/ros2_controllers/joint_state_broadcaster/doc/userdoc.html#published-topics) · [Controller 参考稿](../../Controller/core/refactor_reference/README.md)

ref 的传统 launch 还包含固定延时，v3 沿用 spawner 对服务的等待及 transient-local 描述交接，避免额外的定时假设。将参数和 URDF 放在各自包 share 允许启动文件保留相同的分工。显式 mock 开关只用于核对节点、接口与 TF 连线，模型内保留同样的句柄名称。V3 的真实 CAN 反馈、状态码、关节限幅、使能和动力学力矩不能通过 GenericSystem 验证。 [Humble Example 7 的 URDF、YAML 与 launch 分工](https://control.ros.org/humble/doc/ros2_control_demos/example_7/doc/userdoc.html) · [GenericSystem 2.53.1 源码](https://github.com/ros-controls/ros2_control/blob/2.53.1/hardware_interface/src/mock_components/generic_system.cpp)

## 逐文件对照

```bash
cd /home/k2tok3/myk/27_engibot_k2/src/Bringup
formal=engibot_arm_bringup
draft=refactor_reference/engibot_arm_bringup_reference
for file in launch/engibot_arm.launch.py config/controllers.yaml package.xml; do
    git diff --no-index -- "$formal/$file" "$draft/$file"
done
```

## 由用户执行 · 选定参考稿并集成后

先构建实际正式包与依赖。另开终端时需重新 source 工作区。以下启动命令选择 mock。

```bash
cd /home/k2tok3/myk/27_engibot_k2
source /opt/ros/humble/setup.bash
colcon build --packages-up-to engibot_arm_bringup
source install/setup.bash
ros2 launch engibot_arm_bringup engibot_arm.launch.py use_fake_hardware:=true
```

```bash
ros2 control list_controllers -c /controller_manager
ros2 control list_hardware_interfaces -c /controller_manager
ros2 topic echo /joint_states --once
```

核对三个实例的 lifecycle、六轴与第七关节状态、两个活动控制器之间的 12 个参考句柄以及 Hardware enable 的认领状态。刚启动时只应有 broadcaster active，两个 arm 控制器仍 inactive，此时 reference 名称的导入与可用状态需要分别观察。
