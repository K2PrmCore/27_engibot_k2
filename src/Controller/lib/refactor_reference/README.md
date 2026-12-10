# Arm Dynamics 参考稿

MIT 的 Gravity、Locking 和 Tracking 都需要把测得的六轴关节角 `q` 映射成重力前馈 `g(q)`。动力学库只负责模型及计算，它可以在控制器配置阶段报告模型错误，在周期阶段复用 Pinocchio `Data`。系统 URDF 描述七台电机及末端，动力学模型使用固定底座六轴。 [MIT 配置](../../core/refactor_reference/arm_mit_controller_reference/src/arm_mit_controller.cpp#L43) · [Pinocchio v4.0.0 RNEA 与重力](https://github.com/stack-of-tasks/pinocchio/blob/v4.0.0/include/pinocchio/algorithm/rnea.hpp#L124-L148)

## 功能对照

`ref` 表示 `/home/k2tok3/myk/27_engibot_ref/ros2_ws/src`。

| 功能 | 本地 ref 证据 | v3 现状 | 参考稿 |
| --- | --- | --- | --- |
| 六轴几何和重力来源 | `arm_identification_controller/model/arm6_sw.urdf:8–209` 给出固定底座六轴，`robot_controller/src/arm/arm_controller.cpp:438–473` 分别加载模型和惯性参数 | MIT 默认查找未在树内的 `engibot_arm_description/urdf/engibot_arm_dynamic.urdf` | 增加 `arm_dynamics/config/engibot_arm_dynamic.urdf`。六轴顺序、固定安装、原点、轴、限制和 CAD 惯性从当前 `arm.xacro` 投影，并与 ref 逐项一致 |
| 对齐惯性帧 | `robot_controller/src/arm/arm_dynamics_model.cpp:64–143` 校验 `parameter_frame: urdf_link` 并用平行轴定理转到质心 | v3 使用带 `engibot_arm_` 的链接键和同一转换 | 保留现有 YAML 字节、关节索引和帧一致性校验。直接用 Eigen `allFinite()` 表达矩阵验证 |
| 周期重力与扩展算法 | `robot_controller/src/arm/arm_dynamics_model.cpp:175–194` 调用 `computeGeneralizedGravity` | MIT 访问 Pinocchio 重力。库中还编译 KDL，FK、Jacobian、DLS 仅由未接线的 Cartesian 消费 | 重力函数直接取 Pinocchio 返回的 `data.g`，保留失败时零输出。KDL 和未接通的算法维持现有实现及 API |

## 输入、坐标和失败

每周期第二轴的 `engibot_arm_joint_2/position` 测量填入 `q[1]`（rad）。算法使用在固定模型基座坐标内的 `(0,0,-9.81) m/s²`。配置阶段按 `engibot_arm_link_1..6` 读取以 URDF link 帧表达的质量 `m`（kg）、一阶矩（kg·m）和原点惯量（kg·m²）。求质心 `c` 后，使用 `I_com = I_origin - m (||c||² I - c cᵀ)`，然后将惯性和原关节顺序交给 Pinocchio。输出 `g(q)[1]`（N·m）按 MIT 的 `gravity_gains[1]` 缩放，作为 `effort` 前馈。电机的反馈扭矩通过 Hardware 独立返回。 [动力学模型加载](arm_dynamics_reference/src/cartesian_solver.cpp#L39) · [惯性参数](arm_dynamics_reference/config/engibot_arm_dynamic_config.yaml)

缺文件、YAML 格式、模型维度、关节次序或名下 link frame 不符会使配置失败。调用重力时，未初始化或非有限 `q` 直接失败，计算抛异常或得到非有限扭矩则输出清零并报失败。MIT 收到失败后走原 `ERROR` 分支。镜像的 URDF 保留 CAD 惯性字段，当前求解使用 v3 配置覆盖六个 link 的惯性。省略的 effector 还没有已核验的载荷参数，模型也未表示整机云台或车体姿态。 [六轴 URDF](arm_dynamics_reference/config/engibot_arm_dynamic.urdf) · [重力求解](arm_dynamics_reference/src/cartesian_solver.cpp#L167)

Pinocchio 的重力专用计算与速度、加速度均为零的 RNEA 对应。使用整套系统 URDF 会把未纳入六轴向量的关节带进模型；使用专用 URDF 可以保留六标量维度，维护时需同步几何。运行期解析或展开 Xacro 能减少模型副本，但要引入生成和文件交接流程。当前 `CMakeLists.txt:52–54` 已安装 `config/`，参考稿把专用 URDF 和惯性配置放在一起，MIT 的两个路径仍可分别覆盖。 [正式安装规则](../arm_dynamics/CMakeLists.txt#L52) · [Pinocchio v4.0.0 重力说明](https://github.com/stack-of-tasks/pinocchio/blob/v4.0.0/include/pinocchio/algorithm/rnea.hpp#L124-L148)

## 逐文件对照

```bash
cd /home/k2tok3/myk/27_engibot_k2/src/Controller/lib
formal=arm_dynamics
draft=refactor_reference/arm_dynamics_reference
git diff --no-index -- "$formal/include/arm_dynamics/cartesian_solver.hpp" \
    "$draft/include/arm_dynamics_reference/cartesian_solver.hpp"
git diff --no-index -- "$formal/src/cartesian_solver.cpp" "$draft/src/cartesian_solver.cpp"
git diff --no-index -- "$formal/config/engibot_arm_dynamic_config.yaml" \
    "$draft/config/engibot_arm_dynamic_config.yaml"
git diff --no-index -- /dev/null "$draft/config/engibot_arm_dynamic.urdf"
git diff --no-index -- \
    /home/k2tok3/myk/27_engibot_ref/ros2_ws/src/arm_identification_controller/model/arm6_sw.urdf \
    "$draft/config/engibot_arm_dynamic.urdf"
```

集成时恢复 `arm_dynamics/` include 前缀。对照已匹配七个 link 的惯性（底座加六轴）及六轴所有 `origin/axis/limit/parent/child` 字段。待用户在集成后编译，并用选定姿态核验六轴顺序、重力符号和数值。
