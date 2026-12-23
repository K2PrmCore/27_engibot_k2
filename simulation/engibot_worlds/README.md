# Engibot MuJoCo 场地资源

本包只提供 `engibot_mujoco` 的场地数据，不包含可执行文件或机器人模型。场地按场景目录组织在 `scenes/<world>/scene.xml`，由 `engibot_mujoco` 的 `world_model` 读取并加入物理模型；自由观察窗口和主摄像头模型还读取同目录可选的 `visual.xml` 与 `assets/` 高面数视觉网格。安装后目录位于 `share/engibot_worlds/scenes/<world>/`。

当前包含 `flat`、`test`、`rmuc_2027`。`world` 缺省为 `flat`，整机默认行为保持原无限平面；`flat` 只含一个 `plane`，`test` 只含有限 `box`，不在同高叠加无限平面；`rmuc_2027` 来自官方 `RMUC2027_V1.0.0.stp`，同目录有 `scene.xml`、`visual.xml`、`assets/` 和生成说明 `README.md`。

## 场景文件格式

`scene.xml` 是带版本号的声明式 XML，所有坐标都在 MuJoCo 世界系中，+X 前、+Y 左、+Z 上，地面 z=0。`size` 沿用 MuJoCo 的半尺寸约定。

```xml
<scene version="1" name="example">
    <materials>
        <material name="normal" rgba="0.42 0.45 0.49 1.0" friction="1.0" condim="3"/>
    </materials>
    <spawn x="0.0" y="0.0" z="0.0" yaw="0.0"/>
    <geoms>
        <geom name="floor" type="box" pos="0.0 0.0 -0.025"
            size="4.0 3.0 0.025" material="normal"/>
    </geoms>
</scene>
```

- `version`：当前为 `1`；`name` 必须与目录名一致。
- `materials/material`：`name` 唯一；`rgba` 为 4 个 0～1 的颜色分量；`friction` 是目标轮地滑动摩擦系数（正数，示例值非实测）；`condim` 允许 1、3、4、6，当前场景统一为 3。材质颜色只用于显示，摩擦只通过显式轮地接触对生效，不改机器人或场地 geom 的默认摩擦、优先级和 solver 参数。
- `spawn`：`x`、`y`、`z` 为出生位置（m），`yaw` 为绕世界 Z 轴的出生偏航角（rad）。机器人轮胎底面高度仍由 `robot_model` 按轮半径和安装高度抬升，出生 `z` 叠加在该抬升量上。
- `geoms/geom`：`name` 唯一；`type` 当前支持 `box` 和 `plane`；`pos` 默认 `0 0 0`；`quat` 为 `w x y z`，默认 `1 0 0 0`；`box` 的 `size` 是三个正半轴长；`plane` 的 `size` 为 `x y grid`，`x y` 为 0 表示无限平面，`grid` 仅用于显示网格间距；`material` 必须引用已定义材质。场地 geom 默认 `contype=conaffinity=1`，与机器人原有对地接触过滤一致。物理加载器只接受 `box` 和 `plane`，不接受 mesh。

### 可选的 `visual.xml` 视觉清单

场地目录可带可选的 `visual.xml` 和 `assets/`，只由 `make_viewer_model()`（自由观察器和主摄像头进程）读取；`world_model::load_world()` 与物理插件不读取它。没有 `visual.xml` 的 `flat`/`test` 保持原显示行为。

- 根元素 `<visual version="1" name="<world>">`；可选 `<source>` 记录来源 STEP、单位和坐标变换。
- `<materials><material name="..." rgba="..."/></materials>`：只用于视觉颜色。
- `<meshes><mesh name="..." file="assets/..." material="..." rgba="..." pos="..." quat="..." faces="..."/></meshes>`：`file` 必须相对场地目录且为二进制 STL 分块（1～180000 面，加载器硬上限 200000 面）；`faces` 与 STL 头一致；`pos`/`quat` 为该网格在场地世界系中的位姿（`rmuc_2027` 顶点已烘焙，全部为单位位姿）；`rgba` 若给出则必须与 `material` 对应颜色一致。缺失声明文件时加载器抛出带完整路径和 `visual.xml` 路径的错误，观察器/相机进程记录后禁用该窗口，物理继续无窗口运行。
- 视觉 geom 在查看器/相机模型副本中挂在 `world`，加入 `visual_group = 1`、`contype=conaffinity=0`、`mass=density=0`，使用清单 `material` 和 `rgba`，不由机器人外观配色覆盖。物理 `model.cpp` 仍要求 `nmesh == 0`，不会读取 `visual.xml` 或 117 MiB STL。
- 有 `visual.xml` 时，`scene.xml` 的 107 个碰撞代理在查看器/相机副本中放入 `collision_group = 2`：正常视觉不叠加代理，按 `V` 切到 Collision 时隐藏 CAD 并显示代理；无 `visual.xml` 的 `flat`/`test` 场景代理仍在 group 0。

## 轮地接触对

`world_model::add_world()` 为每个场景 geom 与四个轮碰撞体建立显式 `<pair>`，只覆盖轮地接触：轮碰撞体由 `robot_model` 命名为 `<corner>_wheel_collision`，接触对取该 geom 所用材质的 `friction`（同时写入切向两个方向）和 `condim`，滚转/扭转为 MuJoCo 默认值，`solref`、`solimp` 不设置。其他机器人 geom 对场地的接触仍走原有 geom 混合规则，不额外生成接触对。`rmuc_2027` 因此有 `107 × 4 = 428` 个显式对。

当前目标值仅为示例，非实测：`normal = 1.0`、`slippery = 0.5`、`rough = 1.2`，`condim = 3`。

## `test` 场地布局

范围：x ∈ [-3.6, 4.8]，y ∈ [-3.0, 3.0]，地面顶面 z=0。

| 区域 | 位置与尺寸 | 材质 / 摩擦 | 用途 |
| --- | --- | --- | --- |
| 中央出生区 | x ∈ [-3.6, 4.8]，y ∈ [-1.2, 1.2]，顶面 z=0 | `normal` / 1.0 | 空旷出生与正常路面 |
| 彩色分区路面 | 北侧 y ∈ [1.2, 2.2]；南侧 y ∈ [-2.2, -1.2]；外侧 y ∈ [-3.0, -2.2] 与 [2.2, 3.0] | `slippery` / 0.5；`rough` / 1.2；`normal` / 1.0 | 三条横向色带，地面为 5 条相邻有限箱体 |
| 上坡道与平台（+X） | 坡道顶面 (x,z) 从 (1.8, 0) 到 (3.0, 0.15)，宽 1.6；平台 x ∈ [3.0, 4.2]，宽 1.6，顶面 z=0.15 | `normal` / 1.0 | 连续上坡和平台，坡度 7.125° |
| 低台阶（-X） | x ∈ [-2.4, -1.8]，y ∈ [-0.6, 0.6]，顶面 z=0.03 | `normal` / 1.0 | 3 cm 低台阶，低于轮半径 6.5 cm 和底盘最小离地约 8.54 cm |
| 狭窄通道（-Y） | 两墙内侧面 x = ±0.45，净宽 0.90，y ∈ [-2.3, -1.3]，墙高 0.25 | `normal` / 1.0 | 零姿碰撞足迹约 0.58 × 0.58 m，单侧余量约 0.16 m |
| 机械臂工作台（+Y） | 台面顶 z=0.35，x ∈ [-0.7, 0.3]，y ∈ [1.45, 2.10]，四条 5 cm 方腿 | `normal` / 1.0 | 位于湿滑色带上，供机械臂接近与遮挡检查 |

最近障碍物为通道入口角点 (0.45, -1.3)，距出生原点约 1.376 m；机器人零姿碰撞包络最大水平半径约 0.406 m，出生净空超过 0.9 m。所有地面条带在 y = -2.2、-1.2、1.2、2.2 处同为 z=0 并精确相接；坡道顶面两端精确接到地面 z=0 和平台 z=0.15；平台顶面与坡道高端同为 z=0.15。`test` 不使用 `plane`。

## `rmuc_2027` 场地（官方 RMUC2027_V1.0.0.stp）

- 坐标与地面：变换为 `x/1000`、`(y-1624.345)/1000`、`(z+1640.34)/1000`。地面为沿 Y 对称的双坡屋脊，**不是水平面**：上表面拟合 `z_ground(y) = -0.000999 - 0.026186 |y|`（m），y=0 中线约为 `-0.000999 m`，y=±8.0016 m 两端约为 `-0.210533 m`；背面（法向朝下的底面）是水平面 `z ≈ -0.301 m`，不应与上表面混淆。
- 物理：`scene.xml` 只有一个材质 `normal`（rgba 0.42/0.45/0.49/1.0，friction 1.0，condim 3，示例值），`spawn = (9.70, 0.0, 0.0, yaw=π)`（暂定红方出生，朝向场地中心 -X），107 个有限 `box`，无 `plane`，共 428 个显式轮地接触对；物理 `nmesh == 0`。出生点到最近非地面代理（`red_base_plate_west`）距离约 1.09 m，减去 0.406 m 机器人水平包络余量约 0.68 m。
- 四轮高度：红方出生 yaw=π 时四个轮心世界 y = ±0.185 m（左右对称），对应地面顶面均为 `-0.005843 m`，**四轮对地高度差为 0**；`spawn z=0` 时轮胎最低点 z=0，轮心线处初始离地约 5.843 mm（考虑 0.025 m 轮宽外缘约 6.17 mm），落地时只产生垂直小落距。
- 视觉：`visual.xml` 含 12 个量化颜色材质、78 个二进制 STL 分块（顶点已烘焙到米制世界系，`pos/quat` 全为单位位姿），共 2,454,017 面、122,707,402 字节（117.02 MiB），单块 2～180,000 面（<200,000 面 decoder 上限），组件名与 `scene.xml` 107 个代理名无冲突。
- 视觉网格编译风险静态核对：78 块全部满足 MuJoCo 4.1.0 `mjCMesh`（`inertia=SHELL`）的静态条件——唯一顶点数 ≥4（最少 4）、面数 ≥1（最少 2）、表面积 ≥0.00517 m²、全部顶点有限且 |坐标| < 2^30、壳惯量特征值为正且满足 A+B≥C；CAD 曲面中有 76 块开放（边界边）、30 块非流形、1726 个退化三角形（约 0.07%，分布在 28 块），这是开放薄壳/分块的预期形态。查看器对全部 mesh 资产使用 `mjMESH_INERTIA_SHELL`，依据 SDK `user_mesh.cc` 对薄/开放表面明确报错提示 “Try setting inertia to shell”；因此不按闭合实体体积求惯量。
- 生成与复核工具在 `tools/rmuc_2027/`（不随本包安装）：`convert_visual.py`（OCP 7.9.3.1.1 离线转换）、`build_scene.py`、`verify_scene.py`；完整来源、哈希、命令、碰撞简化范围与误差见 `scenes/rmuc_2027/README.md`。

## 安装规则与包依赖

- `engibot_worlds` 是纯数据 `ament_cmake` 包，`install(DIRECTORY scenes DESTINATION share/${PROJECT_NAME})` 会递归安装 `scene.xml`、可选 `visual.xml`、`assets/`（以及 `rmuc_2027/README.md`）；`tools/` 位于 `scenes/` 外，仅作离线生成/核对，不安装。
- `engibot_mujoco` 在 `package.xml` 中声明 `<depend>engibot_worlds</depend>` 并在 `CMakeLists.txt` 中 `find_package(engibot_worlds REQUIRED)`；`world_model`/`viewer_model` 通过 `ament_index_cpp` 读取安装后的 `share/engibot_worlds/scenes/<world>/`。`visual.xml`/STL 仍由 `viewer_model` 在查看器/相机启动时一次性读入 VFS，不需要新增构建或运行依赖。
- `simulation.launch.py` 的 `world_unavailable()` 检查安装目录下 `scenes/<world>/scene.xml` 是否存在；未知场地在 launch 阶段报 `Unknown world '...'` 并列出路径。`flat`/`test` 与 `world:=rmuc_2027` 使用同一 `world` 参数，`model:=arm` 仍不加载场地。
