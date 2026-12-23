# RMUC 2027 官方场地静态场景（rmuc_2027）

本目录只由官方 `RMUC2027_V1.0.0.stp` 离线生成，不包含 RMUL 2027 3V3 场地，也不含机器人模型。现有其他执行者的 `scenes/flat`、`scenes/test`、`CMakeLists.txt`、`package.xml` 与 `world_model` 均未被本目录的生成流程修改。

## 1. 来源与版本

- 源文件：`H:\Desktop_data\Engibot\SW\场地\2027\RMUC2027_V1.0.0.stp`
- 大小：653,443,279 字节（623.17 MiB）
- SHA-256：`a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0`
- 文件头：`ISO-10303-21`，`FILE_NAME('00_RMUC20270001_ASM',...)`，Creo Parametric 2019164，`CONFIG_CONTROL_DESIGN` + `SHAPE_APPEARANCE_LAYERS_GROUPS`（AP203 类），单位 mm。
- 官方原件只读；未改动，也未在仓库中复制源 STEP。

## 2. 坐标系与变换复核

按约定把源 STEP 的 mm 转为 MuJoCo 世界米制：

```text
x_m = x_mm / 1000
y_m = (y_mm - 1624.345) / 1000
z_m = (z_mm + 1640.34) / 1000
```

- 场心在 `(x=0, y=0)`，红方在 +X，蓝方在 -X，+Z 向上。
- 复核地面发现：官方地面不是水平面，而是沿 Y 对称的**双坡“屋脊”地形**，屋脊在 `y=0`。对生成后的地面 STL 大平面做加权拟合得到：
  - `slope = 0.026186`（约 1.50°）
  - `ridge_z = -0.000999 m`（`y=0` 处地面高度）
  - 即 `z_ground(y) = -0.000999 - 0.026186 * |y|`，在 `y=±8.0016 m` 处约为 `-0.2105 m`。
- 该结果与约定的 `z_mm + 1640.34`（屋脊约 z=0）和场心 `y=1624.345 mm` 一致；碰撞地面也按拟合值建为两块倾斜 box，**没有**再加无限水平地面，否则会在地面低处形成重复/错误支撑。
- 上表面与背面证据（`verify_scene.py` 独立复核）：法向朝上的上表面面积 435.41 m²，z 范围 -0.210533～0 m，分南北两侧拟合斜率为 ±0.026186、截距 -0.000999 m（残差 ≤0.001 m）；法向朝下的背面/底面面积 435.26 m²，是水平面 `z = -0.301000 m`（加权平均；此前直接顶点拟合为 -0.301004 m），不能当作地面顶面。地面板为“上表面双坡、背面水平”的实体。
- 视觉资产总包络（STL 全部顶点）：`x∈[-14.000,14.000]`，`y∈[-8.002,8.002]`，`z∈[-0.301,3.498] m`。

## 3. 文件清单与准确格式

### 3.1 `visual.xml`（可供加载器接入的网格清单）

- `version="1"`，`name="rmuc_2027"`；`<source file="RMUC2027_V1.0.0.stp" units="m" up="+Z" center_y_mm="1624.345" floor_z_mm="-1640.34"/>`。
- `<materials>`：12 个量化材质 `rmuc_v00`～`rmuc_v11`，每个有 `name`、`rgba`（0～1）。颜色来自源 STEP 面颜色的高频主色（按面数加权选前 12 个并合并相近色），alpha 统一为 1.0；源 STEP 的细碎颜色/透明被简化。
- `<meshes>`：78 个条目，每个属性固定为：
  - `name`：唯一网格名（即 STL 文件名去掉 `.stl`）
  - `file`：相对 `visual.xml` 的路径，如 `assets/rmuc27_ground_m00_000.stl`
  - `component`：18 个语义分组之一：`ground`、`central_highland`、`red_highway`、`blue_highway`、`red_tower_launch`、`blue_tower_launch`、`red_resource_zone`、`blue_resource_zone`、`red_fort`、`blue_fort`、`red_base_plate`、`blue_base_plate`、`blue_fan_frame_2`、`red_fan_frame_2`、`red_fan`、`blue_fan`、`red_base_upper`、`blue_base_upper`
  - `label`：源装配组件描述（中文，如 `战场大地面_带丝印`）
  - `material`：`rmuc_vNN`，`rgba`：与该材质一致的 4 个分量
  - `pos="0 0 0"`、`quat="1 0 0 0"`：**顶点已烘焙到 MuJoCo 世界系**，所以所有条目位姿为单位位姿；加载器可直接对每个 STL 设置世界位姿零位姿
  - `faces`：该 STL 的三角面数
- 资源：`assets/rmuc27_<component>_mNN_000.stl`，二进制 STL（小端），每块面数 ≤180,000（**严格小于 MuJoCo 4.1.0 / viewer 的 200,000 面上限**），78 块共 **2,454,017 面 / 122,707,402 字节（117.02 MiB）**。
- 生成参数：OCP 线性弦差 8.0 mm、角差 0.8 rad；面方向按 STEP 面朝向修正，地面法向/包围盒复核通过。源 24 个面带 OCP 未生成三角剖分（shape 索引 20:18、10:4、21:2），已跳过并在生成日志中告警，占比很小但未逐一确认是否为退化面。
- 网格编译风险静态核对（`verify_scene.py` 的 `[mesh-compile]`）：对 78 块逐一按 MuJoCo 4.1.0 `mjCMesh`（`inertia=SHELL`）条件检查，**全部通过**：最少唯一顶点 4、最少面数 2、最小表面积 0.00517 m²、最大 884.65 m²、全部顶点有限且 |坐标|<2^30、壳惯量特征值为正且满足 A+B≥C。CAD 外观为开放薄壳：76 块有边界边（开放）、30 块含非流形边、28 块含共 1726 个近零面积三角形（约占总面 0.07%）。依据 SDK `src/user/user_mesh.cc`：非 shell 惯量会对体积/朝向报错并提示 “Try setting inertia to shell”，而 `inertia=SHELL` 只要求表面积与正定壳惯量且支持开放/薄面；`viewer_model` 对全部（机器人+场地）mesh 资产设置 `mjMESH_INERTIA_SHELL`，因此这些退化/开放分块不会触发现有失败路径。
- 接入状态：`simulation/mujoco/src/viewer_model.*` 已实现可选视觉加载。`load_visual_scene(scene_dir)` 解析并严格校验本清单（版本/名称/材质/相对路径存在/STL 头与声明 face 一致/单位位姿/rgba），缺失声明文件抛错并同时给出缺失文件的完整路径与 `visual.xml` 路径；`ViewerMeshes::add_stl()` 在查看器/相机启动时一次性把 78 个 STL 读入 VFS（`mj_addBufferVFS`）；`make_viewer_model()` 添加 12 个材质、78 个 mesh 资产和挂到 `world` 的视觉 geom（`group=1`、`contype=conaffinity=0`、`mass=density=0`、保留清单 `material` 与 `rgba`，不被机器人外观配色覆盖）。`world_model`/`MujocoSystem` 仍不读取 `visual.xml`，物理 `load_model()` 的 `nmesh==0` 检查保持；`flat`/`test` 无 `visual.xml` 时行为不变。

### 3.2 `scene.xml`（简化碰撞，当前格式可直接解析）

- 保持 `engibot_worlds` 现有 `scene.xml` 约定：`<scene version="1" name="rmuc_2027">`、`<materials>`、`<spawn>`、`<geoms>`；四空格缩进。
- 材质仅 `normal`：`rgba="0.42 0.45 0.49 1.0"`、`friction="1.0"`、`condim="3"`，与 `scenes/test` 的 `normal` 一致；README 已说明摩擦是示例值，非实测。
- **107 个 box，0 个 plane**；每个 `geom` 有唯一 `name`、`type="box"`、`pos`（中心，米）、`quat`（`w x y z`）、`size`（三个半轴，米）、`material="normal"`。不使用 `cylinder`，以保持当前 `world_model` 的 box/plane 解析器可直接加载；没有引入额外仿真依赖。
- 查看器/相机副本在存在 `visual.xml` 时把这 107 个静态代理移入 `collision_group=2`（物理模型仍由 `add_world()` 放 group 0）；正常视觉只画 95 个视觉网格（17 机器人外观 + 78 场地块），按 `V` 切到 Collision 后只画 126 个代理（19 机器人碰撞 + 107 场地），二者互不叠加，代理不会被 CAD 遮盖。
- 107 个 geom 会由现有 `world_model::add_world()` 为 4 个轮碰撞体各建显式接触对（4×107=428 对），仅轮地接触；若接入时关注 pair 数量，可保持碰撞几何不变、在加载器侧按需优化。

## 4. 碰撞模型（独立于视觉，box 近似）

设计依据来自生成后视觉 STL 的顶点、上表面拟合平面、0.5 m 顶面高度栅格和分量包围盒；`build_scene.py` 中所有面高/坡面均带来源说明，`verify_scene.py` 用实际 STL 重新做独立一致性校验。所有碰撞体都位于世界 `world` 静态几何中，不增加 `nq/nv`，物理侧 `nmesh=0`。

- **地面**：2 块沿 X 方向、在 `y=0` 接缝的斜 box，分别覆盖 `x∈[-14,14]`、`y∈[-8.0016,0]` 和 `[0,8.0016]`，顶面严格按拟合双坡；有限场地，**未添加场外边界墙**（源 CAD 边界只有局部装饰风机/框，不声称官方有围栏）。
- **中央高地**：约 `x∈[-3.9,3.9]` 的八边形台面近似为多块 **相对地面 +0.30 m** 的斜 box；外侧矮边 `+0.20 m`；中央装配区近似为 `+0.35 m` / `+0.40 m` 两级 5 cm 台阶；能量机关为 **绕 Z 旋转 45°** 的竖直 box（footprint 3.414×1.101 m，顶 z=3.498 m）；两座对称前哨站（底座 + 柱体，柱顶约 z=1.826 m）；南/北两条接地坡道按实际位置近似（把原 Z 形短坡简化为从地面直接上平台的连续坡，详见局限）。
- **红/蓝公路**：L 形 `+0.20 m` 平台（红色右上象限，蓝色旋转 180° 对应左下）；左端入口坡道使用由源面拟合的平面；内部坡道近似为沿 X 线性上升的坡面；东端挡墙分为下段斜顶与上段 0.92 m 平顶。
- **红/蓝梯高/制高/发射井**：`+0.20 m` 梯形高地的分段铺装（按实际斜边收窄）、`+0.40/+0.60/+0.80 m` 台阶段、外侧 `+0.40 m` 平台、东侧高墙/挡边（顶 z=1.008 m）、发射井方盒（footprint 1.35×1.20 m，顶 z=2.588 m）、发射井裙台和中心连接段；北侧主入口坡使用实际拟合平面。窄的对角线斜边坡、台阶细部与围栏未单独建碰撞。
- **红/蓝资源区**：只建实际有几何的角落窄平台（`x∈[13.1,14]`，`y∈[5.14,7.49]`，相对地面 +0.20 m，蓝方旋转 180°），不把整块 3.3×3.2 m 区域封成实心；环形框体与最外侧背墙按顶 z=1.008 m 建 box。资源区外的地面贴花/标线不参与碰撞。
- **红/蓝基地**：底座用 4 个 box 近似六边形薄台（顶 z=0.20 m），上塔用两级 box 近似（0.60 m 与 1.381 m）；雕塑细节简化为外包络。
- **红/蓝堡垒**：3 层叠 box（顶 0.03/0.07/0.15 m）近似 20° 六面缓坡台，外轮廓略缩以减小假封闭。
- **未建碰撞（视觉保留）**：场地边界装饰风机及风机框（`fan*`）、细栏杆/路缘、部分窄坡与台阶、丝印/科技核心贴花、能量机关内部细节；发射井与能量机关均为静态刚体近似，不含运动副。

## 5. 暂定出生位姿与调整

不是官方规则标注的“出生区”；源 STEP 没有“出生/启动”文字，只是选取了基地前、堡垒与基地底座之间实测净空的铺装地面：

- 默认（红方，`scene.xml` 当前值）：`x=9.70, y=0.00, z=0.00, yaw=π (3.141592654 rad)`，朝向场地中心 -X。
- 蓝方候选：`x=-9.70, y=0.00, z=0.00, yaw=0`，朝向 +X。
- 静态净空验证（对全部 107 个碰撞 box 的保守 XY 投影）：红/蓝出生点到最近碰撞体均为 `1.09 m`（`red_base_plate_west` / `blue_base_plate_west`），减去机器人零姿水平包络 0.406 m 后余量 `0.68 m`；出生点半径 0.45 m 内网格碰撞高度均不超过地面 +0.08 m。
- 四轮对地高度：红方出生 yaw=π 时，四个轮心相对 `dummy_link` 的局部 y 为 ±0.185 m，世界 y 为 ∓0.185 m（左右对称）；对应地面顶面均为 `-0.000999 - 0.026186×0.185 = -0.005843 m`，**四轮对地高度差为 0**，不会产生滚转偏差。`spawn z=0` 时轮胎最低点 z=0，因此轮心线处初始离地约 `5.843 mm`（轮胎碰撞宽 0.025 m，外缘处约 `6.17 mm`）；若需初始贴地可将 `scene.xml` 的 `spawn z` 改为约 `-0.0058`～`-0.0062`，但需同步更新 `verify_scene.py` 的期望并重新核对净空。
- 调整方式：修改 `tools/rmuc_2027/build_scene.py` 顶部 `SPAWN_RED` / `SPAWN_BLUE` 后重跑 `build_scene.py` 与 `verify_scene.py`；或直接改 `scene.xml` 的 `<spawn>`（`verify_scene.py` 会校验默认 `<spawn>` 是否仍为红方候选，需要同步改 verifier 中的期望值）。

## 6. 生成与复查命令（WSL Ubuntu-22.04，用户 k2tok3）

工具环境位于项目构建目录 `/home/k2tok3/myk/27_engibot_k2/build/rmuc_2027_tools/`（不属于源码安装内容）：

- `wheels/cadquery_ocp_novtk-7.9.3.1.1-cp310-cp310-manylinux_2_31_x86_64.whl`（67,561,530 B）
- `wheels/cadquery_ocp_proxy-7.9.3.1.1-py3-none-any.whl`（3,322 B）
- 已用系统 Python 3.10.12 + pip 22.0.2 以 `--no-index --no-deps --only-binary=:all: --target build/rmuc_2027_tools/site` 安装，无 sudo、无全局安装、无源码构建；WSL 直连 PyPI 超时，因此上述两个官方二进制 wheel 先在可访问 PyPI 的宿主机用 pip 下载到同一 `wheels/`，再由 WSL 离线安装，未上传任何数据。脚本启动时自动把 `build/rmuc_2027_tools/site` 插入 `sys.path`。
- 若需在新机器重建工具环境：从 PyPI 官方下载同名/同版本 wheel（仅 `--only-binary=:all:`），再执行 `python3 -B -m pip install --no-index --no-deps --target <repo>/build/rmuc_2027_tools/site <两个whl>`。

生成与复查命令（在 `/home/k2tok3/myk/27_engibot_k2` 下执行）：

```bash
python3 -B simulation/engibot_worlds/tools/rmuc_2027/convert_visual.py \
    --step "/mnt/h/Desktop_data/Engibot/SW/场地/2027/RMUC2027_V1.0.0.stp" \
    --linear-deflection 8.0 --angular-deflection 0.8 --max-faces 180000
python3 -B simulation/engibot_worlds/tools/rmuc_2027/build_scene.py
python3 -B simulation/engibot_worlds/tools/rmuc_2027/verify_scene.py
```

- `convert_visual.py` 只写 `scenes/rmuc_2027/assets/rmuc27_*.stl` 与 `scenes/rmuc_2027/visual.xml`；OCP/XCAF 读取一次，逐 shape 剖分后立即清理；本次实测总耗时 183.8 s，峰值 RSS 约 3485 MB（STEP readfile 约 56.7 s，transfer 约 132.9 s），请勿与其他大内存任务并行。脚本会先删除同目录旧的 `rmuc27_*.stl` 再重建。
- `build_scene.py` 读取 `assets/rmuc27_ground_*.stl` 重新拟合双坡地面并写 `scene.xml`。
- `verify_scene.py` 纯离线静态检查，不编译、不启动 ROS/仿真、不改文件。

## 7. 本次静态验证结果与未验证项

已通过（`verify_scene.py` 输出 `PASS`）：

- `visual.xml` 可解析；78 个 STL 均存在、头/大小/面数一致，单块最大 180000 面（<200000）；18 个 component 完整；总面数 2,454,017，117.02 MiB；12 个材质引用一致。
- `scene.xml` 可解析，107 个唯一命名 box，材质/四元数/正半轴/材质引用均合法；无 plane。
- 地面拟合 `slope=0.026186, ridge_z=-0.000999`；`[ground-evidence]` 输出中线/两端高度 `-0.000999 / ±端 -0.210533 m`、上表面面积 435.41 m²、背面水平面 z=-0.301000 m；两块地面 box 覆盖完整 28×16.0032 m 区域无空洞，顶层平面与地面拟合误差 ≤0.003 m。
- 78 块 STL 的 `[mesh-compile]` 静态核对 `failed=0`：min_faces=2、max_faces=180000、min_verts=4、min_area=0.00517145、max_area=884.648，degenerate_tris=1726、open_chunks=76、nonmanifold_chunks=30，shell_inertia 全部通过（见 3.1）。
- 0.5 m 栅格视觉/碰撞对照：视觉裸露地面 203.50 m²，碰撞地面 211.50 m²；碰撞相对视觉多出的高台面积 1.00 m²（0.2% 场地面积），视觉高台未被碰撞覆盖面积 8.00 m²（1.8% 场地面积），均为简化 box 边界单格误差；最大连通裸露地面视觉 101.75 m²、碰撞 105.75 m²，无大通道被假封闭。
- 29 个特征采样点（地面、中央平台/台阶/坡/前哨、公路平台/入口坡/内坡/挡墙、资源区平台/环、梯高各层、北坡、发射井、堡垒、基地等）碰撞顶面与视觉 STL 顶面均在 tolerance 内（见运行输出）；其中发射井方盒比视觉局部顶面高最多约 1.06 m（因采用包络盒），其余简化误差多数 ≤0.11 m。
- 无重复共面且重叠的顶面（0 对）；红/蓝均通过出生净空检查（最近 1.09 m，0.406 m 包络余量 0.68 m，0.45 m 半径自由）。

未验证/局限：

- 未运行构建、ROS 节点、MuJoCo 编译或任何仿真；斜坡/台阶/坡道上的实际轮地接触、侧翻、摩擦与 1 kHz 性能均未实测。
- `visual.xml` 加载已在 `viewer_model` 实现；但本任务未执行构建、`mj_compile` 或图形启动，89 个 mesh / 3,562,835 面 / 117 MiB 读入与编译耗时、WSLg 显存/帧率、相机第一人称真实画面与缺失视觉资源时的运行时日志均未实测。
- `world_model`/物理侧仍只接受 `box/plane`，不把视觉 mesh 加入物理模型；`scene.xml` 与 `visual.xml` 同时安装由 `engibot_worlds` 的 `install(DIRECTORY scenes ...)` 自动覆盖。
- 场景 extent 与裁剪：MuJoCo `setStat` 会根据包含视觉 mesh 的全部 geom 包围盒跨度计算 `stat.extent`；`rmuc_2027` 含整场视觉后远大于 `flat`/`test`，静态上界估计约 32–45 m，`znear=0.001` 对应约 0.032–0.045 m 近裁剪（仍小于第一人称相机到机身前端的 0.292 m 净空及观察器 2.05 m 距离），默认 `zfar=100×extent` 远大于场地对角线；`mjvScene` 的 `maxgeom=512` 覆盖 221 个模型 geom（正常视觉 95、碰撞模式 126）。以上为静态计算，未运行验证。
- 相机分组与光照：`configure_camera_options()` 启用 `geomgroup[0]`（flat/test 地面）和 `geomgroup[visual_group]`（场地/机器人视觉），关闭 `collision_group`，并启用 `mjVIS_TEXTURE` 与 `mjVIS_STATIC`；后者不可省略——SDK 4.1.0 `mjv_addGeoms()` 在 `mjVIS_STATIC=0` 时会丢弃 `mjCAT_STATIC`，导致 `world` 上的场地视觉和地面全部不显示（此前 `camera.cpp` 清空全部 flags 存在该问题，现已修正）。`mjv_updateScene()` 无条件调用 `mjv_makeLights()` 构建头灯/模型光源，`mjVIS_LIGHT`（默认 0）仅控制光源装饰几何；相机选项下的实际渲染仍未验证。
- 观察器初始自由相机（azimuth=135°、elevation=-24°、distance=2.05 m、lookat 在出生点 x/y 与 z=0.55 m）由 `reset_viewer_camera()` 提供；静态检查确认相机头部 (≈11.024,-1.324,1.384) m 位于所有代理盒外、到机器人中心 (9.70,0,0.50) 的视线不穿过任何代理盒且目标在 45° 视场内；未在真实窗口确认遮挡。
- 视觉为 8 mm/0.8 rad 简化剖分，无纹理/法线平滑；面颜色量化为 12 色；24 个源面缺三角剖分；细小零件/丝印仅保留网格简化形态；`assets/` 117 MiB 未压缩、未提交，是否纳入版本库或改放外部资产目录需管理者决定。
- 碰撞为人工+几何量测的简化近似（非官方碰撞体）：塔/基地/发射井高差、坡道形状与细部围栏存在前述误差；装饰风机、窄斜坡、部分台阶未建碰撞；场地边缘开放，机器人可从有限地面边缘驶出。
