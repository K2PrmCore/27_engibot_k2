# K2 赛场视图

## WSL 仿真和 Windows 实时渲染

从本机 WSL 的工作树根目录执行。使用当前工作树已经安装的 ROS 2 Humble 包和 Windows Python 3.14。启动脚本直接读取 Studio 源码，物理后端和整车 Xacro 从安装目录加载。更新轮胎和折臂配置后需要先编译一次。先关闭同一 ROS 域内的其他整车仿真。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --packages-select engibot_mujoco

# 用 Windows Studio 窗口的键盘驾驶
bash simulation/mujoco/studio/live.sh keyboard:=true

# 以下是另外两种启动方式，每次选一种
# 加载底盘、机械臂、云台、Manager 和手柄接收端
bash simulation/mujoco/studio/live.sh operator:=true

# 只启动仿真和视图，不接操作输入
bash simulation/mujoco/studio/live.sh
```

实时窗口使用 `robot` 和 `rmuc_2027`。使用手柄时需另行运行手柄采集端。Windows 直接打开 `rmuc_2027.xml` 仍是静态预览。实时入口会自行生成并加载 `rmuc_2027_live.xml`，无需手动打开文件。

### 键盘驾驶

点一下 Studio 画面，等底部状态条显示 `Keyboard ONLINE`，松开所有按键，单按一次 `E`。看到绿色的 `Manager ARMED` 即可驾驶。出生点正前方不远有堡垒，第一次试车建议短按。

键盘控制适用于所有视角。`Esc`、`[` 和 `]` 切换相机时保持驾驶状态。自由视角下用鼠标调整镜头，WASD 留给底盘。驾驶期间只在 Studio 窗口暂停输入法组词，进入文本编辑或切走时恢复。

| 底部状态条 | 含义 |
| --- | --- |
| `Keyboard ONLINE` / `OFFLINE` | WSL 是否收到有效键盘输入。离线时右侧提示失焦、菜单或编辑框占用、修饰键、延迟或断流等原因 |
| `Manager ARMED` / `DISARMED` | Manager 回报的键盘接管状态。按下 E 后需等 Manager 确认 |
| `Manager UNKNOWN` | 暂无有效的 Manager 回报或仿真快照已中断 |

| 按键 | 操作 |
| --- | --- |
| `E` | 回中后使能 |
| `W` / `S`、`A` / `D` | 车体前后、左右平移，默认 0.9 m/s，斜向等速 |
| `J` / `L` | 左转、右转，默认 1.0 rad/s |
| 按住 `Shift` | 平移提高到 1.8 m/s，转向提高到 1.6 rad/s |
| `1` / `4` | 切换底盘 / 机械臂场景，切换时先松开方向键 |
| `Y` | 在机械臂场景循环切换保持、重力补偿、关节跟随。跟随需要外部主臂数据 |
| `X` 或空格 | 整车失能。只想停车并保持机械臂时松开方向键即可 |

键盘默认关闭。`keyboard:=true` 自动启动 Manager，关闭手柄与 ET08 接收端。桥接节点把按键转换为现有手柄协议的 `InputState`，沿用 `/input/gamepad/raw`、Manager 仲裁及控制器限幅。表中速度是当前 Manager 默认配置下的指令值。此模式仅使用本机 ROS 域 87，可在启动前指定 `K2_SIM_DOMAIN_ID`。

窗口失焦、打开菜单、编辑文字、按住 Ctrl / Alt / Win 或输入超时 150 ms 会撤销键盘控制。恢复后松开方向键，重新按 `E`。Manager 回报超过 200 ms 未更新时，状态条显示 `UNKNOWN`。

### 驾驶记录、分析和回放

沿用 `bash simulation/mujoco/studio/live.sh keyboard:=true`。所有 Studio 实时场次默认从第一张整车快照开始录制。关闭窗口或在 WSL 按 Ctrl+C，等终端显示「驾驶记录已保存」。每次运行一份，仿真时间回退另起一份。只想驾驶时在原命令末尾加 `record:=false`，同时关闭记录和额外物理遥测。

从仓库根目录运行，默认读取最近一次已完成的记录。

```bash
bash simulation/mujoco/studio/drive.sh analyze
bash simulation/mujoco/studio/drive.sh analyze --csv
bash simulation/mujoco/studio/drive.sh replay
bash simulation/mujoco/studio/drive.sh list

# 可选，指定 list 中的文件名，从第 10 秒开始半速回放
bash simulation/mujoco/studio/drive.sh replay 文件名.sqlite3 --start 10 --speed 0.5
```

- `analyze` 用 WSL Python 标准库读取 SQLite，输出里程、起终点、速度峰值、加速度、实时率、使能时长、跟踪误差和记录质量。加 `--csv` 在同一个记录目录生成逐帧明细。也可把文件名放在 `analyze` 后、`--csv` 前。
- `replay` 使用 Windows Studio 读取录制的位姿和速度，显示按键和进度，不启动控制器或发布 ROS 指令。空格暂停或继续，Home 从头播放，左右键跳转 5 秒，上下键调节到 0.25 至 4 倍速。也可拖动底部进度条。可自由切换相机。回放复用当前工作树的 K2 和赛场视觉资源，按关节名校验布局，场次不保存视频或整套 STL。
- 文件在 `simulation/mujoco/recordings/`，由 Git 忽略。正常结束后扩展名为 `.sqlite3`，录制中为 `.partial`。异常中断时可指定遗留的 `.partial` 文件尝试读取已提交的部分。不要同时分析正在写入的文件。历史记录保留在本机，不自动删除。

#### 数据和时间基准

| SQLite 表 | 记录内容 |
| --- | --- |
| `frames` | 底盘自由关节、15 个电机关节和可选四个被动悬挂关节的 `time,qpos,qvel` 快照 |
| `keyboard` | Studio 驾驶按键变化、失焦、超时等离线原因，仅键盘模式有数据 |
| `manager` | Manager 状态变化，含使能、场景和模式 |
| `commands` | 收到的约 50 Hz `/robot/control` 指令，含底盘目标速度、机械臂与云台指令、来源、代次和序号 |
| `physics` | 扩展后端提供的控制周期、轮胎载荷和滑移、接触、各关节施加力矩、转向目标 |
| `metadata` | JSON 编码的版本、场地、开始时间、快照布局、可选物理列名、碰撞体名称表和丢弃数 |

快照和物理帧的 `t` 是仿真秒，二进制列按小端 float64 保存。其余事件的 `t` 为最近收到的仿真时间。`wall` 是从桥接记录器启动起的单调时钟秒数。按键、Manager 和控制指令按接收先后与快照对齐，物理数据按相同仿真时间匹配。速度跟踪误差在车体系计算，只用收到后 200 ms 内的有效速度指令，排除已知失能时段。平面加速度由世界系速度差分估计。相邻快照超过 100 ms 时不跨段累积里程，回放在间隙中停留于上一帧。

扩展遥测需更新一次 `engibot_mujoco`，旧版仍可录制、分析和回放基础数据。CSV 中角度用 rad，角速度用 rad/s，力矩用 N·m。转向目标为限幅后的 MIT 位置指令，失能时记当前角度。接触量取快照前最后一个物理子步的解，位姿为步进后状态。地面对轮胎的法线与竖直向上夹角不超过 45° 时记作支撑。各轮滑移为接触点切向速度大小按法向力的加权平均，离地记 0，需结合载荷判断。其余有载接触含自碰和轮胎撞墙。`collision_steps` 为采样区间内存在非支撑接触力的物理步数，一次接触可持续多步。`collision_peak_n` 是区间内最大单点法向力。`period_avg_ms` 和 `period_max_ms` 统计区间内控制器传入的周期。

整车默认 `ccd_tolerance=1e-8`，可在启动时加 `ccd_tolerance:=1e-6` 临时恢复旧值。新遥测记录模型实际容差。每个采样区间保留非支撑接触中法向力最大的一点，`collision_peak_time` 为该物理步结束的仿真秒数。CSV 中 `collision_geom_a/b` 是模型编号，`collision_name_a/b` 是名称。无此接触时编号为 −1，名称留空。世界系单位法线 `collision_normal_x/y/z` 按 A 到 B 排列，场地接触统一把场地放在 A，机器人自碰沿用 MuJoCo 顺序。每个子步累计场地对轮胎有向下法向力的接触点数，写入 `downward_wheel_contacts`。遇到斜壁或顶面也可能计数，需结合碰撞对象判断。

控制线程不写盘。WSL 桥接节点使用 2048 条有界队列，写线程约每秒提交一次，队列满时丢弃新记录并计数。摘要中的「队列丢弃」仅指写入队列，快照间隔还会受 ROS 收包和调度影响。Windows 加载场景或暂时跟不上时只跳过发送给窗口的显示帧，录制继续。退出时终端单独报告跳过的显示帧数。

#### 横移复测

命令见 [仿真命令速查](../../README.md#自动复测横移偏航)。`ridge:=true` 在本机域 92 启用键盘桥接和录制，自动输入替代 Windows 窗口。等待 4 s 和 Manager 就绪后使能，回中 0.4 s，按 S+A 0.55 s、A 0.95 s，回中 0.6 s，再按 D 3.1 s，回中 0.8 s 后按 X。斜向起步用于避开四个舵轮朝前时纯横移起步可能发生的振荡。D 段要求赛场世界坐标 y 从小于 −0.4 m 到大于 0.4 m。平地出生朝向相反，判定方向也反转。

`drive.sh --ridge analyze` 按记录中的 D 按下和松开时刻单独统计，接触按采样区间结束时间归属，失能后接触不计入 D 段。旧后端缺少碰撞体名称和法线时仍能比较非支撑接触步数。平地回放使用同一套整车模型和水平地面。

### 转向负载与控制频率

整车启动和 Studio 实时入口均接受下列参数。操作示例见[仿真命令速查](../../README.md#对照转向负载与控制频率)。

| 参数 | 默认值 | 用法 |
| --- | --- | --- |
| `control_rate_hz` | `1000` | 可选 `125`，调整整车 controller_manager 的更新率，包含机械臂和云台。MuJoCo 仍以 1 ms 步进，每个物理步重新算 MIT 力矩 |
| `mhe` | `false` | `true` 加载实机共用的 `swerve_controller/config/mhe.yaml`。是否实际应用估计看使能期间日志的 `applied=1` |
| `mhe_correction` | `full` | `mhe:=true` 时可选 `no_steer_omega` 跳过转向角速度修正、`no_steer_angle` 跳过转向角修正、`parameters_only` 仅使用可辨识参数。修正方式随录制保存，控制器日志的 `applied_count` 累计成功采用修正的有效 MPC 解数 |
| `steer_load_nm` | `0` | 一个数作用于四轮，或按左前、左后、右后、右前传四个数，例如 `steer_load_nm:=0.017,0,-0.010,0.020` |

转向负载是沿各舵轴的恒定外力矩。仿真在电机限幅后计算 `外加合力矩 = 电机力矩 − steer_load_nm`，再由 MuJoCo 处理关节摩擦和轮地接触。负载不随转速换向，电机失能时仍存在。`0.017` 用于检验 MPC 的同号固定补偿，尚无逐轮实测依据。控制器反馈、MHE 和录制的 `*_effort` 都保留电机力矩，不含外部负载。

启动频率和 MHE 开关进入新录制的 metadata。新后端从物理遥测发送各轮 `*_steer_load_nm`，记录器将首帧的四个负载值写入 metadata，CSV 也保留四列。老记录缺少的参数不作推断。若指定非零负载并开启录制，收到旧格式遥测时桥接程序会提示重新编译。

自动复测摘要取按 D 后 [1.0, 2.8) s 的样本。方向偏差按 `atan2(平均 vx, −平均 vy)` 计算，正值偏向车头。实际舵角相对 −90° 的误差按 π 取余，允许轮速反向。遥测的 `*_target_rad` 是 MIT 电机短时位置参考，不能直接当作运动学目标。

快照在完整控制周期后发布。1000 Hz 控制时通常间隔 10～11 ms，125 Hz 时约 16 ms，相应长帧判据为超过 15 或 24 ms。125 Hz 时仿真 IMU 的发布频率也受控制周期限制。实机的 CAN 时延和传感器特性尚未复现。

### 气弹簧悬挂

整车默认 `suspension:=rigid`。键盘、手柄及自动复测均可加 `suspension:=gas`，命令见[仿真命令速查](../../README.md#切换气弹簧悬挂)。首次使用和更新后端时先编译。回放根据记录布局选择 `rmuc_2027_live.xml` 或 `rmuc_2027_live_gas.xml`。车轮跟随悬挂运动，转向节仍用 R2 的合并网格，内部连杆和气弹簧没有单独动画。

仿真在展开整车 Xacro 后，给每个转向节和车轮之间加一个被动滑动关节。转向电机和驱动电机接口不变。按 1017 总装四连杆的装配工作点线性化，轮心在转向节局部坐标系内运动。前轮每上移 1 mm，沿 X 约移动 −0.0833 mm，后轮反向。每轮两支气弹簧，每支约压缩 0.3639 mm。

以装配位置为零，沿关节轴的位移记为 `q`，向上压缩为正，单位 m。轴向单位向量的 Z 分量为 `axis_z`，单支气弹簧压缩量为 `ratio × q`，其中 `ratio = 0.36386281 × axis_z`。MuJoCo 使用被动弹簧和阻尼，沿轴预载为 `2 × ratio × preload_n`，刚度、阻尼分别为单支参数乘 `2 × ratio²`。伸展时仍有预载。限位为软约束。

[参数文件](../urdf/config/suspension.yaml)中的单支预载按四轮均载减去轮子和随动件自重估算。随动件质量按 0920 分件体积估算，从转向节扣除相应质量和惯量。竖直行程 −6.5 至 +10 mm、单支刚度 15 N/mm 和阻尼 750 N·s/m 均为试验初值，尚无实车标定。这个近似适合比较工作点附近的轮载变化，不覆盖全行程气压曲线、连杆干涉及压缩与回弹阻尼差异。

分析摘要显示全程及复测 D 段的 `q` 范围，单位 mm。CSV 的 `*_suspension_joint_m` 和 `*_suspension_joint_m_s` 分别为沿轴位移和速度。检查离地时同时看对应轮的 `*_normal_n`。快照可能漏掉短于一帧的峰值。

### 整车初始姿态

整车启动时按 `urdf/control/mujoco_control.xacro` 中的 `arm_stow` 收起六轴机械臂，顺序为 `joint_1` 至 `joint_6`，单位为 rad。首次使能握手期间由 MuJoCo 关节约束保持，接管后由控制器负责。之后失能时机械臂会受重力作用，不自动收回。单臂仿真和零位静态预览保持原样。

### 视图与状态同步

- 默认跟随底盘。`[` 和 `]` 切换相机，`Esc` 回到自由观察，`Tab` 和 `Shift+Tab` 显示侧栏。相机控制不会给车发指令。
- 终端每五秒打印 Windows 收到的仿真时间和底盘位置。超过 0.5 秒没有新仿真时间时停在最后一帧并提示等待。关闭实时窗口或在启动终端按 Ctrl+C 会结束本次联动仿真。
- Windows 负责正向计算、显示和可选的键盘采集。WSL 发送 `time,qpos,qvel` 快照，桥接节点按专属话题订阅，通过子进程标准输入传递。Windows 按关节名和坐标地址重排，缓冲 15 ms 做插值，目标每秒提交 60 次状态。窗口实际帧率取决于显卡和场景。
- 保留原有赛场灯光。出生点聚光灯固定在地面坐标系，车辆驶离后会进入不同光区。

本机已将官方预编译包放在 `build/studio/win-packages`，不修改系统 Python。清理 `build/` 或更换工作树后，可用下面的命令恢复并运行无窗口测试。

```bash
python.exe -B -m pip install --only-binary=:all: --no-compile --target build/studio/win-packages mujoco==4.1.0 mujoco-studio==4.1.0
python.exe -B simulation/mujoco/studio/test_stream.py -v
python3 -B simulation/mujoco/studio/test_keyboard.py -v
```

Windows 端使用 [Studio 非阻塞接口](https://mujoco.readthedocs.io/en/stable/studio/native_viewers.html#non-blocking-mode)。本机 4.1.0 Python 版的默认输出路径报 `Target not found`，因此选用 `opengl_headless` 让显卡渲染到缓冲区，再由原生窗口显示。没有启用 WSL 的软件渲染兼容参数。

## WSL 静态灯光预览

在本机 Ubuntu-22.04 的仓库根目录执行。沿用当前工作树已安装的 ROS 2 Humble、整车描述和 2027 赛场。脚本默认使用 `~/myk/mujoco/mujoco-4.1.0` 下的官方工具。

```bash
# 打开 Studio，查看静态模型
bash simulation/mujoco/studio/preview.sh

# 关闭 Studio 后，可单独生成三张 1440 × 810 的 Filament 图片
bash simulation/mujoco/studio/preview.sh render
```

输出在 `build/studio/`。相机 `k2`、`front`、`arena` 分别对应车后斜视、车前斜视和全场，图片与相机同名。生成的 `rmuc_2027.xml` 引用当前工作树的安装资源及同目录的 STL 分块，不能单独复制到别处。

### 静态预览范围

- `export_preview.py` 读取已安装的整车 Xacro、`scene.xml` 出生点和 `visual.xml` 网格。用固定的零位连杆树展示 K2，轮胎接地高度沿用 `src/robot_model.cpp` 的计算方法。这里没有运动关节、碰撞代理、控制器或 ROS 状态订阅。驾驶仍用原来的 Viewer。
- `preview.xml` 是场景模板。全场使用环境光和顶光，中场及两侧基地有独立照明，出生点另加暖色主光和冷色轮廓光。材质与光强是为了看清结构选的初值，未按实物标定。调整模板后重跑命令即可。
- 参考 [MuJoCo 4.1.0 渲染文档](https://mujoco.readthedocs.io/en/4.1.0/programming/rendering.html) 中的物理材质、环境光和阴影配置。

### WSL 软件渲染兼容性

WSLg 的 D3D12 驱动运行官方示例时也会报 `GLXBadFBConfig`。脚本仅为子进程设置 `LIBGL_ALWAYS_SOFTWARE=1` 和 `MESA_GL_VERSION_OVERRIDE=4.6`，使用 llvmpipe。单独强制显卡路径报告 4.6 曾导致渲染进程崩溃，不要把覆盖参数写入全局环境。

本机 WSL 共 7.7 GiB 内存。完整赛场在 Studio 窗口打开后实测占用约 6.7 GiB，离线单图约 4 GiB。请分开运行 Studio、离线出图和原版 Viewer。用软件渲染评估材质和灯光时，帧率不能代表显卡的实时性能。
