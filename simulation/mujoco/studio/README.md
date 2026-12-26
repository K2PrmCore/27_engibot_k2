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

场景固定为 `robot` 和 `rmuc_2027`。使用手柄时需另行运行手柄采集端。Windows 直接打开 `rmuc_2027.xml` 仍是静态预览。实时入口会自行生成并加载 `rmuc_2027_live.xml`，无需手动打开文件。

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

### 整车初始姿态

整车启动时按 `urdf/control/mujoco_control.xacro` 中的 `arm_stow` 收起六轴机械臂，顺序为 `joint_1` 至 `joint_6`，单位为 rad。首次使能握手期间由 MuJoCo 关节约束保持，接管后由控制器负责。之后失能时机械臂会受重力作用，不自动收回。单臂仿真和零位静态预览保持原样。

### 视图与状态同步

- 默认跟随底盘。`[` 和 `]` 切换相机，`Esc` 回到自由观察，`Tab` 和 `Shift+Tab` 显示侧栏。相机控制不会给车发指令。
- 终端每五秒打印 Windows 收到的仿真时间和底盘位置。超过 0.5 秒没有新仿真时间时停在最后一帧并提示等待。关闭实时窗口或在启动终端按 Ctrl+C 会结束本次联动仿真。
- Windows 负责正向计算、显示和可选的键盘采集。WSL 以仿真时间约 100 Hz 发送原有的 `time,qpos,qvel` 快照，桥接节点按专属话题订阅，通过子进程标准输入传递。Windows 按关节名和坐标地址重排，缓冲 15 ms 做插值，目标每秒提交 60 次状态。窗口实际帧率取决于显卡和场景。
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
