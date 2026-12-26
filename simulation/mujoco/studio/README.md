# K2 赛场视图

## WSL 仿真和 Windows 实时渲染

从本机 WSL 的工作树根目录执行。使用当前工作树已经安装的 ROS 2 Humble 包和 Windows Python 3.14。启动脚本从源码读取启动配置，无需重新编译。先关闭同一 ROS 域内的其他整车仿真。

```bash
# 加载底盘、机械臂、云台、Manager 和手柄接收端
bash simulation/mujoco/studio/live.sh operator:=true

# 只启动仿真和视图，不接操作输入
bash simulation/mujoco/studio/live.sh
```

场景固定为 `robot` 和 `rmuc_2027`。沿用现有输入方式，手柄采集端需另行运行。Windows 直接打开 `rmuc_2027.xml` 仍是静态预览。实时入口会自行生成并加载 `rmuc_2027_live.xml`，无需手动打开文件。

- 默认跟随底盘。`[` 和 `]` 切换相机，`Esc` 回到自由观察，`Tab` 和 `Shift+Tab` 显示侧栏。相机控制不会给车发指令。
- 终端每五秒打印 Windows 收到的仿真时间和底盘位置。超过 0.5 秒没有新仿真时间时停在最后一帧并提示等待。关闭实时窗口或在启动终端按 Ctrl+C 会结束本次联动仿真。
- Windows 端只做正向计算和显示。WSL 以仿真时间约 100 Hz 发送原有的 `time,qpos,qvel` 快照，桥接节点按专属话题订阅，通过子进程标准输入传递。Windows 按关节名和坐标地址重排，缓冲 15 ms 做插值，目标每秒提交 60 次状态。窗口实际帧率取决于显卡和场景。
- 保留原有赛场灯光。出生点聚光灯固定在地面坐标系，车辆驶离后会进入不同光区。

本机已将官方预编译包放在 `build/studio/win-packages`，不修改系统 Python。清理 `build/` 或更换工作树后，可用下面的命令恢复并运行无窗口测试。

```bash
python.exe -B -m pip install --only-binary=:all: --no-compile --target build/studio/win-packages mujoco==4.1.0 mujoco-studio==4.1.0
python.exe -B simulation/mujoco/studio/test_stream.py -v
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
