# 板端录波与分析

第一次使用，建议先用旧底盘数据跑一次分析，再读 [龙门示例](gantry/README.md)。录波和绘图都在 RDK_X5 上运行。分析只读文件，录波只订阅话题。目录内的 `COLCON_IGNORE` 让 colcon 跳过这里的脚本和实验数据。

## 1. 先画出一张图

无需接车或启动 ROS。在 RDK_X5 上执行以下命令。

```bash
cd /home/sunrise/k2/27_engibot_k2/src/Analysis
data=../../report_2026-12-25_mpc_mhe/data
python3 -m swerve.analyze --csv "$data/swerve_rec.csv"
```

打开 `experiments/swerve/imported/swerve_rec/REPORT.md`。先看 `overview.png` 中的模式与转向角速度，再看 `rest_zoom.png` 与 `rest_spectrum.png`。如果只关心 12.4～13.4 s，给命令加上 `--start 12.4 --end 13.4`。局部结果单独放进 `window_12.4_13.4/`。

## 2. 录一组自己的数据

在已具备话题的环境中操作。新终端只需加载 ROS 2 Humble 和本工程的消息包。

```bash
cd /home/sunrise/k2/27_engibot_k2
source /opt/ros/humble/setup.bash
source install/engibot_interfaces/share/engibot_interfaces/local_setup.bash
cd src/Analysis
python3 -m gantry.record --sec 60 --name 双轴基准 --condition "空载" --changes "默认参数"
```

记下终端打印的编号。录波默认 60 s，可用 Ctrl+C 提前结束。程序会列出各 CSV 的行数，先检查关节和控制指令有没有收到。没有反馈时，检查当前启动配置包含的机构和 ROS 环境。录波程序不会替你启动控制器。

### 入口一览

下表以各机构自己的 001 号实验为例。录波与分析分开运行，避免板上绘图与求解器争用算力。

| 机构 | 录波 | 分析 |
|---|---|---|
| [龙门](gantry/README.md) | `python3 -m gantry.record --sec 60` | `python3 -m gantry.analyze --run 001` |
| [底盘](swerve/README.md) | `python3 -m swerve.record --sec 60` | `python3 -m swerve.analyze --run 001` |
| [机械臂](arm/README.md) | `python3 -m arm.record --sec 60` | `python3 -m arm.analyze --run 001` |
| [云台](gimbal/README.md) | `python3 -m gimbal.record --sec 60` | `python3 -m gimbal.analyze --run 001` |
| [发射机构](shooter/README.md) | `python3 -m shooter.record --sec 60` | `python3 -m shooter.analyze --run 001` |

底盘的 [MPC 和 MHE](swerve/DIAGNOSTICS.md) 另有日志与独立 CSV 入口。普通关节录波不包含求解器内部量。

## 3. 找到原始数据和分析结果

```text
experiments/gantry/001/
├── experiment.yaml     实验说明、板端日期、Git 版本、时长和各表行数
├── config/             录制时控制器源码中的 YAML 快照
├── data/               每个话题一份 CSV，首条消息到达时写表头
├── figures/            机构图，以及有输入数据时的 inputs.png
├── metrics.csv         每行一个指标，列为 metric、value、unit
└── REPORT.md           自动生成的图和指标表
```

每个机构独立编号。实验目录留在板端，Git 忽略整棵 `experiments/`。源码参数可能与实车加载的安装版或运行覆盖不同，使用 `--changes` 说明差异。手写结论放在实验目录的 `NOTES.md`，避免重算时被覆盖。读取同名外部文件、保留不同算法版本的结果时，使用 `--out 目录` 指定不同目录。

- `joint_states.csv` 依据消息中的关节名匹配，采用原关节名加 `_pos`、`_vel`、`_eff`。关节缺失或数组为空时留空。
- `control.csv` 记录 `manager_session`、授权代次 `gen`、消息序号 `seq`、`source` 和机构自己的请求。
- `manager_status.csv` 与 `gamepad.csv` 保留 Manager 状态和原始手柄输入。需要确认短按事件时查原始表，`inputs.png` 的时间轴已经对齐到关节反馈。
- 底盘另有 `imu.csv`，机械臂另有 `leader.csv`。没有收到消息的文件可能为空。

## 4. 比较两次实验

用相同工况、相同时间窗规则各分析一次。以下命令既可比较两个编号目录，也可比较两个窗口目录。

```bash
python3 compare.py experiments/gantry/001 experiments/gantry/002
```

结果写到后一次实验的 `vs_001/comparison.md` 与 `comparison.csv`。只对照名称、单位相同的指标。未配对的指标列在表后。样本数、动作幅度和负载不同会影响比较，见 [分析方法](ANALYSIS_METHOD.md)。

## 5. 照着龙门增加一个机构

假设已经有一个名为 `lift` 的机构，关节和控制字段以真实的 xacro、控制器配置和 `ControlCommand.msg` 为准。

1. 在 `src/Analysis` 下复制 `gantry/` 为 `lift/`，只保留 `record.py`、`analyze.py`、`README.md`。两个类分别改名为 `LiftRecorder` 和 `LiftAnalysis`，同步修改 `main()`，两处 `mechanism` 都填 `"lift"`。
2. 在 `record.py` 的 `joints` 按控制器顺序写关节名。`read_control(msg)` 返回一个字段字典，键即 CSV 表头。若需要额外话题，参考 `arm/record.py` 的 `configure()`，先调用 `super().configure()` 保留公共订阅。
3. 在 `analyze.py` 的 `read_data()` 集中映射变量。默认从关节表读取，控制指令用 `self.signal("字段", "control")`。删除不适用的轴，补上自己的物理量。
4. 在 `calculate()` 写公式和适用的模式。先确定参考值和反馈位于同一坐标系、单位相同，模式无效时用 `np.nan`。
5. 在 `plot()` 用 `fig, ax = self.subplots(n)` 建图，一张子图也写 `ax[0]`。使用 Matplotlib 的 `plot`、`step`、`set_ylabel`，最后 `self.save(fig, "velocity.png")`。
6. 在 `analyze()` 用 `self.metric(名称, 数值, 单位)` 写单个指标，或用 `self.summarize(名称, 数组, 单位)` 输出有效样本数、均值、标准差、RMS、绝对值 P99 和绝对值最大值。用 `self.note(说明)` 写入判读条件。
7. 在机构 README 中写清正方向、单位、工况和有效性。用 `python3 -m lift.record --help` 和 `python3 -m lift.analyze --help` 核对入口，再用已知数据检查符号、量纲和时间对齐。

例如给龙门增加一张 X 轴绝对误差图，在 `calculate()` 中加入

```python
self.vx_abs_err = np.abs(self.vx_err)
```

在 `plot()` 中使用同一个变量

```python
fig, ax = self.subplots(1)
ax[0].plot(self.time, self.vx_abs_err, label="|vx_err|")
ax[0].set_ylabel("Absolute error [u/s]")
self.save(fig, "vx_abs_err.png")
```

在 `analyze()` 中用 `self.summarize("vx_abs_err", self.vx_abs_err, "u/s")` 记录数值。这样整条路径只需改机构文件。

## 6. 公共代码与离线自检

`engibot_analysis_base/` 中的 `recorder.py` 管订阅和落盘，`analysis.py` 管时间对齐和报告，`plotting.py` 管样式，`metrics.py` 管数值计算。普通分析只需 Python 3、NumPy、Matplotlib、PyYAML。录波及消息测试还需加载第 2 节的 ROS 环境。

```bash
python3 -m compileall -q -x experiments .
python3 -m unittest discover -s tests -v
```

测试用临时目录和内存消息，不创建 ROS 节点。绘图使用 Agg 后端，不要求桌面环境。修改分析脚本后可以直接运行，无需重新构建控制器。
