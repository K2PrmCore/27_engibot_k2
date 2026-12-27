# 龙门双轴录波

在工程 `src/Analysis` 下运行。录波只监听，命令行中的实验编号换成本次输出的编号。

```bash
python3 -m gantry.record --sec 60
python3 -m gantry.analyze --run 001
python3 -m gantry.analyze --run 001 --start 5 --end 15
```

## 从这一份开始学

1. 在 `record.py` 找到 `gantry_x_joint`、`gantry_y_joint` 和控制消息中的 `gantry_vx`、`gantry_vy`。先核对原始 CSV 的列名。
2. 看 `analyze.py` 的 `read_data()`。例如 `vx_cmd` 取自 `control.csv` 的 `gantry_vx`，`vx` 取自 `joint_states.csv` 的 `gantry_x_joint_vel`。两者按反馈采样时间对齐。
3. `calculate()` 用 `vx_err = vx_cmd - vx` 表示速度误差。只在 Manager 请求速度模式（2）的帧计算，其他帧留空。Y 轴同理。
4. `plot()` 按行画出模式、位置、两轴速度和误差，写入 `velocity.png`。虚线为请求，实线为反馈。
5. `analyze()` 先数有效配对样本，再算各轴的 RMSE。要加一项峰值统计，在 `if len(valid)` 分支中加入 `self.metric(f"{name}_abs_max", np.max(np.abs(valid)), "u/s")` 即可。

## 读图

几何模型 `geometry/gantry.xacro` 约定 X、Y 分别沿局部 +X、+Y 平移。图中 u 表示一个原始轴坐标单位。当前 `control/joint_interfaces.xacro` 两轴的传动比均为 1，驱动从电机角坐标换算反馈。确认传动标定后才能按实际行程解释数值，不能直接当作米。

分别截取单轴运动和双轴静止的连续片段。对比同一轴、同一请求速度下的误差和另一轴的位移。控制器会限幅，`gantry_mode` 只是模式请求，图中差值包含限幅和延迟的影响。保持模式（1）的目标位置由控制器内部锁存。
