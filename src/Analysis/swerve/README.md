# 底盘录波与分析

在 `src/Analysis` 运行。录波前按 [总说明](../README.md) 加载消息环境。

```bash
python3 -m swerve.record --sec 60 --name 底盘基准 --condition "架空" --changes "默认参数"
python3 -m swerve.analyze --run 001
python3 -m swerve.analyze --run 001 --start 5 --end 15
```

将工况和编号换成实际值。求解器的专用入口见 [DIAGNOSTICS.md](DIAGNOSTICS.md)。

## 读图顺序

1. `inputs.png` 展示手柄、Manager 状态和速度模式请求，未录到输入时省略。
2. `overview.png` 展示模式、车体系 `vx_cmd`、`vy_cmd`、`wz_cmd`、可用的偏航反馈、四轮转向位置、速度、力矩和驱动轮角速度。现有 `chassis_imu_node.cpp` 只提供 `dummy_link` 上的偏航角速度 `gyro_wz`。不把轮速推算值当作独立的车体平移实测速度。
3. `segments.csv` 列出速度模式请求期间的各个连续片段。每类取最长一段的前 1.5 s 画 `*_zoom.png`，足够长时用整段计算 `*_spectrum.png`。工况短于 1 s 时省略频谱。
4. `metrics.csv` 分轮统计速度模式期间的转向角速度、力矩和驱动轮角速度。若首个满足条件的零指令片段至少持续 2 s，统计其中 [0.5, 2.0) s 的 `*_steady_vel_std`，专用于相同筛选口径的比较。

| 编号 | 关节前缀 | 颜色 |
|---|---|---|
| FL | front_left | 蓝 |
| RL | rear_left | 绿 |
| RR | rear_right | 橙 |
| FR | front_right | 红 |

顺序沿用 `swerve_controller.cpp`。工况依据 Manager 请求的 `swerve_mode=2` 和三项速度是否为零确定。零指令为 rest，纯旋转为 rotate，纯平移为 translate，混合为 mixed。零指令不能证明车体静止。旧 CSV 的 `mode` 对应 `swerve_mode`，其指令已经由旧脚本合并到反馈行，无法重新校正指令时间。

## 复查历史案例

```bash
for file in ../../report_2026-12-25_mpc_mhe/data/swerve_rec*.csv
do
    python3 -m swerve.analyze --csv "$file"
done
base=experiments/swerve/imported
python3 compare.py "$base/swerve_rec" "$base/swerve_rec6"
```

在 `swerve_rec6/vs_swerve_rec/comparison.md` 检查以下指标。

| 指标 | 首次录波 | 第六次录波 |
|---|---:|---:|
| 零指令对比窗口反馈帧数 | 188 | 187 |
| FL 转向角速度标准差 (rad/s) | 19.1599 | 0.0362 |
| RL 转向角速度标准差 (rad/s) | 18.8150 | 0.0336 |
| RR 转向角速度标准差 (rad/s) | 18.9344 | 0.0357 |
| FR 转向角速度标准差 (rad/s) | 18.0673 | 0.0333 |

首次录波 10.787～15.395 s 零指令段的四轮主峰在 9.53～10.40 Hz，幅值约 10.35～13.35 rad/s。原图用中位周期直接计算 FFT，本程序先按实测时间插值再加窗，因此峰频可能略有差异。首次录波 FR 的 `FR_steer_eff_abs_max` 为 2.38169 N·m，其他三轮均低于 1.90 N·m。该差异应保留作核查线索，不能据此认定电机限幅或故障原因。
