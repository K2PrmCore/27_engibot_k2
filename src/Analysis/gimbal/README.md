# 云台偏航录波

在 `src/Analysis` 下运行，编号换成本次录波编号。

```bash
python3 -m gimbal.record --sec 60
python3 -m gimbal.analyze --run 001
python3 -m gimbal.analyze --run 001 --start 5 --end 15
```

`gimbal_yaw_joint` 绕局部 +Z 轴旋转。位置、角速度和力矩分别使用 rad、rad/s 和 N·m。先确认启动的机构包含云台，底盘、龙门和发射机构的联合配置没有这个关节。

- 在 `velocity.png` 中对照模式请求、原始偏航角、角速度、速度误差和力矩。遇到角度回绕，结合速度曲线判断实际运动。
- `gimbal_mode=2` 时比较 Manager 请求 `gimbal_yaw_rate` 与反馈 `gimbal_yaw_joint_vel`，按请求减反馈计算 `yaw_rate_rmse`。控制器内部的速度限幅也会影响这一差值。
- `gimbal_mode=1` 时查看 `hold_yaw_rate` 的统计值。选取保持请求稳定后的连续窗口，避免把切换时的减速计入稳态抖动。内部锁存角和实际运行状态无法由模式请求直接得出。
