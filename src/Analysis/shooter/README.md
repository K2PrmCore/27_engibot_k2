# 发射机构反馈录波

在 `src/Analysis` 下运行，编号换成本次录波编号。

```bash
python3 -m shooter.record --sec 60
python3 -m shooter.analyze --run 001
python3 -m shooter.analyze --run 001 --start 5 --end 15
```

`head.png` 展示模式请求、俯仰和偏航位置、角速度及力矩。两轴顺序为 pitch、yaw，对应局部 +Y、+Z 方向，图中使用关节坐标系反馈。位置、角速度和力矩单位为 rad、rad/s、N·m。

- 保持请求（1）下观察角度是否稳定。内部锁存的目标角无法从此处还原。
- 速度请求（2）下计算 `shooter_pitch_rate`、`shooter_yaw_rate` 分别减去对应实测角速度的 RMSE。控制器内的速度和位置限幅会影响差值。
- 重力补偿请求（3）下单独统计两轴力矩。对比时按相同姿态、相同负载截取连续时间段，记录是否对接。

`feedback.png` 按左摩擦轮、右摩擦轮、拨弹盘的顺序显示角速度，并附 `shooter_fire_mode` 请求。各轴有效样本数只表示收到了有限数值。离线期间可能仍有缓存值，仅凭这些数据不能判断设备在线状态或是否实际执行了请求。
