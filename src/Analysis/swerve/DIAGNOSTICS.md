# 底盘求解器诊断

先辨认数据来源。普通 `swerve.record` 记录指令和反馈。MPC 解龄、求解耗时和 MHE 采用状态来自控制器内部，关节 CSV 无法还原这些量。板上现有 ROS 日志即可分析，不需要启动机器人。

## 读取现有日志

在 `src/Analysis` 执行以下命令，找到与实验时间和进程对应的日志。

```bash
ls -lt ~/.ros/log/ros2_control_node_*.log
grep -l 'DIAG solver:' ~/.ros/log/ros2_control_node_*.log
```

例如板端 12 月 25 日的旧版 MPC 计时和 26 日的 MHE 快照分别来自以下两个会话。文件名只适用于这两次记录。

```bash
python3 -m swerve.analyze_mpc --log ~/.ros/log/ros2_control_node_30855_1798156674747.log
python3 -m swerve.analyze_mhe --log ~/.ros/log/ros2_control_node_20869_1798243398575.log
```

也可以给 `--log` 传入已保存的 `/tmp/robot_launch.log` 或 `/tmp/chassis_launch.log`。默认在 `experiments/swerve/imported/<文件主名>/mpc/` 或 `mhe/` 生成 `REPORT.md`、`metrics.csv` 和 `figures/`。同名输入可用 `--out` 区分。

`--start 5 --end 15` 按首条识别出的带时间戳记录起算，单位 s。两个脚本识别的首条记录可能不同。即便输入同一份日志，比较两者时也要先对齐原时间戳。报告中的时间间隔反映日志打印间隔。

### 如何读 MPC 图

- `DIAG solver` 给出等待时间和求解耗时。现行控制器已去掉这项临时计时。缺失时只展示能看见的事件。
- 解龄 `age_s` 从求解输入的采样时刻算起，包含计算、等待和控制器沿用上一份解的时间。旧版 `DIAG update_mpc` 中没有有效解或代次不匹配时只记事件，避免无效解龄影响统计。
- `waiting` 表示等待有效解，`solve_failed` 表示求解失败。跟踪力矩计算失败、平滑衰减和退回失能分别对应 `tracking_failed`、`rampdown`、`expired`。一次控制更新可能打印多行。告警有节流，不能拿行数除以控制周期数计算超时率。
- 对照 `src/Controller/swerve/swerve_controller/src/swerve_controller.cpp` 中的 `update_mpc`。零指令可以进入 `exact_rest`，有速度请求也不能单凭解龄判定控制器处于 Running。

### 如何读 MHE 图

- `vehicle_observer.cpp` 每 2 s 打印一条 `车辆 MHE` 快照。先看 `enabled`，再看 `valid`（含新鲜度检查）和 `applied`（MPC 求解成功且采用估计）。`age_s=-1` 表示没有估计时间戳，解龄统计跳过该点。状态码 `-1` 可能源于尚未得到结果。
- `identified` 是可辨识参数数目，`parameters` 是诊断中采用的参数数目。仅凭 `valid=1` 无法判断这些参数都得到更新。
- 旧报告的 `tools/bench_mhe.cpp` 输出含 `seq`、`t` 和 `solve_us` 的行，也能作为 `--log` 输入。此时 `valid` 属于独立求解器，`t` 为循环相对时间。打印会抽样，不能还原每一次求解。bench 和 ROS 日志分别分析。
- `[SUB]`、`[MV3]`、`[RST]`、`[INV]`、`[SAVE]`、`[MHE DIAG]` 通常没有统一时间戳。程序只按整个文件统计打印行数，保留这些线索供定位，无法据此判断精确重置次数。

## 已有独立 CSV 时

```bash
python3 -m swerve.analyze_mpc --csv /path/to/mpc.csv
python3 -m swerve.analyze_mhe --csv /path/to/mhe.csv
```

若已另行采集同一实验、同一单调时钟下的诊断量，可将表放入 `experiments/swerve/001/data/`，再把 `--csv 路径` 换成 `--run 001`。此时相对时间从 `experiment.yaml` 中的 `start_ns` 开始。普通录波不写这两张表。

`t_ns` 必填，使用递增整数纳秒。下列示例只给表头。按实际拥有的数据保留列，缺测留空，至少提供一项可绘制的测量。时间单位写在字段名中，图中统一转换为 ms。

```csv
t_ns,solve_us,wait_us,age_s,status,tracking_timeout_s,solution_timeout_s,event
```

`status` 是原求解器返回码。可选的 `event` 编码见 `analyze_mpc.py` 文件开头的 `EVENTS`。两项时限按当次运行配置逐行提供，缺少时不画阈值，避免用当前配置解释历史数据。

```csv
t_ns,enabled,solve_us,samples,status,valid,age_s,applied,identified,parameters,rms
```

布尔量用 0 和 1。`samples` 为窗口样本数，`rms` 对应模型的 `measurement_rms`，涉及角度和角速度等不同量，不能作为单一关节的速度误差。记录时注明 `valid` 来自求解器还是控制器快照。
