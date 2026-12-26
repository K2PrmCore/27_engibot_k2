# 27_engibot_k2 底盘联调问题报告（2026-12-25）

> 对象：RDK X5 板端 `~/k2/27_engibot_k2`（RO2 Humble + ROS 2 Control + acados v0.6.0）
> 范围：底盘 bringup 启动 → 手柄使能 → MPC 转向震荡根治 → 车辆 MHE 排查
> 目录约定：本报告位于仓库根 `report_2026-12-25_mpc_mhe/`（与 `src/` 同级），图在 `figures/`，原始数据在 `data/`，脚本在 `tools/`。

---

## 0. 结论速览

| # | 现象 | 根因 | 处理 | 状态 |
|---|---|---|---|---|
| 1 | `swerve_controller` 加载失败：`libengibot_interfaces__rosidl_typesupport_cpp.so: cannot open shared object file`，但文件存在、`LD_LIBRARY_PATH` 也有 | `ros2_control_node` 带 file capability `cap_sys_nice=ep`，exec 时置 `AT_SECURE=1`，glibc 强制忽略 `LD_LIBRARY_PATH` | 把 `install/*/lib` 与 acados lib 写入 `/etc/ld.so.conf.d/engibot.conf`，`ldconfig` 刷新缓存 | ✅ 已解决（系统级持久化） |
| 2 | 手柄按 A 无反应；日志刷「模式 2 准备未就绪，暂缓使能」 | `chassis_imu_node` 要等 `/joint_states` 里的 `gimbal_yaw_joint` 才发 `/chassis/imu`；纯底盘 URDF 无此关节 → IMU 永不出数 → `imu_fresh=false` | `chassis_imu` 新增参数 `gimbal_yaw_joint`，底盘 bringup 传 `""` 跳过云台扣除；`start_chassis.sh stop` 补杀残留进程 | ✅ 已解决（IMU 稳定 100 Hz） |
| 3 | 使能瞬间成功后立刻退回 Disabled（日志 `DIAG update_mpc 失败 … age=12~16 ms`） | 控制环 250 Hz（4 ms）但单次 MPC 求解 4~6 ms，隔拍读到过期解（`age > solution_timeout_s = prediction_dt = 10 ms`） | 控制环改 125 Hz；solver 线程改 0.5 ms 轮询即时唤醒（wait 3.9 ms → 0.5 ms）；后续用「放宽解超时契约」根治 | ✅ 已解决 |
| 4 | **零指令静止时转向轮 ~10 Hz 抖动；右摇杆旋转时也抖（极限环）** | 两层：① 控制契约过严——解过期 10 ms 即 `Disabled`，零指令仍用饱和力矩追 0° 转向角 → 继电器式 bang-bang；② 模型参数失真——规划按转向力矩 5 N·m、惯量 `Js=0.02`，实测饱和 ≈1.89 N·m、有效惯量 ≈8.9e-4（大 22 倍） | 对齐旧版 `27_engibot_temp` 契约：解超时 25/120 ms + 100 ms 降扭斜坡 + 沿用上份有效解；零指令 `exact_rest` 走 MIT 位置保持；转向轴改电机侧 MIT；实测参数覆盖并固化默认（1.8 N·m / Js=9e-4 / b=0.006 / τc=0.13 / τ0=0.017） | ✅ 已解决（静止/旋转/平移均丝滑，日志 0 告警） |
| 5 | **车辆 MHE 一直 `valid=0`**（`got=0 e.valid=0`，且 `samples=2` 永远不涨） | 不是判据问题：X5 上单次 MHE 求解需 **~127 ms**（只 2 次 SQP 迭代，NX=50、NU=30、20 区间 NLP）。worker 每解一次 127 ms，期间 16 ms 一条的新样本只留在 pending 槽被覆盖 → 被消费样本间隔 `dt≈0.128 s` > `max_gap_s=0.1 s` → 每个样本都触发窗口重置，history 永远是 2 条、永不填满 21 帧窗口；重置分支还会把 `output.valid` 清 0 | 暂关：`mhe.yaml` `enabled: false`（控制器日志 `车辆 MHE enabled=0`，底盘控制不依赖 MHE） | ⚠️ 已定性并停用；在线运行需重生成瘦身模型 |

---

## 1. 环境与运行方式

- 板端：RDK X5，Ubuntu 22.04.5，内核 `6.1.83-rt28`，8×Cortex-A55；用户 `sunrise`（免密 sudo）
- 工程：`/home/sunrise/k2/27_engibot_k2`（WSL 侧镜像 `k2tok3/myk/27_engibot_k2`，remote `github.com/K2PrmCore/27_engibot_k2`）
- 依赖：`~/myk/deps/acados-v0.6.0`（板上原生编译，Release）；`ACADOS_SOURCE_DIR` / `LD_LIBRARY_PATH` 已在 `~/.bashrc` 配置
- 底盘启动：`./scripts/bringup/start_chassis.sh bg|status|stop`，日志 `/tmp/chassis_launch.log`
- 使能流程：手柄 十字键左（选底盘）→ A（使能）；控制环 `chassis_controllers.yaml` 的 `update_rate: 125`
- 总线：`can1`（DM-USB2FDCAN 单通道，gs_usb，仲裁 1M / 数据域 5M / 采样点 75% / FD）；8 电机 master_id 0x11~0x18

---

## 2. 问题一：CM 内 `dlopen` 找不到 `libengibot_interfaces__rosidl_typesupport_cpp.so`

### 现象
- `controller_manager` 加载 `swerve_controller` 失败，报 `dlopen error: libengibot_interfaces__rosidl_typesupport_cpp.so: cannot open shared object file`。
- 但：文件存在（`install/engibot_interfaces/lib/…`，有效 ELF）；CM 进程 `/proc/<pid>/environ` 里 `LD_LIBRARY_PATH` 含该目录；`ldd libswerve_controller.so` 全部解析成功；Python `CDLL` 也能加载。
- `strace -f -e trace=openat` 跟 CM：它只尝试 `/etc/ld.so.cache`、`/lib/**`、`/usr/lib/**`，完全没碰 `install/*/lib`。

### 根因
```
$ getcap /opt/ros/humble/lib/controller_manager/ros2_control_node
/opt/ros/humble/lib/controller_manager/ros2_control_node cap_sys_nice=ep
```
可执行文件带 file capabilities（为 RT 优先级）。Linux 在 exec 带 capability 的程序时置 `AT_SECURE=1`，glibc **强制忽略 `LD_LIBRARY_PATH`**（也忽略 `LD_PRELOAD`）。普通进程（`engibot_manager`、`gamepad_input`、spawner、python）不受影响，所以出现「环境有路径、ldd/CDLL 都行、唯独 CM 找不到」的自相矛盾现象。acados 的 `libacados.so` 同样搜不到（`swerve_mpc_solver` 依赖它）。

### 修复（板端系统级，已持久化）
1. `/etc/ld.so.conf.d/engibot.conf` 写入 `install/*/lib` 全部 13 个目录 + `/home/sunrise/myk/deps/acados-v0.6.0/lib`；
2. `sudo /sbin/ldconfig`，`ldconfig -p` 确认 `libengibot_interfaces__rosidl_typesupport_cpp.so`、`libswerve_controller.so`、`libswerve_mpc_solver.so`、`libacados.so` 均可解析。

### 验证
重启后：`swerve_controller` → `Configured and activated`；`ros2 control list_controllers`：`joint_state_broadcaster`、`swerve_controller` 均 **active**；8 关节 command interfaces 全部 `[available] [claimed]`。

---

## 3. 问题二：手柄按 A 无反应（IMU 不出数）

### 现象
- A 键事件到达 manager，但 controller 回 `模式 2 准备未就绪，暂缓使能`；
- `/chassis/imu` 无任何消息（`topic hz`/`echo` 皆空）→ `imu_fresh=false`。

### 根因
`chassis_imu_node` 发布前要求 `/joint_states` 中出现 `gimbal_yaw_joint`（用于扣除云台偏航角速度）。纯底盘 URDF 只有 8 个底盘关节，云台未起 → IMU 永不发布。

### 修复
- `chassis_imu_node.cpp`：云台偏航关节名改为参数 `gimbal_yaw_joint`（默认 `"gimbal_yaw_joint"`，保持整机行为不变）；传空串则跳过扣除逻辑。
- `engibot_chassis.launch.py`：纯底盘 bringup 传 `"gimbal_yaw_joint": ""`。
- `start_chassis.sh stop`：补杀 `gamepad_input`、`chassis_imu_node`、`robot_state_publisher`、`controller_manager/spawner`、`gamepad_monitor`（此前残留 `gamepad_input` 占用 UDP 9876，导致重启时新 `gamepad_input` FATAL）。

### 验证
重编 `chassis_imu` 并重启：`/chassis/imu` 稳定 **100 Hz**；按 A 可进入使能流程。

---

## 4. 问题三：使能后立刻回退（解过期）

### 现象
```
DIAG update_mpc 失败: valid=1 gen_ok=1 fresh_ok=0 est_ok=1 track_ok=0 age=0.0120 est_ns=0
模式 2 命令计算或写出失败，退回 Disabled
使能等待期间模式 2 准备失败，退回 Disabled
```
### 诊断
- 四段计时：`obs≈0.02 ms  prep≈0.25 ms  solve≈4.4~5.2 ms  read≈0.09 ms`。
- solver 线程原 4 ms 定时轮询 → 额外 `wait≈1~4 ms`；控制线程下一拍最多 4 ms。合计 `age≈12~16 ms` > `solution_timeout_s=10 ms`（且与 `prediction_dt` 硬绑定）。
- `CMAKE_BUILD_TYPE` 原为空（`-O0`），改 `Release` 重编后 prep/read 降、solve 变化不大（A55 上 SQP_RTI 本质 ~4~5 ms）；HPIPM 迭代仅 1~3 次，不是迭代打满。

### 处置（过渡）
- `chassis_controllers.yaml` `update_rate: 250 → 125`（8 ms/拍）；
- solver 线程改 0.5 ms 轮询 + 新输入立即唤醒（`wait` 降到 ~0.5 ms）。
- 这一步只能缓解，真正根治见第 5 节（解超时契约 + 模型参数）。

> 过程中还确认过：`/proc` 环境读取需注意 shell 重定向与 sudo 的先后（第一次内联 ssh 的 `LD_LIBRARY_PATH` 结论系引号写坏所致，与板端无关）。

---

## 5. 问题四：转向轮 ~10 Hz 极限环（核心）

### 5.1 波形证据（第一次录波 `data/swerve_rec.csv`）

录制方式：`tools/swerve_rec.py` 以 125 Hz 订阅 `/joint_states`（8 关节 pos/vel/eff）+ `/robot/control`（mode/generation/vx/vy/wz）。
有效窗口：**10.787 ~ 15.395 s（4.6 s，mode=2）**，全程指令 `vx=vy=wz=0`。

- **总览**：`figures/swerve_overview.png`
- **局部放大**：`figures/swerve_zoom.png`
- **频谱 + 角度-力矩时域**：`figures/swerve_limit_cycle.png`

| 指标（mode 2 窗口） | 数值 |
|---|---|
| 转向角速度 | ±30 rad/s（std 16~18），四轮**同相** |
| 转向角 | 零点附近 ±0.4 rad 来回 |
| 转向力矩 | 方波状在 **±1.89 N·m 饱和轨**间切换，41~51% 时间贴轨 |
| 主频 | 9.7~10.6 Hz 单峰（四轮一致） |
| `corr(effort, angle)` | ≈ −0.55，**力矩符号恒与角度相反** → 饱和回中、过零翻转的继电器振铃 |
| 驱动轮速 | 仅 ±1~2 rad/s 摆动（转向反作用），非自激 |
| 状态机 | 全程反复 `age=16 ms` → 失败 → `Disabled`，从未稳定进 Running |

> 图注：`front_left` 角度中位在 ±π，图上蓝线看似跳变是 ±π 绕回，不是 180° 翻转。

### 5.2 根因（两层叠加）

1. **控制契约过严**（k2 相对旧版 `27_engibot_temp` 的改动）：
   - 旧版：解有效期 `interp_window_s=120 ms`；worker 250 Hz 异步自跑；解过期走 braking + 100 ms 降扭；过期不失能。
   - k2：`solution_timeout_s = prediction_dt = 10 ms` 硬绑；任一拍超时 `update_mpc` 返回 false → Running 立即 `退回 Disabled`（还 `generation++`、MHE 复位）；零指令时 MPC 仍用饱和力矩把转向角拉住 0° → 带延迟的继电器控制必然自激。
2. **模型参数失真**：
   - 规划参数：转向力矩上限 **5 N·m**、转向惯量 `Js=0.02`；
   - 实测（波形辨识/饱和观测）：转向饱和 ≈ **1.89 N·m**、有效惯量 ≈ **8.9e-4**（大 ~22 倍）、摩擦 `b≈0.006 / τc≈0.13 / τ0≈0.017`；
   - 旧版靠 MHE 在线辨识补这个差，k2 的 MHE 一直 `valid=0`（见第 6 节），模型直接用错参数 → MPC 以为转向又弱又重，实际又强又轻，每次过冲反向 → 10 Hz 自激。

### 5.3 修复（均在板端 `src/` 与配置）

1. **解过期契约对齐旧版**（`swerve_controller.cpp/.hpp`, `swerve_controller.yaml`）：
   - `tracking_timeout_s = 25 ms` 内正常跟踪；
   - 过期至 `solution_timeout_s = 120 ms` 内：按 `drive_rampdown_s = 100 ms` 斜坡衰减残余力矩，保持 Running；
   - 超 120 ms 才退回 Disabled；
   - 求解失败/未及时完成的拍沿用上一份有效解（旧版 `active_solution` 语义）。
2. **零指令 `exact_rest`**：目标 `vx=vy=wz=0` 时不追 MPC 转向目标；转向轴用 MIT 位置保持（当前角 + `steer_kp/steer_kd`），驱动轮速度阻尼回零。
3. **转向轴改电机侧 MIT**：主机只下发位置参考、速度参考、`steer_kp`、`steer_kd` 与前馈力矩；驱动轮仍纯力矩。PD 由电机 1 kHz 本地计算（与旧版一致），消除主机 125 Hz 采样延迟对转向内环的影响。
4. **模型参数实测修正并固化默认**（`swerve_mpc_solver.cpp`，并同步 `model/params.py`、`swerve_vehicle_mhe/generator/swerve_parameters.py` 留档）：
   - 转向力矩上限 5 → **1.8 N·m**（同步 `con_h` 约束与加速度归一化参数）；
   - 转向惯量 0.02 → **0.0009**；摩擦 `b=0.006`、`τc=0.13`、`τ0=0.017`；
   - 无需环境变量；启动日志打印 `[solver] steer_torque_limit=1.800 steer_inertia=0.00090`。
5. 清理调试日志与计时脚手架（`DIAG solver / update_mpc / solver phase`）；告警文案改可读描述。

### 5.4 验证（默认配置，`data/swerve_rec5.csv`、`data/swerve_rec6.csv`）

- 修复后总览/旋转/平移：`figures/swerve_fixed_overview.png`、`figures/swerve_fixed_rotate.png`、`figures/swerve_fixed_translate.png`
- 对比 `figures/swerve_limit_cycle.png`

| 指标（mode 2 期间） | 修复前（`swerve_rec.csv`） | 修复后（`swerve_rec5.csv`，`rec6` 复测一致） |
|---|---|---|
| 转向角速度 std | 16~18 rad/s | **0.62~0.97 rad/s** |
| 转向角速度最大 | 30~52 rad/s | **5.7~9.6 rad/s**（仅瞬态，P99 3.5~6.4） |
| 转向力矩最大 | 1.89 N·m（饱和方波） | **0.31~0.44 N·m** |
| 主频 | ~10 Hz 极限环尖峰 | 无 |
| 日志告警 | 每拍失败来回 `Disabled` | **0** |

操作复测（静止 → 右摇杆原地转 → 左杆平移）：用户反馈「不抖了，很丝滑」。

### 5.5 中间试验记录（保留供回溯，`data/`）
- `swerve_rec.csv`：修复前零指令震荡（极限环）。
- `swerve_rec2.csv`：契约修复后静止不抖、右摇杆旋转仍抖（证明跟踪环/模型参数问题）。
- `swerve_rec3.csv`：转向改 MIT 后旋转仍抖（证明 MIT 单独压不住，指向 MPC 规划层）。
- `swerve_rec4.csv`：仅力矩上限 1.8 N·m（仍抖，惯量未改）。
- `swerve_rec5.csv`：力矩上限 + 惯量/摩擦一起修正 → **丝滑**。
- `swerve_rec6.csv`：清理诊断、参数固化默认后的复测 → 一致。

---

## 6. 问题五：车辆 MHE 一直 `valid=0`

### 6.1 是不是复制来的？旧版为什么能用？
- k2 的 `swerve_vehicle_mhe.cpp` 与 `reference/27_engibot_temp/.../swerve_vehicle_mhe.cpp` 逐段对照：模型维度（NX=50/NU=30/NP=19/NY=56/NY0=106/NYE=24、20 区间）、`scale`、`valid_prior()` 判据完全一致（仅命名空间、线程骨架、若干防御性检查与中文注释不同）。
- 旧版文档里 **「MHE 求解中位数 6.683 ms、P99 11.989 ms」是在 PC 端回放基准（x86）测的**（`docs/swerve_vehicle_mhe_validation.md`），并非 X5 实测。板上 A55 单核只有其 ~1/20 的算力。

### 6.2 排查证据链
1. 求解结果本身没问题：
   ```
   [MV3] k=0   qok=1 vp=1 valid=1 hist=2 ep=4 warm=0 nmask=0 status=0 it=2 rms=0.0159 mass=27.782
   [MV3] k=100 qok=1 vp=1 valid=1 hist=2 ep=4 warm=0 ...
   ```
   但 controller 侧始终 `got=0 e.valid=0 samples=2`，且 `hist` 永远 2、`warm` 永远 0 → 窗口在反复被重置。
2. 重置来源：
   ```
   [RST] n=1 gen=6/6 dt=0.128038 hist=2 warm=1
   [RST] n=2 gen=6/6 dt=0.128057 ...
   ```
   **被消费的样本间隔 `dt ≈ 0.128 s` > `max_gap_s = 0.1 s`**，每个样本都触发窗口断裂重置；重置分支 `if (ticket == epoch) output.valid = false;` 还把唯一有效的 `k=0` 解作废（`diag` 里仍能看到 `mass=27.782` 等上一份解字段，只是 `valid=0`）。
3. 生产者实际上在正常 16 ms 节拍：
   ```
   [SUB] n=1 t=0.000 el=-1.0000 int=0.0100 ok=1
   [SUB] n=2 t=0.016 el=0.0160 int=0.0100 ok=1
   ...
   ```
   但 worker 单次求解耗时 **~127 ms**（`solve_us≈127000`，仅 2 次 SQP 迭代；`nx=50/nu=30/20 区间` NLP 在 A55 上做 partial condensing 的实际成本），期间 pending 槽位被不断覆盖，worker 只能每 ~128 ms 取到最新一条 → `dt≈0.128 s`。
4. 独立 bench（`tools/bench_mhe.cpp`，脱离控制器直接调 `SwerveVehicleMhe`，按 16 ms 提交合成样本）结论一致：
   ```
   seq=1 solve_us=131689 samples=2 it=2 status=0 rms=0.0044
   seq=2 solve_us=126650 ...
   avg_solve_us=133642 max_solve_us=146311 has_valid=0
   ```
   把 `max_gap_s` 放宽到 0.5 s 后可得到 `valid=1`，但：求解随心窗填充从 147 ms 涨到 150~210 ms；窗口每隔数秒仍因一次 >0.5 s 的间隔被重置；worker 常驻吃满一核（127 ms 计算 / 128 ms 周期 ≈ 100% CPU）。**不构成可用的在线方案。**

### 6.3 为什么不改回旧版判据
旧版判据 `history.size() >= 2 && rms < 2` 比现在更松，但当前判据（`quality_ok() && valid_prior()`）在 worker 里实测 **qok=1、vp=1、valid=1，是过的**；问题出在结果发布后被窗口重置清掉，改判据不解决任何事。

### 6.4 处置与后续

> **2026-12-26 更新**：已按路线 B 把窗口缩到 N=8 重新生成（WSL venv，`cond_N=8`），板端单次 solve 127→**34 ms**、bench `valid` 897/900；`mhe.yaml` 暂仍 `enabled: false`，实机复测待 USB-CAN(can1) 接入。详见 `MHE_FIX_ANALYSIS.md` §7 与 `worklog/2026-12-26.md` A-10。

- 已改 `src/Controller/swerve/swerve_controller/config/mhe.yaml`：`enabled: true → false`。重启后日志 `车辆 MHE enabled=0`，双控制器 active、无报错、CPU 回落。底盘控制不依赖 MHE（模型参数已固化为实测值，转向稳定）。
- 若要让 MHE 真正上线：需重新生成**瘦身版** MHE 模型（区间数从 20 降到 ~5 或简化代价/约束；估算 solve ∝ 区间数 → ~30 ms，可在 20~30 Hz 下使用），需要 PC/WSL 侧具备 `acados_template` + `casadi` 环境运行 `vehicle_mhe_generator`，板上目前没有这两个包。工作量大且需重新验证，列为后续项。
- 板端源码中目前**仍留有临时诊断打印**（`[MV]/[MV3]/[RST]/[SAVE]/[SUB]/[INV]`，均为 `fprintf(stderr, ...)` 节流输出）。MHE 关闭时 `[MV*]/[RST]/[SAVE]` 不会执行，`[SUB]` 需 observer 存在；`[INV]` 亦需 observer。清理工作待用户确认后进行。

---

## 7. 归档内容与复现

> **入库约定**：本目录只有 `REPORT.md` 与 `tools/`（脚本/bench）纳入 git；`figures/`（PNG 图）与 `data/`（CSV 录波）属于本地产物，已被 `.gitignore` 忽略、仅保存在板端该目录下（不随仓库分发）。在其他机器复现图时：先把录波放到 `data/` 下，再跑 `tools/plot_*.py`；或按第 5 节复测重新录制。如需长期保存图片/录波，请另行备份（如本文件所在的板端目录或外部归档）。

```
report_2026-12-25_mpc_mhe/
├── REPORT.md                 本报告
├── figures/
│   ├── swerve_overview.png        修复前：总览（mode/关节位置速度力矩）
│   ├── swerve_zoom.png            修复前：局部放大
│   ├── swerve_limit_cycle.png     修复前：频谱 + 角度/力矩时域
│   ├── swerve_fixed_overview.png  修复后：总览
│   ├── swerve_fixed_rotate.png    修复后：旋转段放大
│   └── swerve_fixed_translate.png 修复后：平移段放大
├── data/
│   ├── swerve_rec.csv   修复前零指令震荡（4.6 s mode2）
│   ├── swerve_rec2.csv  契约修复后，右摇杆旋转仍抖
│   ├── swerve_rec3.csv  转向 MIT 后仍抖
│   ├── swerve_rec4.csv  仅力矩上限 1.8 N·m
│   ├── swerve_rec5.csv  力矩上限+惯量/摩擦修正（修复后首次）
│   └── swerve_rec6.csv  默认配置清理后复测
└── tools/
    ├── swerve_rec.py    CSV 记录器（125 Hz，/joint_states + /robot/control）
    ├── plot_swerve.py   修复前总览/放大绘图
    ├── plot_limit.py    频谱/时域绘图
    ├── plot_fixed.py    修复后绘图
    └── bench_mhe.cpp    MHE 独立基准（在板上编译运行，见下）
```

### CSV 列说明
`t_ns`（steady-clock 纳秒）、`mode`（控制模式，2=速度/底盘运行）、`gen`、`seq`、`vx`/`vy`/`wz`（速度指令）；
关节：`{front_left,front_right,rear_left,rear_right}_{steer2dummy_joint|wheel2steer_joint}_{pos,vel,eff}`（eff 为状态接口读回的力矩反馈，N·m）。

### 板上复现 MHE 基准
```bash
cd ~/k2/27_engibot_k2
g++ -O2 -std=c++17 /tmp/bench_mhe.cpp \
  -Iinstall/swerve_vehicle_mhe/include -I$HOME/myk/deps/acados-v0.6.0/include \
  -Linstall/swerve_vehicle_mhe/lib -lswerve_vehicle_mhe \
  -L$HOME/myk/deps/acados-v0.6.0/lib -lacados -lhpipm -lblasfeo -lpthread \
  -Wl,-rpath,$PWD/install/swerve_vehicle_mhe/lib -Wl,-rpath,$HOME/myk/deps/acados-v0.6.0/lib \
  -o /tmp/bench_mhe
/tmp/bench_mhe 16          # 16 ms 提交周期；单次 solve ≈ 127 ms
/tmp/bench_mhe 16 0.5      # 放宽 max_gap_s=0.5：能出 valid=1，但耗时/重置问题如报告所述
```

---

## 8. 本次会话改动的文件（板端）

| 文件 | 改动 |
|---|---|
| `src/Controller/swerve/swerve_controller/src/swerve_controller.cpp` / `include/.../swerve_controller.hpp` | 解过期契约（tracking 25 ms / solution 120 ms / rampdown 100 ms）、`exact_rest`、转向 MIT 输出、沿用上一份有效解 |
| `src/Controller/swerve/swerve_mpc_solver/src/swerve_mpc_solver.cpp` | 转向力矩上限 1.8 N·m、惯量 9e-4、摩擦覆盖并固化默认；清理诊断日志 |
| `src/Controller/swerve/swerve_mpc_solver/model/params.py`、`src/Controller/swerve/swerve_vehicle_mhe/generator/swerve_parameters.py` | 同步默认参数留档 |
| `src/Controller/swerve/swerve_controller/config/swerve_controller.yaml`、`mhe.yaml` | 契约参数；`mhe.enabled: false` |
| `src/Bringup/engibot_chassis_bringup/config/chassis_controllers.yaml` | `update_rate: 125`（原 250 还原说明已写入注释） |
| `src/Hardware/chassis_imu/src/chassis_imu_node.cpp` | 新增参数 `gimbal_yaw_joint`（空串跳过云台扣除） |
| `src/Bringup/engibot_chassis_bringup/launch/engibot_chassis.launch.py` | 传 `gimbal_yaw_joint: ""` |
| `start_chassis.sh` | `stop` 补杀 gamepad_input / chassis_imu_node / robot_state_publisher / spawner / gamepad_monitor |
| `src/Controller/swerve/swerve_vehicle_mhe/src/swerve_vehicle_mhe.cpp` | 临时诊断 `[MV]/[MV3]/[RST]/[SAVE]`（**待清理**） |
| `src/Controller/swerve/swerve_controller/src/internal/vehicle_observer.cpp` | 临时诊断 `[INV]/[SUB]/[MHE DIAG]/[MHE PARAM]`（**待清理**） |
| 系统：`/etc/ld.so.conf.d/engibot.conf` + `ldconfig` | CM `AT_SECURE` 下的库解析 |

> 备注：以上改动目前仅在板端源码（未 commit）；WSL 侧仓库与实际版本需另行同步（bundle / 远端 push）。

---

## 9. 遗留

1. 清理 MHE/observer 临时诊断打印（`[MV]/[MV3]/[RST]/[SAVE]/[SUB]/[INV]/[MHE DIAG]/[MHE PARAM]`）。
2. MHE 如要恢复在线：重生成瘦身模型并重验。
3. 板端源码尚未提交/同步到 WSL 仓库。
4. 另有非本次范围的系统告警：`ros2_control_node` RT FIFO 与 `cap_sys_nice` 未生效（`Could not enable FIFO RT scheduling policy: Operation not permitted`），未影响控制。
