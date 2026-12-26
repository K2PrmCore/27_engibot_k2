# MHE 修复分析（2026-12-26）

> 对象：板端 `~/k2/27_engibot_k2/src/Controller/swerve/swerve_vehicle_mhe`
> 结论来源：`REPORT.md` 第 6 节实测（单次 solve ≈127 ms，2 次 SQP 迭代）+ 对生成脚本/生成 json/CMake/代码的复核。

## 1. 问题重述（已定性）

- 不是判据问题：worker 内 `result.valid = quality_ok() && valid_prior() = 1`。
- 是**算力问题**：X5（A55）单次 MHE 求解 ~127 ms，而 `mhe.rate_hz=100`（10 ms 节拍）、`max_gap_s=0.1 s`。worker 求解期间 pending 槽被 16 ms 节拍的新样本不断覆盖，被消费的样本间隔 ≈128 ms > 0.1 s → 每个样本都触发窗口重置 → `history` 永远 2 条 → 永不填满 21 帧窗口；重置分支还清掉 `output.valid`。
- 旧版“6.7 ms”是 PC（x86 回放）数据；同一份代码在 A55 上慢 ~19 倍。
- 当前处置：`mhe.yaml` `enabled: false`（不影响底盘，标定参数已默认固化）。

## 2. 为什么 127 ms：最大嫌疑是 `qp_solver_cond_N=5`

- `generator/vehicle_mhe_codegen.py:116`：`ocp.qp_solver_cond_N = min(5, horizon)`。N=20 时即把 20 个区间 partial-condense 成 5 块，每块合并 4 个区间；condensed 块维度 ~4×(NX+NU)=320 量级的稠密 Riccati/Cholesky，在 A55 标量算力下非常贵。
- acados 默认 `cond_N=N`（不做 partial condensing，走稀疏 HPIPM，复杂度 O(N·(nx+nu)³) ≈ 20×80³ 级别）。
- 其他选项已较优，不是主因：`PARTIAL_CONDENSING_HPIPM`、`SQP+GAUSS_NEWTON`、`integrator_type=DISCRETE`（两阶段 Radau，无积分器）、`ric_alg=0`、`nlp_solver_max_iter=30`（实测 2 次即收敛，是上限不是实际）、`qp_solver_iter_max=100`、WARM_START=0。
- 次要可试：`hpipm_mode='BALANCE' → 'SPEED'`；`qp_solver_warm_start=2/3` + `nlp_solver_warm_start_first_qp=True`（注意 C++ reset 时 `acados_reset(1,1,0,1)` 会清 warm start）。

## 3. 修复路线（按性价比，逐级验证）

### 路线 A（首选，C++ 零改动）：关掉激进 condensing
1. 在 **WSL**（有 venv：`/home/k2tok3/myk/.venvs/swerve-mpc`，casadi 3.7.2、acados_template egg-link、`~/myk/deps/acados-v0.6.0/bin/t_renderer`）改 `vehicle_mhe_codegen.py:116` 为 `ocp.qp_solver_cond_N = horizon`（并可选 `hpipm_mode='SPEED'`）。
2. 跑重生成（见 §4），把新 `generated/swerve_vehicle_mhe/` 同步回板端同路径。
3. 板端 `colcon build --symlink-install --packages-select swerve_vehicle_mhe --cmake-args -DCMAKE_BUILD_TYPE=Release`，重跑 `/tmp/bench_mhe 16` 看 `solve_us`。
- 判据：bench 单次 solve 若从 127 ms 降到 <20 ms 量级，则 A 即可让 MHE 在 50~100 Hz 下真正运行；若仍 >50 ms 再上路线 B。

### 路线 B：缩短窗口 N（在 A 之后叠加）
把 `vehicle_mhe_codegen.py:40` 的 `N=20` 改为 `N=8`（或 6/5）重新生成，C++ 只需：
- `src/swerve_vehicle_mhe.cpp:22` `horizon_steps = 20 → N`
- `include/swerve_vehicle_mhe/swerve_vehicle_mhe.hpp:41` `horizon{20} → N`（可选，`cfg.horizon` 会被 clamp 到 `horizon_steps`）
- `NX=50/NU=30/NP=19/NY=56/NY0=106/NYE=24` **不用动**（与 N 无关，`stage_data` 下标/weights 缓冲不变）；`static_assert`（cpp:28-32）会在生成物与 cpp 不一致时编译期报错，安全。
- 风险：窗口变短（8×10ms=80ms）会削弱参数辨识可观测性（`identifiable()` 需满窗、质量/惯量估计需要足够激励窗口）；需重新验证辨识收敛与 RMS。

### 路线 C（只调参数，不重生成）
`mhe.yaml` 放宽：`rate_hz` 降到 ~10~15 Hz（注意 ctor 约束 `10 < rate <= 100`）、`max_gap_s`（observer 常量 0.1 与 MHE cfg 默认 0.1 两处）放大到 ~0.3 s。实测（bench max_gap 0.5）能出 valid，但单次 solve 随窗口填充 150~210 ms、窗口撑满后仍会周期性重置、worker 常驻 100% 一核 —— **不推荐作为终态**，只可作过渡。

### 路线 D（重设计，备选）
MHE 本体过重时改用轻量在线辨识（每轴一维 RLS/递推最小二乘估 J/b/τ）替代 50 维 MHE。工程量大，等 A/B 验证后再考虑。

## 4. 重生成操作流程（必须在 WSL 执行，板端只能读写 UNC 文件）

板端限制：python3.10 有 numpy/scipy 但**无 casadi/t_renderer**；板端无外网下载能力（pypi 超时；清华镜像可达但 t_renderer 是 amd64 预编译二进制无法在 aarch64 运行）。WSL 是唯一具备完整生成环境的机器（与当前 generated 产物 md5 一致，可复现）。

> ⚠️ WSL 我（助手）不能执行命令，只能通过 `\\wsl$\Ubuntu-22.04\home\k2tok3\myk\27_engibot_k2` 读写文件；以下需你在 WSL 终端执行（或授权我写脚本到 WSL 仓库后你一键运行）。

```bash
export ACADOS_SOURCE_DIR=$HOME/myk/deps/acados-v0.6.0
export LD_LIBRARY_PATH=$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH
cd $HOME/myk/27_engibot_k2/src/Controller/swerve/swerve_vehicle_mhe/generator
# 备份旧生成物
mv ../generated/swerve_vehicle_mhe ../generated/swerve_vehicle_mhe.bak
# 用 API 直接生成（绕开 main() 的 ROOT NameError 与 exist_ok=False）
$HOME/myk/.venvs/swerve-mpc/bin/python - <<'EOF'
import pathlib, vehicle_mhe_codegen as g
out = pathlib.Path('../generated/swerve_vehicle_mhe'); out.mkdir(parents=True, exist_ok=False)
ocp = g.build_ocp(out, horizon=20)     # 路线 B 时改 8
ocp.code_gen_options.json_file = 'acados_ocp_swerve_vehicle_mhe.json'
from acados_template import AcadosOcpSolver
AcadosOcpSolver.generate(ocp)
g.write_model_header(out/'model.hpp')
EOF
```

注意：
- 生成前确认 `vehicle_mhe_codegen.py:116` 已改 `qp_solver_cond_N = horizon`。
- **参数先验**：WSL 仓库的 `swerve_parameters.py` 是旧值（steer_eff_inertia=0.02、steer_b/tau_c/tau_0=0），板端已改为实测标定值（0.0009/0.006/0.13/0.017）。C 动力学不变，但 `model.hpp` 的 MHE 初值/先验会变。**建议先把板端 `swerve_parameters.py` 同步到 WSL 再生成**，让 MHE 先验与已标定模型一致；若要保持旧先验则维持 WSL 原文件（需明确）。
- 生成脚本 `main()` 有 bug：`ROOT` 未定义（:178）、`exist_ok=False` + `open('x')` 要求旧目录先移走；建议顺手修 main（可选）。

然后板端：
```bash
# 把 WSL 生成的整个 generated/swerve_vehicle_mhe 同步到板端同路径（scp/压缩包）
cd ~/k2/27_engibot_k2
source /opt/ros/humble/setup.bash
export ACADOS_SOURCE_DIR=$HOME/myk/deps/acados-v0.6.0
colcon build --symlink-install --packages-select swerve_vehicle_mhe \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DACADOS_SOURCE_DIR=$ACADOS_SOURCE_DIR
```

## 5. 验证计划

1. **离线 bench**（不使能、不动底盘）：`/tmp/bench_mhe 16`，读 `solve_us`（目标 <10 ms@100Hz，<20 ms@50Hz 可接受）；同时看多次运行是否稳定、内存/CPU。
2. 若 bench 达标：`mhe.yaml` `enabled: true`，重启底盘；静止按 A，观察日志 `[MHE DIAG]`/`MHE enabled` 的 `valid` 是否 1、`samples` 是否涨到窗口值、`solve_time_us` 量级。
3. 低速运动测试（旋转 + 平移各数秒）：确认 `[MHE]` 参数 `ident` 打开后 `valid` 仍为 1、无 `[RST]` 复位、无 `CAUTION/1` 等；确认 MPC 耗时未被抢核（看 `DIAG`/日志，必要时限制 MHE 线程 CPU 亲和性）。
4. 若不达标：按路线 B → opt 选项（hpipm SPEED、warm start）逐项 bench 对比。
5. 全部通过后：清理 `[MV]/[MV3]/[RST]/[SAVE]/[SUB]/[INV]` 临时诊断；把 `mhe.yaml` 恢复 `enabled: true` 固化；补报告与 commit。

## 6. 风险与回退

- 生成物与板端 acados 版本需一致（同源 v0.6.0，已验证目录/头文件同源；C 代码架构无关）。
- 缩 N 会改变窗口语义（`history.size() >= cfg.horizon+1`、`identifiable()` 需满窗、轨迹数组 `std::array<State,node_count>`）：只改三处常量并由 static_assert 保护，无其他硬编码 20。
- 备份：`generated.bak` 保存旧模型；`mhe.yaml` 可随时 `enabled: false` 回退（MPC 不依赖 MHE）。
- 若 A/B 后 solve 仍 >20 ms：维持 disabled，或走路线 D（轻量在线辨识）。
- 当前板端 `src/Controller/swerve/swerve_vehicle_mhe/src/swerve_vehicle_mhe.cpp` 与 `vehicle_observer.cpp` 还留着临时诊断打印（`[MV*]/[RST]/[SAVE]/[SUB]/[INV]`），MHE 关闭时不会触发 MHE 相关分支（但 observer 的 `[SUB]` 在 enabled=false 时不会走 submit？——以实测为准，修好启用后需一并清理）。

## 7. 实测结果（2026-12-26 更新）

- 生成：WSL `tools/mhe_codegen_condn.py`（板端归档 `report_2026-12-25_mpc_mhe/tools/wsl_mhe_codegen_condn.py`）；板端 `colcon build --packages-select swerve_vehicle_mhe`；验证用 `/tmp/bench_mhe 16`。
- 路线 A（N=20，`cond_N=20`）：avg **104 ms** / max 113 ms（原 N=20、`cond_N=5` 为 133/146 ms）→ 仅降约 18%，仍 >100 ms、仍被 `max_gap_s=0.1` 重置，不够。
- 路线 B（N=8，`cond_N=8`）：avg **34.3 ms** / max 41.6 ms，`it=2/1`，`status=0`，`try_get_valid=897/900`，窗口稳定填满 8 帧、无重置、`has_valid=1`。
- 同步改动：`swerve_vehicle_mhe.cpp:23 horizon_steps=8`、`hpp:41 horizon{8}`、`vehicle_mhe_codegen.py`（`cond_N` 默认 `=horizon`，`MHE_COND_N` 可覆盖，补 `ROOT`）；`generated/` 4 文件更新（提交 `ea9c18b3`）。
- 当前状态：`mhe.yaml` 仍 `enabled: false`（板端只枚举到 can0，USB-CAN/can1 未插）；实机使能复测待硬件接入。MHE worker 连续求解约 29 Hz、占约 1 核，实机需观察对 MPC 时序的影响。
