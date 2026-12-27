# MuJoCo 仿真命令速查

本机用 WSL 跑仿真，Windows Studio 显示赛场。以下命令都在 **WSL 的仓库根目录**执行。当前工作树用这条命令进入。

```bash
cd /mnt/c/Users/20858/.codex/worktrees/8678/27_engibot_k2
```

## 开车并自动录制

同一 ROS 域只开一套整车仿真。日常驾驶直接运行下面这条命令。

```bash
bash simulation/mujoco/studio/live.sh keyboard:=true
```

1. 点一下 Studio 画面，等底部出现 `Keyboard ONLINE`，松开所有键，单按 `E`。看到 `Manager ARMED` 后开车。
2. `W/S` 前后，`A/D` 左右平移，`J/L` 左右转，按住 `Shift` 加速。切换相机不影响驾驶。
3. 松开方向键停车并保持机械臂。按 `X` 或空格让整车失能。
4. 关闭窗口或在 WSL 按 `Ctrl+C`，等终端显示「驾驶记录已保存」。

只想试车时，可以用下面这条命令关闭录制和额外物理遥测。

```bash
bash simulation/mujoco/studio/live.sh keyboard:=true record:=false
```

## 分析和回放

不指定文件时，默认读取最近一次正常保存的记录。按需选一条执行。

```bash
# 看里程、速度、跟踪误差、实时率、丢帧情况和物理遥测
bash simulation/mujoco/studio/drive.sh analyze

# 同时导出逐帧 CSV
bash simulation/mujoco/studio/drive.sh analyze --csv

# 在 Windows Studio 离线回放
bash simulation/mujoco/studio/drive.sh replay

# 列出已保存的场次
bash simulation/mujoco/studio/drive.sh list
```

要复查某一段，把 `文件名.sqlite3` 换成 `list` 列出的文件名。下面的例子从首帧后第 17 秒开始半速回放。

```bash
run='文件名.sqlite3'
bash simulation/mujoco/studio/drive.sh replay "$run" --start 17 --speed 0.5
bash simulation/mujoco/studio/drive.sh analyze "$run" --csv
```

回放只读取记录，不发送控制指令。空格暂停或继续，`Home` 从头播放，左右键跳转 5 秒，上下键调速，进度条可拖动。

记录和默认导出的 CSV 都在 `simulation/mujoco/recordings/`，Git 已忽略。录制中为 `.partial`，正常保存后为 `.sqlite3`。

## 切换气弹簧悬挂

第一次使用前先按[更新仿真后端](#更新仿真后端后再编译)编译。原命令保持刚性底盘，显式加 `suspension:=gas` 开启四轮独立被动悬挂。

```bash
bash simulation/mujoco/studio/live.sh keyboard:=true suspension:=gas
```

回放会根据录制的关节布局选择模型，无需额外参数。气弹簧版的分析摘要增加四轮悬挂位移范围，正值代表压缩。参数依据和局限见 [Studio 说明](mujoco/studio/README.md#气弹簧悬挂)。

## 自动复测横移偏航

在 WSL 无窗口运行。脚本在本机 ROS 域 92 自动使能、斜向起步、左移、停车、右移，最后失能并保存。一次只跑一场，等上一次退出后再启动。整车更新后按下节编译一次。

```bash
# 赛场跨坡，整车默认碰撞检测容差为 1e-8
bash simulation/mujoco/studio/live.sh ridge:=true
bash simulation/mujoco/studio/drive.sh --ridge analyze

# 同一赛场和输入，换成气弹簧悬挂
bash simulation/mujoco/studio/live.sh ridge:=true suspension:=gas
bash simulation/mujoco/studio/drive.sh --ridge analyze

# 平地执行同样动作
bash simulation/mujoco/studio/live.sh ridge:=true world:=flat
bash simulation/mujoco/studio/drive.sh --ridge analyze

bash simulation/mujoco/studio/live.sh ridge:=true world:=flat suspension:=gas
bash simulation/mujoco/studio/drive.sh --ridge analyze

# 临时使用原容差做赛场对照
bash simulation/mujoco/studio/live.sh ridge:=true ccd_tolerance:=1e-6
bash simulation/mujoco/studio/drive.sh --ridge analyze
```

优先看摘要最后的 D 段，核对是否完成横移、最大航向偏差、偏航角速度峰值和非支撑接触步数。复测数据单独放在 `simulation/mujoco/recordings/ridge/`，不会覆盖日常驾驶的最新场次。给 `drive.sh` 加 `--ridge` 后同样支持 `list`、`replay`、`analyze --csv`。

## 对照转向负载与控制频率

首次使用转向负载前按下节编译。下面的命令使用平地、气弹簧悬挂和同一段自动键盘输入。依次运行，每场结束后分析最新记录。

```bash
# 固定 1000 Hz 并关闭 MHE，只改变转向负载
for load in 0 0.017; do
    bash simulation/mujoco/studio/live.sh ridge:=true world:=flat suspension:=gas steer_load_nm:="$load" || break
    bash simulation/mujoco/studio/drive.sh --ridge analyze
done

# 固定 125 Hz 和零负载，对照 MHE。实机启动配置为 125 Hz、MHE 开启
for mhe in false true; do
    bash simulation/mujoco/studio/live.sh ridge:=true world:=flat suspension:=gas control_rate_hz:=125 mhe:="$mhe" || break
    bash simulation/mujoco/studio/drive.sh --ridge analyze
done

# 手动驾驶，使用实机的控制频率和 MHE 配置
bash simulation/mujoco/studio/live.sh keyboard:=true suspension:=gas control_rate_hz:=125 mhe:=true
```

对比摘要最后一行的车体系前向速度、横移方向偏差和四轮实际舵角偏差。正偏表示向车头偏。参数和信号含义见 [Studio 说明](mujoco/studio/README.md#转向负载与控制频率)。

## 对照 MHE 修正项

在同一工况下依次运行 A 标称、B 完整、C 不修正转向角速度、D 不修正转向角、E 仅参数。默认用 1000 Hz 跨坡，改成 `world=flat` 可测平地。每次只运行一个实例。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ACADOS_SOURCE_DIR=${ACADOS_SOURCE_DIR:-$HOME/myk/deps/acados-v0.6.0}
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH"
colcon build --packages-select swerve_mpc_solver swerve_controller engibot_mujoco \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/local_setup.bash
colcon test --packages-select swerve_controller --return-code-on-test-failure

world=rmuc_2027
for mode in off full no_steer_omega no_steer_angle parameters_only; do
    args=(mhe:=true mhe_correction:="$mode")
    if [[ $mode == off ]]; then args=(mhe:=false); fi
    bash simulation/mujoco/studio/live.sh ridge:=true world:="$world" suspension:=gas \
        ccd_tolerance:=1e-8 control_rate_hz:=1000 steer_load_nm:=0 "${args[@]}" || break
    bash simulation/mujoco/studio/drive.sh --ridge analyze
done
```

录制保存启动请求。B–E 还需核对控制器启动日志中的 `correction` 和运行时的 `applied_count`。旧版控制器缺少这些字段，无法验证分组。仅参数组没有可用参数时会自动采用标称模型。

## 更新仿真后端后再编译

当前工作树已装好依赖。更新 `engibot_mujoco` 后，在 WSL 增量编译一次，再用上面的驾驶命令启动。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --packages-select engibot_mujoco
```

分析摘要显示「物理遥测」及帧数时，就能检查轮胎载荷、滑移和关节力矩。旧记录若显示「无物理遥测」，更新后端后需重新驾驶采集。

手柄、机械臂、键盘状态排查和数据字段见 [Studio 使用说明](mujoco/studio/README.md)。
