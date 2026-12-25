# scripts —— 板端运维与排查脚本

> 之前散在仓库根目录的 sh/py 脚本统一收到这里；`start_*.sh` 仍可用原用法，只是路径变了。

## bringup/ —— 一键启动相关
| 文件 | 用途 |
|---|---|
| `start_chassis.sh` | 仅底盘 bringup：CAN `can1`(1M/5M FD) + `engibot_chassis_bringup`（controller/manager/手柄/IMU）。用法 `./scripts/bringup/start_chassis.sh [bg\|status\|stop]`，日志 `/tmp/chassis_launch.log` |
| `start_robot.sh` | 底盘+上装联合台架（含 MHE）：默认 frog 拓扑 can0(底盘 FD)/can1(上装 DM FD)/can_dji(DJI 经典 CAN)，先调 `scripts/can/init_can.sh` 再启 `engibot_robot_bringup`；可用 `SKIP_INIT_CAN=1` 与 `CHASSIS_CAN`/`UPPER_DM_CAN`/`DJI_CAN` 覆盖，日志 `/tmp/robot_launch.log`；不带参数前台运行，Ctrl+C 优雅退出（自动发失能帧）|
| `start_upper.sh` | 仅上装（gantry+shooter）bringup：`can1` FD + `can2` 经典 CAN + `engibot_upper_bringup`。不与底盘同时跑（共用 manager）；日志 `/tmp/upper_launch.log` |
| `start_gamepad.sh` | 手柄接收链路（js0 → gamepad_capture_linux → gamepad_input），可带实时监视器 |
| `start_gamepad.md` | 手柄脚本说明文档 |

## can/ —— CAN 总线配置与排查工具
| 文件 | 用途 |
|---|---|
| `init_can.sh` | 自 frog 迁移：板载 tcan4x5x→can_board，双通道 gs_usb→can0/can1（FD 1M/5M），单通道→can_dji（经典 1M）；按 USB interface 通道数自动识别、统一改名并拉起 |
| `start_can.sh` | USB-CAN-FD 适配器探查/拉起/嗅探：`status \| up [iface] \| probe [iface] \| down [iface]` |
| `probe_chassis_can.py` | 发失能帧并抓取 3 秒应答，统计各 master_id 是否在线 |
| `discover_chassis.py` | 扫描波特率与 master_id，定位 8 个底盘电机 |
| `bitrate_sweep.py` | 扫不同仲裁波特率下的应答情况 |
| `brs_probe.py` | 探测 FD+BRS 数据段配置与应答 |
| `loopback_test.py` | 单通道测试（跨通道回环对照用） |
| `sweep_single.py` | 单一接口的波特率/ID 扫描 |

### 常用
```bash
# 底盘
./scripts/bringup/start_chassis.sh bg
./scripts/bringup/start_chassis.sh status
./scripts/bringup/start_chassis.sh stop

# 联合台架（底盘+上装+MHE）：先统一 CAN 命名，再启动（start_robot 会自己再调一次 init_can）
sudo bash scripts/can/init_can.sh
./scripts/bringup/start_robot.sh bg      # 后台（ssh 挂断不影响）
./scripts/bringup/start_robot.sh          # 前台，Ctrl+C 一键优雅退出
./scripts/bringup/start_robot.sh stop

# 上装台架（需插 USB-CAN 适配器：can1=UpperDmCan、can2=DjiCan）
./scripts/bringup/start_upper.sh bg
./scripts/bringup/start_upper.sh stop

# CAN 排查
./scripts/can/start_can.sh status
python3 scripts/can/probe_chassis_can.py can1
```

## 终端状态监视
```bash
./scripts/bringup/status_monitor.sh     # Ctrl+C 只退监视器，不影响 bringup
```
显示 Manager 授权/场景/SA/SB/摇杆去向、/robot/control 各机构模式与指令、手柄原始摇杆/扳机/按键与当前场景键位提示、关节反馈（发射头 pitch/yaw 限位、摩擦轮速度对照目标/就绪阈值、拨弹盘、龙门、底盘轮速）。
