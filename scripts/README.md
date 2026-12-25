# scripts —— 板端运维与排查脚本

> 之前散在仓库根目录的 sh/py 脚本统一收到这里；`start_*.sh` 仍可用原用法，只是路径变了。

## bringup/ —— 一键启动相关
| 文件 | 用途 |
|---|---|
| `start_chassis.sh` | 仅底盘 bringup：CAN `can1`(1M/5M FD) + `engibot_chassis_bringup`（controller/manager/手柄/IMU）。用法 `./scripts/bringup/start_chassis.sh [bg\|status\|stop]`，日志 `/tmp/chassis_launch.log` |
| `start_robot.sh` | 底盘 + 上装联合台架：can1(底盘 FD) + can2(上装 DM FD) + can3(经典 CAN)，拉起 `engibot_robot_bringup`（swerve+MHE+gantry+shooter+manager+IMU）；接口可用 `CHASSIS_CAN`/`UPPER_DM_CAN`/`DJI_CAN` 覆盖，日志 `/tmp/robot_launch.log` |
| `start_upper.sh` | 仅上装（gantry+shooter）bringup：`can1` FD + `can2` 经典 CAN + `engibot_upper_bringup`。不与底盘同时跑（共用 manager）；日志 `/tmp/upper_launch.log` |
| `start_gamepad.sh` | 手柄接收链路（js0 → gamepad_capture_linux → gamepad_input），可带实时监视器 |
| `start_gamepad.md` | 手柄脚本说明文档 |

## can/ —— CAN 总线配置与排查工具
| 文件 | 用途 |
|---|---|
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

# 联合台架（底盘+上装+MHE，默认 can1=ChassisCan / can2=UpperDmCan / can3=DjiCan）
./scripts/bringup/start_robot.sh bg
./scripts/bringup/start_robot.sh stop

# 上装台架（需插 USB-CAN 适配器：can1=UpperDmCan、can2=DjiCan）
./scripts/bringup/start_upper.sh bg
./scripts/bringup/start_upper.sh stop

# CAN 排查
./scripts/can/start_can.sh status
python3 scripts/can/probe_chassis_can.py can1
```
