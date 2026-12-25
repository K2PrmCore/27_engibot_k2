# start_gamepad.sh —— 手柄接收链路一键脚本

数据流：手柄 2.4G 接收器（板子 USB 口）→ 内核 xpad 驱动 → `/dev/input/js0`
→ `gamepad_capture_linux.py`（EGPB v2 UDP 100Hz）→ `gamepad_input` 节点
→ `/input/gamepad/raw`（`engibot_interfaces/InputState`）

## 常用命令

```bash
cd /home/sunrise/k2/27_engibot_k2
./scripts/bringup/start_gamepad.sh              # 启动链路 + 进入实时监视器（Ctrl+C 只退监视器，链路保留）
./scripts/bringup/start_gamepad.sh --no-monitor # 只后台启动（适合自启/脚本调用）
./scripts/bringup/start_gamepad.sh --status     # 查状态
./scripts/bringup/start_gamepad.sh --stop       # 全停（含监视器）
./scripts/bringup/start_gamepad.sh --restart    # 重启链路
./scripts/bringup/start_gamepad.sh --help       # 帮助
```

## 看数据

- 监视器（推荐）：`python3 install/engibot_input/share/engibot_input/gamepad_tools/gamepad_monitor.py`
- 快速抓一帧：`ros2 topic echo /input/gamepad/raw --once`
- 频率：`ros2 topic hz /input/gamepad/raw`（应约 150Hz = 100Hz 包驱动发布 + 50Hz 定时器兜底）

## 故障排查

| 现象 | 处理 |
|---|---|
| 提示"链路已在运行" | 先 `--stop` 或 `--restart`（防 9876 端口冲突） |
| `[离线]` / `is_online: false` | 检查手柄开机没、接收器灯是否常亮；不行就 `--restart` |
| 手柄怎么按都没反应 | 手柄关机不会触发离线（xpad 驱动限制），先看接收器灯，`--restart` 采集器 |
| 启动失败 | 看 `log/gamepad_input.log` 和 `log/gamepad_capture.log` |

## 已知边界

- 手柄关机时 joydev 不上报事件，帧保持最后状态（不会自动判离线）；只有拔接收器或杀采集器才发 `connected=False`
- 采集器只认 `/dev/input/js0`；多个 js 设备时用 `ls /dev/input/js*` 确认

## 文件位置

- 脚本：`scripts/bringup/start_gamepad.sh`（本说明旁边）
- 采集器/监视器：`src/Management/engibot_input/gamepad/tools/`
- ROS 节点：`src/Management/engibot_input/gamepad/src/gamepad_node.cpp`（可执行名 `gamepad_input`）
- launch：`src/Management/engibot_input/launch/input_test.launch.py`（`ros2 launch engibot_input input_test.launch.py`，与脚本等价的前台版）
