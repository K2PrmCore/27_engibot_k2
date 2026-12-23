# engibot_input

Independent raw input sources for Management.

- `gamepad_input`: POSIX UDP receiver for the Windows XInput capture script.
  Defaults: `topic=/input/gamepad/raw`, `bind_address=127.0.0.1`, `port=9876`,
  `peer_address=""`, `timeout_ms=200`. It validates the versioned 48-byte
  little-endian frame below, rejects malformed/duplicate/out-of-order/stale
  old-session packets, accepts sequence gaps (packet loss), tracks freshness on
  `steady_clock` (default 200 ms), publishes immediately on each accepted
  datagram plus a 50 Hz state/heartbeat, and publishes `is_online=false` with
  zeroed raw fields when disconnected or stale. `header.frame_id` is
  `gamepad`. `receiver_session` identifies the `gamepad_input` process start
  (steady-clock ns), `session` is the sender capture session, `sequence` is
  the sender datagram sequence, and `disable_seq` is the persistent source
  disable-event counter. Duplicate/stale receiver heartbeats are not new
  source packets and cannot refresh manager liveness. Reconnect/new session
  starts a fresh baseline and old enable/button events are not replayed; a
  same-session controller reconnect still carries the persisted `disable_seq`
  event and revokes authorization until a fresh neutral A press.
- `et08_input`: native termios2 serial reader (defaults `/dev/et08`, 100000 baud, 8E2)
  publishing `input_interface/msg/Et08Input` on `/input/et08/raw`.
  Decoder ported from `27_engibot_ref/ros2_ws/src/serial_driver` with source attribution:
  25-byte SBUS framing/header/end-byte/11-bit channel checks (SBUS has no CRC),
  sustained FRAME_LOST limit, immediate FAILSAFE output revocation, silence timeout
  (default 200 ms), and reconnect loop (default 500 ms). The decoder maps raw
  stick counts to internal right/left stick X/Y fields while `Et08Input.msg`
  keeps legacy `rocker_*` names and appends `uint64 receiver_session` and
  `uint64 disable_seq` at the end (the message definition changed, so old and
  new endpoints cannot mix; rebuild/restart the interface and all consumers).
  `receiver_session` is a nonzero same-machine steady-clock nanosecond value
  generated at node start and changed on every device reset/serial reopen;
  `disable_seq` starts at 0 and increments once on each usable -> disabled edge:
  SD1 -> SD2/invalid switch, FAILSAFE, sustained FRAME_LOST reaching its limit,
  timeout loss, or a reset from usable state. Repeated disabled/offline
  heartbeats and tolerated transient FRAME_LOST do not increment it. A timeout
  edge is detected on the next publication or next update even if the next
  online frame overwrites the offline state. `Et08Device::publish_snapshot()`
  returns the latest real sample (never an older replayed disable sample) plus
  the session and disable counter; `snapshot(now)` remains a pure read. The raw
  layer stays source-agnostic: `SC` center decodes to code 3, while `SA=3` or
  `SD=3` (switch center/offline) publishes `is_online=false`. Only Manager
  interprets authorized ET08 `SA=1 SC=3` as gantry manual control (with
  centered-handover takeover and Lock/Velocity/ratios semantics; see manager
  README); `SC=1/2` remain arm teleop/gravity and gamepad/keyboard never bind
  gantry. `SB` (broken) is carried but unused.
- `keyboard_input`: interactive TTY raw source publishing
  `input_interface/msg/KeyboardInput` on `/input/keyboard/raw`, 50 Hz online
  heartbeat, terminal restored on exit/exception. Heartbeat `is_online` is separate
  from the sticky `enabled` state and from manager authorization. Its source and
  executable are retained, but keyboard is temporarily disconnected from launch
  startup, manager subscription, authorization fallback, and priority (see
  manager README); running it manually currently has no consumer in
  `engibot_manager`.
  Keys: `e` enable (each press advances `enable_seq`), `x` disable/release and
  immediately clear all motion keys (`disable_seq`), `q` quit/offline;
  `0` none, `1` chassis MANUAL, `4/5/6` arm TELEOP/GRAVITY/LOCK;
  `w/s` right stick Y, `a/d` right stick X, `j/l` left stick X, `i/k` left stick Y.
  Motion keys expire after `key_timeout_ms` (default 100 ms).

## Input devices

`include/engibot_input/input_device_base.hpp` defines `InputDeviceBase<Raw>`.
Each source keeps its device header under `<source>/include/engibot_input/`.
A call to `snapshot(now)` takes a steady-clock time and returns a value.
It performs no I/O, consumes no event and leaves the last receive time unchanged.

| Device | State update | Snapshot type | Immediate publication |
| --- | --- | --- | --- |
| `Et08Device` | Decoded serial sample or reset | `Et08Sample`; publication carries `Et08PublishState` | Offline sample or serial error |
| `GamepadDevice` | UDP packet accepted by `GamepadStream` | `GamepadSnapshot` containing a `GamepadPacket` | Every accepted packet |
| `KeyboardDevice` | TTY key handled by `KeyboardMapper` or terminal disconnect | `KeyboardSnapshot` containing a `KeyboardRawState` | Key handling continues or terminal goes offline |

The nodes own I/O, the 20 ms heartbeat, ROS timestamps and publication. The
ET08 and gamepad nodes serialize updates, snapshots and publication with one
mutex per node. They capture receive time before taking that mutex and keep
blocking reads and thread joins outside it. Keyboard input and timer callbacks
run on the same thread. Source selection and authorization stay in the manager.
The ET08 node advances publication state with `Et08Device::publish_snapshot()`
so timeout edges update `disable_seq` and the published message carries the
latest real sample plus `receiver_session`/`disable_seq`; `snapshot()` remains a
pure read.

## Gamepad UDP frame (protocol version 2)

The Windows script sends one unicast datagram every 10 ms (100 Hz) using the
standard library only (`ctypes` + `XInputGetState`, trying `xinput1_4`,
`xinput1_3`, then `xinput9_1_0`). `GamepadSender` in `gamepad_protocol.py` is
the exact sender state machine used by `gamepad_capture.py` and offline tests.
Frame layout (all fields little-endian):

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 4 | magic `EGPB` (`0x42504745`) |
| 4 | 1 | version `2` |
| 5 | 1 | flags: bit 0 `connected`, bits 1..7 must be 0 |
| 6 | 1 | controller index `0..3` |
| 7 | 1 | reserved `0` |
| 8 | 8 | session: nonzero sender epoch ns, strictly increasing across restarts |
| 16 | 8 | sequence: nonzero, increments by 1 per datagram in the session |
| 24 | 8 | disable_seq: increments at each connected B press edge and each connected->disconnected transition; copied into every later frame |
| 32 | 2 | XInput `wButtons` mask (DPAD bits 0..3, START/BACK/THUMB bits 4..7, LB/RB bits 8..9, A/B/X/Y bits 12..15) |
| 34 | 1 | left trigger `0..255` |
| 35 | 1 | right trigger `0..255` |
| 36 | 2 | left stick X `int16` (`-32768..32767`) |
| 38 | 2 | left stick Y `int16` |
| 40 | 2 | right stick X `int16` |
| 42 | 2 | right stick Y `int16` |
| 44 | 4 | CRC32 (IEEE 802.3 / zlib) over bytes `0..43` |

The receiver rejects wrong length, magic, version, flags, controller index,
reserved byte, reserved button bits, zero session/sequence, and CRC mismatch.
`session` is the sender's `time.time_ns()` at startup; a lower session is an
old packet and is rejected, a higher session is a new capture session. Within
one session, `sequence` must strictly increase; duplicates and older sequences
are rejected without refreshing state/freshness, while an ordinary sequence
gap is accepted. The source remembers disable events in `disable_seq`: if the
only frame that sampled a B press is lost, or the disconnect frame is lost and
the controller reconnects inside 200 ms, every later frame still carries the
incremented counter and the consumer must revoke authorization. A normal lost
frame without a disable event does not change `disable_seq` and must not stop
an already enabled moving source. Startup/reconnect first frames baseline B
without replaying a stale press; `disable_seq` starts at 0 per sender process.
Receiver heartbeat messages repeat the last sequence and are not source
liveness; manager ignores duplicates/stale sequences rather than extending
freshness. The 50 Hz receiver heartbeat transitions to `is_online=false` after
the 200 ms source packet timeout.

## Windows capture script and WSL address usage

Script: `src/Management/input/gamepad/tools/gamepad_capture.py` (pure Python standard
library; shared protocol module `gamepad_protocol.py`). Windows examples:

```powershell
# Mirrored WSL networking (networkingMode=mirrored): default loopback works.
python \\wsl.localhost\Ubuntu-22.04\home\k2tok3\myk\27_engibot_k2\src\Management\input\gamepad\tools\gamepad_capture.py `
    --target 127.0.0.1 --port 9876 --controller 0
```

Default WSL NAT networking does not forward Windows localhost UDP to WSL
(WSL2 `localhostForwarding` only relays TCP). Find the WSL private IPv4 from
Windows and bind `gamepad_input` explicitly to that same local address:

```powershell
wsl.exe -d Ubuntu-22.04 -u k2tok3 hostname -I
# Example WSL private IP: 172.30.98.229
python \\wsl.localhost\Ubuntu-22.04\home\k2tok3\myk\27_engibot_k2\src\Management\input\gamepad\tools\gamepad_capture.py `
    --target 172.30.98.229 --port 9876 --controller 0
```

```bash
# WSL side for NAT; optionally lock the peer to the Windows host gateway.
ros2 run engibot_input gamepad_input --ros-args \
    -p bind_address:=172.30.98.229 -p port:=9876 \
    -p peer_address:=172.30.96.1
# Windows host address as seen by WSL: ip route show default | awk '{print $3}'
```

Address restrictions: the script accepts only loopback, RFC1918 private, or
IPv4 link-local targets and rejects public, multicast, broadcast, unspecified,
and hostname targets. `gamepad_input` defaults to loopback `127.0.0.1` and
refuses to bind `0.0.0.0`, broadcast, multicast, or public addresses; for NAT
bind only the WSL VM's private IPv4 (`hostname -I`). Optional `peer_address`
drops datagrams from any other IPv4 source. No public exposure is configured
by default and no firewall changes are made by this package.

## Offline protocol check and manual runs

No hardware, network, build, or ROS execution is needed for the pure checks.
`check_gamepad_offline.py` checks a fixed 48-byte version-2 protocol frame,
uses the actual `GamepadSender`/`encode_packet` source code to build frames,
drops the middle frame offline, and distinguishes:
normal single-frame loss (authorization continues), B-only frame loss
(`disable_seq` persists, revokes, requires fresh neutral A), lost disconnect
plus quick reconnect (persists disable, revokes), delivered disconnect, stale
receiver heartbeat non-liveness, and A re-authorization. The same offline
script checks the public `GamepadInput.msg`, `Et08Input.msg`,
`OperatorCommand.msg` (now including `gantry_manual_control`,
`gantry_vx_ratio`, `gantry_vy_ratio`) and `EnableCommand.msg` fields, and
exact source assertions for Manager/operator_command (including gantry field
validation and `GantryMode {Disabled, Velocity, Lock}`). ET08 and Manager node
field mappings, per-tick ET08 dropped-SD2/restart/same-cycle/unselected/timeout/
zero-session behavior, and the ManagerModel four-channel
`swerve_epoch`/`gimbal_epoch`/`arm_epoch`/`gantry_epoch` contract including
ordinary heartbeats, ordinary gamepad without gantry, deselection, same-tick
reselect, dropped disable frames, source switches, restart generations, and arm
idle-lock exit/reentry are covered. The offline Gantry model additionally
checks SA=1 SC=1/2/3 mapping, dimensionless right-stick axes/deadband/left-stick
isolation, invalid SC not defaulting to gantry, SA=3/SD=3 offline, first
centered selection/epoch allocation, arm/gantry neutral handover including
intermediate gears between updates, same-SA=1 arm epoch continuity and SA=2
gantry Lock retention, SD2/disable-event/timeout/source-switch revocation and
wait reset, no reuse of old generations on re-authorization, exact epoch upper
bound and overflow fail-closed:

```bash
python3 -B src/Management/input/gamepad/tools/check_gamepad_offline.py
```

Manual run entries (user terminals, not started by other terminals):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run engibot_input gamepad_input
# Optional ET08 raw source:
ros2 run engibot_input et08_input
# Retained keyboard source (currently not subscribed by engibot_manager):
ros2 run engibot_input keyboard_input
```
