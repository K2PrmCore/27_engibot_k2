# engibot_manager

## 当前操作

- 底盘只接收 dummy_link 车体系速度。ET08 在 SA=2、SC 任一合法档用右杆平移、左杆 Y 转向、左杆 X 转云台。Gamepad 左杆平移，按下左、右摇杆分别正转、反转，同时按下抵消，LB/RB 转云台。转向上限 2 rad/s，接管前须释放转向按键。
- 云台首次选中才分配授权。回中或切出手动后保持当前位置，撤权和离线仍失能。
- arm_tracking_mode 默认 cartesian。joint_follow 在已授权、持有臂手动权且选中遥操作时禁止因主设备回中被另一源接管。Manager 不消费从臂帧，等待从臂时也保留主设备。切回 cartesian、hold 或切出臂遥操作后恢复普通仲裁。SD 撤权、B 和离线优先。合法切源保留模式，重新授权后由臂上层等待切入后新帧。

- Input packages: `src/Management/input` (`engibot_input`) publishes raw topics
  `/input/gamepad/raw` and `/input/et08/raw` (keyboard source retained but
  temporarily disconnected).
- Interface package: `src/RosInterface/input_interface` defines
  `GamepadInput.msg` (including `disable_seq`), `Et08Input.msg` (legacy
  `rocker_*` fields plus appended `receiver_session` and `disable_seq`),
  `KeyboardInput.msg`, `OperatorCommand.msg`, and `EnableCommand.msg` (exactly
  `session`, `sequence`, `swerve_epoch`, `gimbal_epoch`, `arm_epoch`,
  `gantry_epoch`; no motion, control mode or gamepad information). Its header-only
  `include/input_interface/command_constants.hpp` is the single C++
  source for the `OperatorCommand` intent codes (`kArmLock`/`kArmGravity`/`kArmTeleop`) and
  the exact integer limit `kMaxExactInteger` (`2^53-1`).
- Manager keeps the original `kArm*` names via `using` and
  `kMaxChannelEpoch` as a legacy alias of the shared exact integer limit.
  `operator_command` imports the same names; `manager_node.cpp` and
  `operator_command.hpp` compare them with the generated
  `OperatorCommand::ARM_*` constants at compile time. Intent
  numbers, protocol rules and arbitration are unchanged; `OperatorCommand`
  carries the four channel epochs plus the new gantry fields
  (`gantry_manual_control`, `gantry_vx_ratio`, `gantry_vy_ratio`), while
  `EnableCommand` still has exactly its six fields (`session`, `sequence`,
  `swerve_epoch`, `gimbal_epoch`, `arm_epoch`, `gantry_epoch`) with no motion.
- Manager: subscribes `/input/gamepad/raw` and `/input/et08/raw`, expires each
  source heartbeat after 200 ms on `steady_clock`, arbitrates at 50 Hz, and from
  one `core_.update(now)` snapshot publishes two topics every 20 ms with
  reliable/volatile depth 1: `/robot/command` (`OperatorCommand`, subscribed by
  upper controllers only) and `/robot/enable` (`EnableCommand`, subscribed by
  the four MIT lower controllers only). Enable is published first so a
  revocation is not blocked behind the motion path. Both messages use
  `dummy_link` and `base_link` twist frame ids where applicable and the
  manager does not split into the old nine topics or touch actuators.
  `source_priority` defaults to `['gamepad', 'et08']`; only unique
  `gamepad`/`et08` entries are accepted.
- Published frame counters: every frame increments `sequence` (starts at 1);
  both streams share the output sequence from the same snapshot, but each
  receiver validates its own sequence independently and never requires the two
  stream sequences to be equal. `header.frame_id` is
  `engibot_manager/<positive steady-clock ns session>`; `EnableCommand.session`
  is the same positive session. `OperatorCommand` removed `actuation_enabled`
  and `enable_epoch` and now has `swerve_epoch`, `gimbal_epoch`, `arm_epoch`,
  `gantry_epoch`; both messages receive `gantry_epoch` from the same
  `OperatorOutput` snapshot. On `/robot/command`, zero means no executable
  reference for that channel and the upper controller clears its chain
  reference slots to NaN; on `/robot/enable`, zero revokes that channel's motor
  authorization. Positive values are exact integers in `[1, 2^53-1]`. Each
  channel has independent state and is allocated by `EpochAllocator`
  (`max(steady_clock microseconds, last + 1)` floor); overflow fails closed and
  disarms. Swerve gets a nonzero epoch only while globally authorized
  and selected. The arm always has a nonzero `arm_epoch` while globally
  authorized, even when not manually selected, so the upper arm can still emit
  an idle lock reference. Its selection is tracked for the whole `SA=1` group
  (including the centered-handover wait and `SC=3` gantry): switching `SC=1/2`
  (teleop/gravity) and `SC=3` (gantry) under the same `SA=1` keeps `arm_epoch`
  nonzero and unchanged, avoiding the lower arm's epoch-change disable tick;
  real leaving `SA=1` and returning (including hidden deselect/reselect between
  two updates) still allocates a new `arm_epoch` as before, and gamepad rules
  are unchanged. Gantry starts at 0 on each new global authorization and
  allocates an independent nonzero `gantry_epoch` only when ET08 explicitly
  selects it (`SA=1`, `SC=3`) and the centering condition passes; it never
  copies arm/swerve/gimbal epochs. Once authorized, manual exit, re-entry and
  `SA=2` under the same global authorization keep that `gantry_epoch` nonzero
  (the resolver then reports Lock when `gantry_manual_control=false`);
  `gantry_manual_control` is not a continuous enable condition. SD2, timeout,
  offline/link loss, source switch, revocation, disable events and epoch
  overflow fail closed and clear all four epochs to 0; re-authorization must
  explicitly select gantry again to allocate a new generation. Old commands
  cannot re-take control because sequence and per-channel generation validation
  in both receivers are unchanged. Gantry is allocated independently and never
  copied from arm, swerve or gimbal. Swerve allocates a new epoch on
  global authorization changes, manager restart (normal same-machine monotonic
  clock) and subsystem deselect/reselect under the same global authorization
  (also when the intermediate zero tick was not observed); no channel epoch
  changes every tick or on ordinary speed changes. Revocation clears all four
  channel epochs to 0. Channel epochs are reference generations, not motor
  authorization; motors only read `/robot/enable`.
- Clock assumption for epoch allocation: same-machine Linux
  `steady_clock`/`CLOCK_MONOTONIC` microseconds is nonzero, never goes backwards
  and continues increasing across process restarts, so normal restarts allocate
  strictly newer generations; it resets on reboot, so cross-reboot uniqueness
  is not guaranteed. Values above `2^53-1` or an overflowing clock fail closed.
  Epoch values stay exact through chain `double` reference interfaces.
- ET08 mapping defaults match `27_engibot_ref` actual `robot_input.yaml`: range
  671, deadband 0.06, chassis max 3/3 m/s signs -1/-1, gimbal yaw 2 rad/s sign
  +1, arm 0.2 m/s and wz 0.5 rad/s signs +1, and SA/SC/SD switch codes 1/2/3;
  TELEOP maps to `ARM_TELEOP`. ET08 mapping defaults and release-then-enable
  behavior are preserved.
- `OperatorCommand.arm_mode` uses operator-intent codes (`ARM_LOCK=0`,
  `ARM_GRAVITY=1`, `ARM_TELEOP=2`, `ARM_JOINT_FOLLOW=3`); they are not arm execution-mode
  encodings. The upper arm controller maps intent plus
  `arm_manual_control` to the shared robot chain execution-mode constants:
  unselected -> 4 (idle lock), manual `ARM_LOCK` -> 3 (manual lock),
  `ARM_GRAVITY` -> 1 (gravity), `ARM_TELEOP` -> 2 (tracking). `arm_epoch=0`
  makes the upper arm controller clear its reference slots to NaN; it does not
  write `execution_mode=0`, which is only an explicit release encoding and is
  not guaranteed to be sent. Under a valid authorization, a missing or expired
  upper reference follows the lower arm state machine; lower motor revocation
  is independent through `/robot/enable`.

## ET08 Gantry mapping and arm/gantry handover

Only inside an effective ET08 global authorization (online, `SD=1`, armed and
selected), the ET08 `SA=1` three-position `SC` selector maps as follows:

- `SC=1`: arm teleop as before (`arm_manual_control=true`, `ARM_TELEOP`,
  right/left stick arm twist); gantry is not manual, ratios are zero and its
  mode is Lock if it was already authorized or Disabled if `gantry_epoch=0`.
- `SC=2`: arm gravity as before (`arm_manual_control=true`, `ARM_GRAVITY`);
  gantry not manual, ratios zero, same Lock/Disabled rule.
- `SC=3` (center): gantry manual control: `gantry_manual_control=true`,
  `arm_manual_control=false`, `arm_mode=ARM_LOCK` and all arm motion fields
  zero (arm goes idle lock with unchanged `arm_epoch`); gantry ratios come from
  the right stick. Only explicit `SC=3` can select gantry; invalid `SC` (not
  1/2/3) never defaults to gantry and keeps the legacy arm lock behavior with
  zero motion.
- `SA=2` keeps original chassis/gimbal logic and arm idle lock; gantry is not
  manual and, if previously authorized, keeps its nonzero `gantry_epoch` as
  Lock with zero ratios.
- `SA=3` and `SD=3` are ET08 offline states (the decoder publishes
  `is_online=false`), so they cannot select or move gantry; `SB` is unused
  (broken). `SD=2` release/`SD=1` enable arbitration is unchanged.

Gantry ratios reuse the original ET08 normalization (raw count range 671,
deadband 0.06) and are dimensionless in `[-1, 1]`: `right_stick.y` (vertical)
maps to `gantry_vx_ratio`, `right_stick.x` (horizontal) maps to
`gantry_vy_ratio`, positive sign like the arm mapping; the left stick never
maps to gantry. Manager does not define physical velocity, units or a speed
limit for gantry and does not borrow arm speeds; the user's upper Gantry layer
multiplies each ratio by that axis' physical velocity limit. Gamepad and
keyboard never bind gantry: gamepad keeps its original three-channel mapping
(gantry false/0), and the dormant keyboard path keeps its original behavior
(its `SA=1 SC=3` key still maps to its legacy arm manual lock, not gantry).

Arm/gantry manual handover needs stick return-to-center takeover so residual
stick deflection while flipping between arm teleop/gravity and gantry cannot
drive the new channel; this reuses `sticks_neutral` and the original
authorization centered-release/enable mechanism. Selection changes are observed
on every received ET08 frame, including intermediate gears passed between two
Manager updates (for example `SC=1 -> SC=3 -> SC=2`, or arm/gantry frames
between two updates ending on either side). While a handover involving gantry
has not observed neutral in the current arm/gantry mode:

- arm is idle-locked (`arm_manual_control=false`, `arm_mode=ARM_LOCK`, all arm
  motion fields zero) with its nonzero `arm_epoch` preserved, including during
  arm-centered or gantry-centered wait;
- gantry has `gantry_manual_control=false` and zero ratios; it keeps its
  previous nonzero `gantry_epoch` (Lock) if already authorized, or stays
  `gantry_epoch=0` (Disabled) if never selected;
- no arm/gantry motion is published, global authorization (`armed`) is not
  cleared, and no artificial delay is used. Only a neutral frame observed in
  the current arm/gantry mode clears the wait and permits the new action in
  that mode (the same neutral frame can allocate `gantry_epoch` when gantry is
  selected for the first time).

`SA=2` chassis/gimbal and gamepad keep their original behavior and are not
gated by this wait. SD2 release/disable events, timeout/offline gaps and source
switches reset the wait state (and fail closed as above). Actual gantry output
still depends on the user's Gantry controller; Manager only publishes the
requested ratios/mode intent. When the resolver reports Lock, the expected
lower Gantry behavior is to latch valid X/Y feedback on the first tick entering
Lock and command target velocity 0; the independent `locking_kp`/`locking_kd`
remain unset/commented in the gain YAML, so until calibrated Manager/documentation
does not claim it can hold position. Gantry controller sources/YAML were not
modified here.

## Online heartbeat, activity and authorization

The three states are explicit and independent:

- Online: the source published an online frame within the last 200 ms.
- Active: a real operation happened within `idle_timeout_s` (default 0.5,
  runtime adjustable). For gamepad, holding a stick beyond the radial deadzone,
  a trigger, or any valid button (including A/B) refreshes activity; static
  neutral heartbeats, sub-deadzone stick noise, duplicates and the first frame
  do not. ET08 still uses stick deflection, a real SA/SC/SD switch edge, or a
  disable-event change while ET08 is selected.
- Authorized: the selected source completed its explicit enable rule while
  selected. Authorization is never inferred from a heartbeat, old state, or
  another source's enable event.

## Gamepad protocol, mapping and authorization

Gamepad frames arrive from `gamepad_input` after UDP session/sequence/freshness
validation. `GamepadInput` carries raw XInput state plus `is_online`,
`receiver_session`, `session`, `sequence`, and persistent `disable_seq`.
Manager ignores stale/out-of-order and duplicate same-session packets
completely: receiver heartbeat duplicates never refresh liveness, activity,
state, or button edges, so a stale receiver heartbeat cannot keep a source
alive beyond 200 ms from the last new source sequence. Lower sequences are
rejected; lower `disable_seq` on a new sequence fails closed. Ordinary sequence
gaps are accepted (one lost frame without a disable event does not stop an
authorized moving source). `receiver_session` or sender `session` changes,
offline frames, and >200 ms gaps are authorization gaps: they revoke old
authorization and baseline the current `disable_seq`, `sequence`, and buttons
without replaying old enable/disable events (manager restart/receiver restart/
initial first frame included). Quick disconnect/reconnect inside 200 ms still
revokes because the Windows sender increments `disable_seq` at the
connected -> disconnected transition and every later reconnect frame carries
it.

### Mapping (all three manual controls simultaneously)

Every authorized gamepad frame sets `swerve_manual_control = true`,
`gimbal_manual_control = true`, `arm_manual_control = true`,
and `arm_mode = TELEOP (2)` in one
`OperatorCommand` snapshot using the same `sequence`; the Swerve/Gimbal/Arm
channel epochs are nonzero and stable while that authorization lasts, while
`gantry_manual_control` stays false and `gantry_epoch` stays 0 because gamepad
does not bind gantry selection. The gamepad branch is independent of ET08 `sa`
either/or mode selection.

- Left stick (XInput raw full scale 32767, radial deadzone 0.06, linear
  rescale, 2D magnitude <= 1): `chassis_vx = LY * 3.0 m/s`,
  `chassis_vy = -LX * 3.0 m/s`, `chassis_wz = (LEFT_THUMB - RIGHT_THUMB) * 2 rad/s`. Up is +Y (forward/right
  maps to vx/right). Combined speed magnitude is at most 3 m/s; the ET08 671
  range is never used for gamepad.
- Right stick (same radial deadzone/rescale, magnitude <=1): `arm_vx = RY *
  0.2 m/s`, `arm_vy = -RX * 0.2 m/s`, both in `base_link` (arm_twist
  `frame_id=base_link`).
- Triggers are normalized separately (`raw / 255`, linear, no steps or
  nonlinear curve): `arm_vz = (RT - LT) * 0.2 m/s` (+RT up/-LT down; opposite
  triggers cancel).
- LB/RB: `gimbal_yaw_rate = (LB - RB) * 2.0 rad/s` (LB left positive, RB
  right negative, both cancel); only single-axis yaw velocity is published.
- D-pad left/right: `arm_wz = (DpadLeft - DpadRight) * 0.5 rad/s` (yaw left
  positive/right negative, both cancel).
- D-pad up/down: tip pitch (`arm_wy`) at 0.5 rad/s; base_link uses right-hand
  rule (+Y pitches the tip down), so D-pad up (tip up) is `-0.5 rad/s` and
  down is `+0.5 rad/s`; both cancel.
- X/Y roll: `arm_wx = (X - Y) * 0.5 rad/s` (X positive/Y negative, both cancel).
- Missing angular parameters are filled: `arm_max_wx = arm_max_wy = 0.5 rad/s`
  alongside existing `arm_max_wz = 0.5 rad/s`; defaults for chassis 3 m/s, arm
  0.2 m/s, gimbal 2 rad/s are preserved.

Returning all controls to center immediately publishes zero motion requests
while retaining all three legacy manual flags, TELEOP and the same
channel epochs (gamepad leaves gantry unselected with epoch 0); the arm remains
TELEOP/Tracking with its target held by the chain controllers.

### A/B and authorization

- A while neutral enables once; neutral means both sticks inside the radial
  deadzone, triggers 0, LB/RB/X/Y/D-pad/LEFT_THUMB/RIGHT_THUMB 0, and B not pressed (A itself is
  excluded). No key timing/order is required; first selection still emits one
  disarmed neutral switch tick and keeps the fresh A request for the next 50 Hz
  tick. A pressed while non-neutral is rejected and must be pressed freshly
  after centering. Holding A does not reauthorize or bump any channel epoch.
- B has priority over A in the same frame, latches a disable event across
  ticks even if released before the tick, and is also checked as a level every
  tick. Source-side `disable_seq` increments at each connected B press edge and
  each connected -> disconnected transition; it is copied into every later frame
  even after B release and reconnect. A B-press frame or disconnect frame lost
  in UDP/ROS therefore still revokes authorization on the next surviving frame,
  while an ordinary lost frame (unchanged `disable_seq`) does not stop motion.
  A `disable_seq` change has priority over a simultaneous A edge and clears
  motion, authorization and all four channel epochs (including `gantry_epoch`)
  on the next tick (disarmed neutral). After any disable/disconnect a fresh neutral A press is required;
  held A is not an enable edge.
- Offline frame, 200 ms heartbeat timeout, `receiver_session` or sender session
  change, source switch, and manager restart revoke old authorization/pending
  events. An A held in the new baseline or old packet is never replayed; press
  A again on neutral. A pressed on an unselected source is not cached later.
  Duplicate/stale receiver heartbeat frames are ignored and never extend the
  200 ms liveness window.

### Idle retention and source takeover

When an authorized online gamepad becomes idle for more than `idle_timeout_s`
(default 0.5 s) it stops competing in active priority contention. If no other
active source takes over it retains source `gamepad`, authorization, 
TELEOP modes, manual flags and channel epochs (gamepad leaves gantry
unselected with epoch 0), publishing a zero-velocity heartbeat every 50 Hz; motion
resumes without pressing A. If another online
active source exists (for example active ET08), that source takes over by
priority rules, the switch tick is a disarmed neutral frame, and both old
authorizations are revoked; returning to gamepad requires a fresh A press.
Continuous held sticks/buttons keep the gamepad active so it does not yield.

## ET08 authorization (release-then-enable)

`Et08Input` carries a nonzero `receiver_session` (input node start and device
reset/reopen generation generated from the same-machine steady clock) and a
persistent `disable_seq` (incremented once per usable -> disabled edge, not per
heartbeat; transient tolerated FRAME_LOST does not increment it while FAILSAFE,
sustained FRAME_LOST, timeout, SD2/invalid switch, and reset-from-usable do).
`receiver_session == 0` fails closed and never authorizes; a lower old-session
frame is ignored completely. Manager treats a session change, offline frame,
or >200 ms gap as a new baseline: it revokes old ET08 authorization/release
state and never replays old enable/disable events. Within one session a changed
`disable_seq` revokes arm/release state even when the arrived frame is already
SD1 (for example a dropped/overwritten SD2 frame), forces the next Manager tick
to emit a disarmed neutral frame, and survives any number of subsequent SD1
frames received before that same tick. Re-authorization requires a fresh
centered SD2 release followed by a valid SD1 enable and allocates new channel
generations; temporary/old neutral SD2 readings are never used as release.
Under one global authorization, ET08 `SA` selection controls channel epochs
independently: `SA=2` allocates/keeps swerve and gimbal epochs while the
unselected arm keeps its own nonzero idle-lock epoch; `SA=1` selects the arm
group (including the centered-handover wait and `SC=3` gantry): swerve drops to 0 and a previously authorized gimbal holds position, arm stays manually lockable/teleop/gravity with the same `arm_epoch`
across `SC=1/2 <-> SC=3`, and the arm epoch stays nonzero during manual exit
for the upper `execution_mode=4` idle lock. Real leaving `SA=1` and returning
(or hidden deselect/reselect between updates) allocates a new `arm_epoch`; the
lower arm's existing epoch-change safety logic is unchanged. Gantry starts at
0 for each global authorization and gets its own independent nonzero
`gantry_epoch` only on explicit centered `SA=1 SC=3` selection; once granted
it stays nonzero across manual exit, re-entry and `SA=2` under the same global
authorization and never borrows another channel's epoch. Gantry uses its own
`ChannelEpochState` for that generation; `gantry_manual_control` is only the
manual/Lock vs Velocity intent, not the authorization lifetime. All fail-closed
paths (SD2, timeout, offline, source switch, disable event, revocation, epoch
overflow) clear it to 0, so re-authorization must explicitly select gantry
again to receive a new generation. ET08A `SA` and `SD` are both two-position
switches; `et08_decoder.cpp` treats center value 3 on either switch as offline,
so `SA=3` and `SD=3` cannot select gantry or guarantee an arm idle-lock path;
Manager's unselected raw `sa=3` branch is only reachable with an artificially
injected `online=true` frame, not a third physical gear. Arm and Gantry manual
control are independent mutually exclusive modules: a conflicting selection
rejects both manual selections, zeroes their motion and keeps the arm
idle-lock epoch. Gantry's mapping, ratios, handover timing and Lock/Disabled
behavior are described in the ET08 Gantry section above. Repeated SD2
heartbeats with unchanged `disable_seq` do not re-trigger the event and release
normally. An unselected ET08 cannot interrupt the active gamepad or keyboard
source. Counter rollback fails closed without rolling back the baseline.

The `Et08Input.msg` definition changed by appending fields, so old and new
endpoints are incompatible: rebuild the interface and all consumers and restart
the related packages together.

## Keyboard temporarily disconnected

Keyboard startup (launch), manager subscription, authorization fallback in
`choose_source`, and priority validation/default are temporarily disconnected;
only gamepad and ET08 may arbitrate. `keyboard_input`/`KeyboardMapper`,
`KeyboardRaw`, `receive_keyboard`, and the dormant manager keyboard
branch are retained in source so keyboard can be restored later by re-adding
its subscription, priority entry, fallback, and launch startup.

## Publisher restart and epoch protocol

- Gamepad protocol/session sequencing, persistent `disable_seq` events, and
  receiver-session changes are handled as above; normal single-frame loss does
  not disable, persistent B/disconnect events and source gaps clear
  authorization even inside 200 ms, and duplicate heartbeats do not refresh
  liveness. The first frame of a gap/restart baselines sequence, `disable_seq`,
  and buttons instead of replaying old events. An ET08 input node/device restart
  changes `receiver_session`, so its first online frame revokes old
  authorization even if the initial offline publication was lost; a switch edge
  plus fresh centered SD2 release and SD1 enable are still required. An ET08
  timeout edge increments `disable_seq` even if the next online frame directly
  overwrites the offline publication.
- Channel generations: the four channel states (Swerve, Gimbal, Arm, Gantry)
  are independent. Global authorization change, manager restart under the
  normal monotonic clock, and subsystem deselect/reselect under the same global
  authorization allocate a new generation; revocation returns that channel to
  0. Swerve is nonzero only while globally authorized and selected.
  `arm_epoch` is nonzero whenever globally authorized so the unselected arm
  still receives an idle lock reference; its selection is tracked per whole
  `SA=1` group so `SC=1/2 <-> SC=3` and handover wait keep the same arm epoch,
  while real leave/re-entry allocates a new one. Gantry allocates its own
  `EpochAllocator` generation only on explicit centered `SA=1 SC=3` selection
  and retains it nonzero across manual exit/re-entry/`SA=2` under the same
  global authorization (Lock when not manual), never copying arm or
  swerve/gimbal generations; fail-closed revocation clears it to 0 and
  re-authorization requires explicit selection again. Arm and gantry manual
  control are mutually exclusive; a conflicting selection is rejected with
  zeroed motion while keeping the arm idle-lock epoch. No per-tick or ordinary
  speed-based epoch change. `EpochAllocator` combines same-machine monotonic
  microseconds with a last+1 floor and rejects values above `2^53-1`; overflow
  disarms and publishes a neutral frame.
- Two consumers with independent sequence baselines and validation:
  - Upper controllers subscribe `/robot/command` through
    `operator_command::OperatorCommandReceiver`/`CommandCache`. Malformed,
    duplicate/out-of-order, old-session and invalid-mode/non-finite frames are
    rejected without refreshing; the new gantry contract additionally rejects
    non-finite/out-of-`[-1,1]` ratios, simultaneous `arm_manual_control` and
    `gantry_manual_control`, non-manual gantry with nonzero ratios, and
    non-manual arm with nonzero arm twist. A newer session resets the sequence
    baseline but cannot reuse old channel generations. A valid new
    session/sequence with an out-of-range (`> 2^53-1`) or withdrawn old channel
    generation clears the snapshot immediately (`Revoked`). Channel epoch 0
    makes the corresponding `resolve_*` disabled so no executable upper
    reference is emitted; `resolve_gantry_mode` returns `Disabled` for invalid
    or zero epoch, `Lock` for valid nonzero epoch with
    `gantry_manual_control=false`, and `Velocity` with manual control; the
    upper arm controller clears its chain reference slots to NaN instead of
    writing `execution_mode=0`. Upper controllers forward their channel epoch
    into the existing chain `enable_epoch` reference slot with exact integer
    conversion. `/robot/enable` still carries only the four epochs, never
    motion/ratio fields.
  - Four MIT lower channels subscribe `/robot/enable` through
    `operator_command::EnableReceiver`/`EnableCache` (topic parameter
    `enable_topic`, default `/robot/enable`; `command_timeout_s` checks formal
    topic freshness, meaning manager authorization freshness through the
    receiver). `enable_timeout_s` is not one shared confirmation timeout: arm
    and gimbal MIT use it as the timeout waiting for motor enable
    acknowledgment, while swerve MIT has no independent acknowledgment timeout.
    `read_epoch(now, timeout_s)` returns 0 when missing, stale, revoked, malformed
    or mismatched.
    Duplicate/old-session/old-sequence frames are rejected without extending
    freshness; repeated same-generation heartbeats refresh; a valid identity
    with an invalid or
    previously withdrawn epoch revokes immediately; old generations cannot be
    replayed after a 0 message. The lower independently requires fresh nonzero
    authorization equal to its reference-slot epoch before any nonzero motor
    enable. Missing/stale/revoked/epoch-change clears old outputs and caches
    even if the upper sends no release frame; on an epoch boundary the same-cycle
    slot is dropped and the axis disabled, preventing old-auth+new-ref,
    new-auth+old-ref or old target reuse. Local timeout/fault handling is kept.
    Both caches use their own by-value `ChannelStreamCache` for identity and
    four-channel generation validation (Swerve, Gimbal, Arm, Gantry), so the
    streams remain independent while rejecting duplicate same-sequence frames
    without extending `is_fresh` / `read_epoch` timeouts. `gantry_epoch` is
    published on both `/robot/command` and `/robot/enable` from the same
    `OperatorOutput` snapshot and follows the same 0-revoke, exact bound,
    replay and session rules.
- Arm robot chain adds a 15th reference slot `execution_mode` (index 14) after
  the original 14 slots; the shared slot layout and execution-mode constants in
  `core/arm/arm_mit_controller/include/arm_mit_controller/arm_reference.hpp`
  define 0=release, 1=gravity, 2=tracking, 3=manual lock, 4=idle lock when not
  manually selected (preserving selection-switch fault-clear semantics). The
  interface constants (`joint_count`, `sync_reference_sequence=-1`,
  `max_reference_sequence`) live in
  `src/RosInterface/arm_controller_interface/include/arm_controller_interface/arm_constants.hpp`;
  the old `arm_controller_interface/arm_reference.hpp` remains as a
  forwarding header. The upper arm writes `reference_sequence` starting from 1
  and uses -1 as the resynchronization request; with no new reference it clears
  the slots to NaN instead of writing `execution_mode=0`, which is only an
  explicit release encoding. Swerve keeps 10 slots with
  its eight fixed joint names centralized in
  `core/swerve/swerve_mit_controller/include/swerve_mit_controller/swerve_reference.hpp`
  as `joint_names`; chassis base parameters live in
  `core/swerve/swerve_mpc_controller/config/swerve_mpc_controller.yaml` and
  `core/swerve/swerve_mit_controller/config/swerve_mit_controller.yaml`.
  Gimbal keeps 5 slots. Their `enable_epoch` chain slot carries the
  corresponding manager channel epoch.
- New and old message definitions are incompatible. Because `OperatorCommand`
  changed fields and `EnableCommand` is new, rebuild
  `input_interface` and all consumers with a clean CMake cache and
  restart the related packages together; old/new endpoints cannot run mixed.
  Controllers use only the formal robot chain; no fallback path exists.

## Runtime adjustment, build and manual run

`source_priority` and `idle_timeout_s` are runtime-adjustable. There is no
gantry parameter: ET08 `SA=1 SC=3` binds gantry selection in Manager, while
gamepad/keyboard do not; physical speed limits stay in the user's upper Gantry
layer which multiplies the dimensionless ratios. Gantry controller gains/YAML
were not changed here (`locking_kp`/`locking_kd` remain unset/commented).

Build and runtime parameter examples (for the owner to run):

```bash
source /opt/ros/humble/setup.bash
cd /home/k2tok3/myk/27_engibot_k2
colcon build --packages-select input_interface engibot_input engibot_manager operator_command \
  --cmake-clean-cache
source install/setup.bash
python3 -B src/Management/input/gamepad/tools/check_gamepad_offline.py
ros2 param set /engibot_manager source_priority "['et08', 'gamepad']"
ros2 param set /engibot_manager idle_timeout_s 0.8
```

Manual run points (only after user compile/device check):
`ros2 run engibot_input gamepad_input` (plus Windows capture script; see input
README for mirrored vs NAT address usage), `ros2 run engibot_input et08_input`,
`ros2 run engibot_manager engibot_manager_node`.

Gamepad workflow: press `A` once on neutral (first source-switch tick is
neutral with all channel epochs 0; next tick Swerve/Gimbal/Arm epochs become
nonzero and `/robot/enable` carries the same channel epochs; `gantry_epoch`
stays 0 because gamepad does not bind gantry), push
sticks/triggers/buttons to drive chassis
motion + arm TELEOP + gimbal yaw speed together, release to center for zero
motion while staying enabled/Tracking with unchanged epochs, press `B` to
disable immediately and clear all four epochs to 0 in both `/robot/command` and
`/robot/enable`, then press `A` fresh to re-enable with newer channel epochs.
Idle online retains authorization and epochs for 50 Hz zero heartbeats unless
another active source takes over. ET08 uses centered SD2 release then centered
SD1 enable; under the same authorization `SA=1 SC=3` selects gantry, `SC=1/2`
select arm teleop/gravity, and arm/gantry handovers require centering in the
current mode as described above. Inspect both `/robot/command` and
`/robot/enable` during verification, keeping in mind actual gantry motion still
depends on the user's Gantry controller.
