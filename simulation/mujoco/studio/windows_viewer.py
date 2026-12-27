"""Windows Filament display for the WSL K2 simulation. No local physics steps."""

from collections import deque
import json
import os
import sys
import threading
import time

from preview_model import OUTPUT, live_xml

sys.path.insert(0, str(OUTPUT / "win-packages"))

import mujoco
from mujoco.studio import app, launch_native, viewer_protocol
import numpy as np


def state_indices(model, label):
    """Map snapshot.hpp's named joint coordinates into the display model's order."""
    fields, *rows = label.split("|")
    if fields != "time,qpos,qvel" or len(rows) != model.njnt:
        raise ValueError("快照与 K2 模型的关节数量不一致")
    if model.joint(0).name != "chassis_free_joint" or model.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("首个关节必须是底盘自由关节")
    indices = np.full(model.nq + model.nv, -1, dtype=int)
    for row in rows:
        name, kind, qpos, dof = row.split(":")
        joint = model.joint(name)
        kind, qpos, dof = int(kind), int(qpos), int(dof)
        if kind != model.jnt_type[joint.id] or kind not in (
            mujoco.mjtJoint.mjJNT_FREE, mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE
        ):
            raise ValueError(f"关节类型不一致：{name}")
        free = kind == mujoco.mjtJoint.mjJNT_FREE
        for start, src, size, offset, limit in (
            (model.jnt_qposadr[joint.id], qpos, 7 if free else 1, 0, model.nq),
            (model.jnt_dofadr[joint.id], dof, 6 if free else 1, model.nq, model.nv),
        ):
            if src < 0 or src + size > limit:
                raise ValueError(f"快照索引越界：{name}")
            indices[offset + start:offset + start + size] = offset + src + np.arange(size)
    if not np.array_equal(np.sort(indices), np.arange(len(indices))):
        raise ValueError("快照有缺失或重复的关节坐标")
    return indices + 1  # data[0] is simulation time.


def interpolate_state(a, b, weight):
    state = a + weight * (b - a)
    # Normalized shortest-arc interpolation handles q and -q at the same pose.
    if np.dot(a[3:7], b[3:7]) < 0:
        state[3:7] = (1 - weight) * a[3:7] - weight * b[3:7]
    state[3:7] /= np.linalg.norm(state[3:7])
    return state


class Stream:
    def __init__(self, model):
        self.model = model
        self.frames = deque(maxlen=8)
        self.keyboard_status = ("WAITING", None)
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.error = None

    def read(self):
        try:
            # Use our own file object so a blocked read never holds sys.stdin at shutdown.
            with os.fdopen(os.dup(0), encoding="utf-8") as pipe:
                indices = state_indices(self.model, pipe.readline().strip())
                for line in pipe:
                    self.push(time.monotonic(), indices, json.loads(line))
        except Exception as error:
            self.error = error
        finally:
            self.done.set()

    def push(self, now, indices, values):
        # Use the newest input acknowledgement without the pose interpolation delay.
        if isinstance(values, dict):
            reason, armed = values["keyboard"]
            self.keyboard_status = reason, armed
            values = values["state"]
        raw = np.asarray(values, dtype=float)
        if raw.shape != (len(indices) + 1,) or not np.isfinite(raw).all():
            raise ValueError("快照长度或数值无效")
        state = raw[indices]
        # The free joint is first in the exported model. MuJoCo uses w,x,y,z.
        if abs(np.linalg.norm(state[3:7]) - 1) > 1e-4:
            raise ValueError("底盘四元数无效")
        with self.lock:
            if self.frames:
                last, sim_time, _ = self.frames[-1]
                if raw[0] <= sim_time or now - last > 0.1 or raw[0] - sim_time > 0.1:
                    self.frames.clear()
            self.frames.append((now, raw[0], state))

    def sample(self, now):
        # Delay by about one snapshot. Hold the last pose on a stall, never extrapolate.
        target = now - 0.015
        with self.lock:
            while len(self.frames) > 1 and self.frames[1][0] <= target:
                self.frames.popleft()
            if not self.frames:
                return None
            t0, s0, a = self.frames[0]
            if len(self.frames) == 1 or target <= t0:
                return s0, a
            t1, s1, b = self.frames[1]
        weight = (target - t0) / (t1 - t0)
        return s0 + weight * (s1 - s0), interpolate_state(a, b, weight)


def main(keyboard=False, suspension="rigid"):
    model = mujoco.MjModel.from_xml_path(str(live_xml(suspension)))
    model.vis.global_.cameraid = model.camera("k2").id
    data = mujoco.MjData(model)
    stream = Stream(model)
    threading.Thread(target=stream.read, daemon=True).start()
    # Studio 4.1.0's Python renderer requires a named target. This mode renders
    # on the GPU and presents the pixel buffer in Studio's native window.
    config = viewer_protocol.ViewerConfig(title="Engibot K2 | WSL", width=1280, height=720,
                                          gfx="opengl_headless")
    panels = app.Config(show_options=False, show_inspector=False)
    if keyboard:
        from keyboard import keyboard_app
        studio = keyboard_app(panels, stream)
    else:
        studio = app.App(panels)
    next_report = 0
    last_time = None
    last_change = time.monotonic()
    stalled = False
    # No SIM_PLUGINS: only the WSL controller manager advances simulation time.
    with launch_native.launch(config, plugins=[studio]) as handle:
        while handle.is_running() and not stream.done.is_set():
            now = time.monotonic()
            frame = stream.sample(now)
            if frame is not None:
                data.time, state = frame
                data.qpos[:] = state[:model.nq]
                data.qvel[:] = state[model.nq:]
                if data.time != last_time:
                    last_time, last_change = data.time, now
                    if keyboard:
                        studio.last_change = now
                if now >= next_report and not stalled:
                    print(f"K2 | t={data.time:.3f} s | x={data.qpos[0]:.3f} y={data.qpos[1]:.3f}")
                    next_report = now + 5
            if (now - last_change > 0.5) != stalled:
                stalled = not stalled
                print("K2 | waiting for simulation state" if stalled else "K2 | live")
            mujoco.mj_forward(model, data)
            current, _ = handle.sync(model, data)
            if current is not model:
                break
            time.sleep(max(0, now + 1 / 60 - time.monotonic()))
    if stream.error:
        raise stream.error


if __name__ == "__main__":
    main("--keyboard" in sys.argv, "gas" if "--gas" in sys.argv else "rigid")
