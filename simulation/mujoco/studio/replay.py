"""Read a recorded K2 drive in Windows Studio. No ROS or control publishers."""

import argparse
from contextlib import closing
from functools import lru_cache
import json
import math
from pathlib import Path
import sqlite3
import time
import xml.etree.ElementTree as ET

from windows_viewer import (OUTPUT, app, interpolate_state, launch_native, mujoco, np,
                            state_indices, viewer_protocol)
from mujoco.studio.dear_imgui import dear_imgui as imgui


def open_recording(path):
    return sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)


def replay_model(db):
    path = OUTPUT / "rmuc_2027_live.xml"
    world = db.execute("SELECT value FROM metadata WHERE key='world'").fetchone()
    if not world or json.loads(world[0]) != "flat":
        return mujoco.MjModel.from_xml_path(str(path))
    # Keep the moving K2 and its cameras. The flat comparison has no arena.
    root = ET.parse(path).getroot()
    scene, assets = root.find("worldbody"), root.find("asset")
    for geom in scene.findall("geom"):
        scene.remove(geom)
    used = {g.get("mesh") for g in scene.iter("geom")}
    for mesh in assets.findall("mesh"):
        if mesh.get("name") not in used:
            assets.remove(mesh)
        else:
            mesh.set("file", str((path.parent / mesh.get("file")).resolve()))
    ET.SubElement(scene, "geom", type="plane", size="8 8 0.1", material="floor")
    root.find("statistic").set("center", "0 0 0.53")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Recording:
    def __init__(self, db, model):
        self.db = db
        meta = dict(db.execute("SELECT key, value FROM metadata WHERE key IN ('version','layout')"))
        if json.loads(meta.get("version", "null")) != 1 or "layout" not in meta:
            raise ValueError("驾驶记录版本不支持或缺少快照布局")
        self.indices = state_indices(model, json.loads(meta["layout"]))
        # Only index times and row ids. Pose storage stays on disk even for long drives.
        rows = db.execute("SELECT id, t FROM frames ORDER BY id")
        index = np.fromiter(rows, dtype=[("id", "i8"), ("t", "f8")])
        if not len(index):
            raise ValueError("驾驶记录没有可用的整车快照")
        self.ids, self.times = index["id"], index["t"]
        # Recorder starts a new file on reset and removes duplicate snapshots.
        if not np.isfinite(self.times).all() or (np.diff(self.times) <= 0).any():
            raise ValueError("驾驶记录的时间戳无效")
        self.elapsed = self.times - self.times[0]
        self.duration = float(self.elapsed[-1])
        self.frame = lru_cache(maxsize=8)(self._read)
        self.key_labels = []
        key_times = []
        for stamp, keys, reason in db.execute("SELECT t, keys, reason FROM keyboard ORDER BY id"):
            key_times.append(stamp)
            self.key_labels.append("Offline" if reason else keys or "-")
        self.key_times = np.asarray(key_times) - self.times[0]

    def keys_at(self, elapsed):
        pos = self.key_times.searchsorted(elapsed, side="right") - 1
        return self.key_labels[pos] if pos >= 0 else "-"

    def _read(self, i):
        blob, = self.db.execute("SELECT state FROM frames WHERE id=?", (int(self.ids[i]),)).fetchone()
        raw = np.frombuffer(blob, dtype="<f8")
        if (len(raw) != len(self.indices) + 1 or not np.isfinite(raw).all()
                or abs(raw[0] - self.times[i]) > 1e-6):
            raise ValueError(f"第 {i + 1} 帧快照格式或时间戳无效")
        state = raw[self.indices]
        if abs(np.linalg.norm(state[3:7]) - 1) > 1e-4:
            raise ValueError(f"第 {i + 1} 帧底盘四元数无效")
        return state

    def sample(self, elapsed):
        i = max(0, self.elapsed.searchsorted(elapsed, side="right") - 1)
        a = self.frame(i)
        t = self.times[i]
        if (i + 1 == len(self.times) or elapsed <= self.elapsed[i]
                or not 0 < self.times[i + 1] - t <= 0.1):
            return t, a
        offset = elapsed - self.elapsed[i]
        return t + offset, interpolate_state(a, self.frame(i + 1), offset / (self.times[i + 1] - t))


class Playback:
    def __init__(self, duration, start, speed):
        if not math.isfinite(start) or start < 0 or not 0.25 <= speed <= 4:
            raise ValueError("--start 应为非负秒数，--speed 应在 0.25 至 4 之间")
        self.duration = duration
        self.speed = speed
        self.paused = False
        self.last = None
        self.seek(start)

    def seek(self, elapsed):
        self.elapsed = max(0., min(self.duration, elapsed))
        if self.elapsed == self.duration:
            self.paused = True

    def toggle(self):
        if self.elapsed == self.duration:
            self.seek(0.)
        self.paused = not self.paused or self.duration == 0

    def advance(self, now):
        if not self.paused and self.last is not None:
            self.seek(self.elapsed + (now - self.last) * self.speed)
        self.last = now

    def adjust_speed(self, scale):
        self.speed = max(0.25, min(4., self.speed * scale))


class ReplayApp(app.App):
    def __init__(self, recording, playback):
        super().__init__(app.Config(show_options=False, show_inspector=False))
        self.recording = recording
        self.playback = playback

    def handle_keyboard_events(self):
        p = self.playback
        if not imgui.IsAnyItemActive() and not imgui.IsPopupOpen("", int(imgui.PopupFlags.AnyPopup)):
            key = imgui.Key
            if imgui.IsKeyPressed(key.Space, False):
                p.toggle()
                return
            if imgui.IsKeyPressed(key.Home, False):
                p.seek(0.)
                p.paused = False
                return
            for arrow, delta in ((key.LeftArrow, -5), (key.RightArrow, 5)):
                if imgui.IsKeyPressed(arrow):
                    p.seek(p.elapsed + delta)
                    return
            for arrow, scale in ((key.UpArrow, 2), (key.DownArrow, 0.5)):
                if imgui.IsKeyPressed(arrow, False):
                    p.adjust_speed(scale)
                    return
        super().handle_keyboard_events()

    def build_gui(self):
        super().build_gui()
        p = self.playback
        p.advance(time.monotonic())
        display, unit = imgui.GetIO().DisplaySize, imgui.GetFontSize()
        imgui.SetNextWindowPos(imgui.Vec2(display.x / 2, display.y - 2.5 * unit),
                               pivot=imgui.Vec2(0.5, 1))
        imgui.SetNextWindowSize(imgui.Vec2(min(48 * unit, display.x - unit), 0))
        imgui.SetNextWindowBgAlpha(0.94)
        flags = imgui.WindowFlags
        options = (int(flags.NoDecoration) | int(flags.NoDocking) | int(flags.NoMove)
                   | int(flags.NoNav) | int(flags.NoSavedSettings) | int(flags.NoFocusOnAppearing))
        visible, _ = imgui.Begin("K2 Replay", flags=options)
        if visible:
            imgui.TextColored(imgui.Vec4(0.22, 0.74, 1., 1.), "REPLAY")
            imgui.SameLine()
            caption = "Replay" if p.elapsed == p.duration else "Play" if p.paused else "Pause"
            if imgui.Button(caption, imgui.Vec2(4.5 * unit, 0)):
                p.toggle()
            imgui.SameLine()
            imgui.TextUnformatted(f"{p.elapsed:.2f} / {p.duration:.2f} s")
            imgui.SameLine()
            if imgui.Button("-"):
                p.adjust_speed(0.5)
            imgui.SameLine()
            imgui.TextUnformatted(f"{p.speed:g}x")
            imgui.SameLine()
            if imgui.Button("+"):
                p.adjust_speed(2)
            imgui.SameLine()
            imgui.TextUnformatted("Keys  " + self.recording.keys_at(p.elapsed))
            imgui.SetNextItemWidth(-1)
            changed, cursor = imgui.SliderFloat("##seek", p.elapsed, 0., max(0.001, p.duration),
                                                "%.3f s", int(imgui.SliderFlags.NoInput))
            if changed:
                p.seek(cursor)
        imgui.End()


def replay(recording, model, start, speed):
    model.vis.global_.cameraid = model.camera("k2").id
    data = mujoco.MjData(model)
    playback = Playback(recording.duration, start, speed)
    config = viewer_protocol.ViewerConfig(title="Engibot K2 | Replay", width=1280, height=720,
                                          gfx="opengl_headless")
    studio = ReplayApp(recording, playback)
    # The GUI thread owns the playhead. Only this thread accesses SQLite and MuJoCo data.
    with launch_native.launch(config, plugins=[studio]) as handle:
        while handle.is_running():
            now = time.monotonic()
            data.time, state = recording.sample(playback.elapsed)
            data.qpos[:] = state[:model.nq]
            data.qvel[:] = state[model.nq:]
            mujoco.mj_forward(model, data)
            current, _ = handle.sync(model, data)
            if current is not model:
                break
            time.sleep(max(0, now + 1 / 60 - time.monotonic()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="K2 离线驾驶回放")
    parser.add_argument("file", type=Path)
    parser.add_argument("--start", type=float, default=0., help="距首帧的仿真秒数")
    parser.add_argument("--speed", type=float, default=1., help="播放倍速，范围 0.25 至 4")
    args = parser.parse_args()
    try:
        with closing(open_recording(args.file)) as db:
            model = replay_model(db)
            replay(Recording(db, model), model, args.start, args.speed)
    except (OSError, sqlite3.Error, KeyError, ValueError) as error:
        parser.error(str(error))
