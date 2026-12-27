"""K2 run log. Only the writer thread opens files or touches SQLite."""

from contextlib import closing
from datetime import datetime
import json
from pathlib import Path
from queue import Empty, Full, Queue
import sqlite3
import struct
import sys
from threading import Event, Thread
import time


ROOT = Path(__file__).resolve().parents[1] / "recordings"
COLUMNS = {
    "frames": "state BLOB",
    "physics": "state BLOB",
    "keyboard": "keys TEXT, reason TEXT",
    "manager": "status TEXT",
    "commands": """source TEXT, mode INTEGER, vx REAL, vy REAL, wz REAL,
                   arm_mode INTEGER, gimbal_mode INTEGER, sequence INTEGER,
                   session TEXT, generation INTEGER, stamp_ns INTEGER,
                   gimbal_yaw_rate REAL, arm_vx REAL, arm_vy REAL, arm_vz REAL,
                   arm_wx REAL, arm_wy REAL, arm_wz REAL""",
}
INSERT = {table: f"INSERT INTO {table} VALUES (NULL,?,?" + ",?" * len(cols.split(",")) + ")"
          for table, cols in COLUMNS.items()}


def metadata(db, **values):
    db.executemany("INSERT OR REPLACE INTO metadata VALUES (?,?)",
                   [(key, json.dumps(value, ensure_ascii=False)) for key, value in values.items()])


def doubles(values):
    # ROS Float64MultiArray.data is an array('d'). Always persist little endian.
    if sys.byteorder != "little":
        values = values[:]
        values.byteswap()
    return values.tobytes()


class Recorder:
    """One producer (the bridge executor), one bounded queue and one disk writer."""

    def __init__(self, root=ROOT, capacity=2048, world="rmuc_2027", *,
                 control_rate_hz=None, mhe=None, mhe_correction="full"):
        self.root = root
        self.world = world
        self.control_rate_hz = control_rate_hz
        self.mhe = mhe
        self.mhe_correction = mhe_correction
        self.pending = Queue(capacity)
        self.done = Event()
        self.error = None
        self.dropped = 0
        self.sim = None
        self.latest = {}
        self.geoms = None
        self.path = None
        self.start = time.monotonic()
        self.thread = Thread(target=self._write, name="drive-log", daemon=True)
        self.thread.start()

    def _offer(self, table, t, row, label=None):
        if self.done.is_set() or self.sim is None:
            return False
        try:
            self.pending.put_nowait((table, (t, time.monotonic() - self.start, *row), label))
            return True
        except Full:
            self.dropped += 1
            return False

    def frame(self, sim, label, values):
        if self.sim is not None and sim < self.sim:
            self.latest.clear()
        self.sim = sim
        self._offer("frames", sim, (doubles(values),), label)

    def geometry_names(self, msg):
        # A transient-local ROS message may arrive before or after the first frame.
        self.geoms = msg.data.split("\n")

    def physics(self, msg):
        if self.sim is not None and msg.data and msg.layout.dim:
            self._offer("physics", msg.data[0], (doubles(msg.data),),
                        (msg.layout.dim[0].label, self.geoms))

    def command(self, msg):
        v, arm, stamp = msg.chassis_twist, msg.arm_twist, msg.header.stamp
        self._offer("commands", self.sim, (
            msg.source, msg.swerve_mode, v.linear.x, v.linear.y, v.angular.z,
            msg.arm_mode, msg.gimbal_mode, msg.sequence, str(msg.manager_session),
            msg.authorization_generation, stamp.sec * 10**9 + stamp.nanosec,
            msg.gimbal_yaw_rate, arm.linear.x, arm.linear.y, arm.linear.z,
            arm.angular.x, arm.angular.y, arm.angular.z))

    def keyboard(self, keys, reason):
        row = (" ".join(sorted(keys or ())), reason)
        if row != self.latest.get("keyboard") and self._offer("keyboard", self.sim, row):
            self.latest["keyboard"] = row

    def manager(self, status):
        # Sequence changes every 20 ms, even when the mode has not changed.
        state = {k: v for k, v in status.items() if k != "sequence"}
        if state != self.latest.get("manager"):
            if self._offer("manager", self.sim, (json.dumps(status),)):
                self.latest["manager"] = state

    def close(self):
        self.done.set()
        self.thread.join(timeout=2.0)
        if self.thread.is_alive():
            print("驾驶记录写入超时，最后一批数据可能未保存", file=sys.stderr, flush=True)

    def _next(self):
        while not self.done.is_set() or not self.pending.empty():
            try:
                return self.pending.get(timeout=0.1)
            except Empty:
                continue
        return None

    def _write(self):
        try:
            first = self._next()
            while first:
                started = datetime.now().astimezone()
                self.root.mkdir(parents=True, exist_ok=True)
                self.path = self.root / started.strftime("%Y%m%d-%H%M%S-%f.sqlite3")
                # Keep readers off the active database. A crash leaves committed
                # batches available by explicitly opening the .partial file.
                partial = self.path.with_suffix(".partial")
                partial.touch(exist_ok=False)
                with closing(sqlite3.connect(partial, timeout=0.5)) as db:
                    first = self._session(db, started, first)
                partial.rename(self.path)
                print(f"驾驶记录已保存 {self.path.name}", flush=True)
        except (OSError, sqlite3.Error, ValueError, OverflowError) as exc:
            self.error = str(exc)
            self.done.set()
            print(f"驾驶记录已停止，仿真继续运行。{exc}", file=sys.stderr, flush=True)

    def _session(self, db, started, item):
        db.execute("PRAGMA synchronous=NORMAL")
        db.execute("CREATE TABLE metadata(key TEXT PRIMARY KEY, value TEXT)")
        for table, columns in COLUMNS.items():
            db.execute(f"CREATE TABLE {table}(id INTEGER PRIMARY KEY, t REAL, wall REAL, {columns})")
        metadata(db, version=1, layout=item[2], world=self.world, started=started.isoformat(),
                 closed=False, dropped=0)
        if self.control_rate_hz is not None:
            metadata(db, control_rate_hz=self.control_rate_hz, mhe=self.mhe)
            if self.mhe:
                metadata(db, mhe_correction=self.mhe_correction)
        print(f"驾驶记录 {self.path}", flush=True)
        last = None
        count = 0
        physics = None
        geoms = None
        deadline = time.monotonic() + 1.0
        while item:
            table, row, label = item
            if table == "frames":
                if last is not None and row[0] < last:
                    break  # simulation reset, start another run with this frame
                if row[0] == last:
                    item = self._next()
                    continue
                last = row[0]
                count += 1
            elif table == "physics":
                fields, names = label
                if physics is None:
                    physics = fields
                    metadata(db, physics_layout=fields)
                    # Use actual backend loads, even if a different launch file started it.
                    columns = fields.split(",")
                    loads = [name + "_steer_load_nm" for name in
                             ("front_left", "rear_left", "rear_right", "front_right")]
                    if all(name in columns for name in loads):
                        values = struct.unpack(f"<{len(columns)}d", row[2])
                        metadata(db, steer_load_nm=[values[columns.index(name)] for name in loads])
                elif fields != physics:
                    raise ValueError("物理遥测列发生变化")
                if names and geoms is None:
                    geoms = names
                    metadata(db, geom_names=names)
            db.execute(INSERT[table], row)
            if (count == 1 and table == "frames") or time.monotonic() >= deadline:
                metadata(db, dropped=self.dropped)
                db.commit()
                deadline = time.monotonic() + 1.0
            item = self._next()
        metadata(db, closed=True, dropped=self.dropped)
        db.commit()
        detail = "含物理遥测" if physics else "无物理遥测"
        print(f"驾驶记录共 {count} 帧，队列丢弃 {self.dropped} 条，{detail}", flush=True)
        return item
