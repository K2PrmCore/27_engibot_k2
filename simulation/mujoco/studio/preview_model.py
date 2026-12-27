"""Select the same Studio model on WSL and Windows without loading ROS or MuJoCo."""

from contextlib import closing
import json
from pathlib import Path
import sqlite3
import sys


OUTPUT = Path(__file__).resolve().parents[3] / "build/studio"


def live_xml(suspension):
    return OUTPUT / {"rigid": "rmuc_2027_live.xml", "gas": "rmuc_2027_live_gas.xml"}[suspension]


def open_recording(path):
    return sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)


def recording_layout(db):
    meta = dict(db.execute("SELECT key, value FROM metadata WHERE key IN ('version','layout')"))
    if json.loads(meta.get("version", "null")) != 1 or "layout" not in meta:
        raise ValueError("驾驶记录版本不支持或缺少快照布局")
    return json.loads(meta["layout"])


def recorded_suspension(db):
    return "gas" if "_suspension_joint:2:" in recording_layout(db) else "rigid"


if __name__ == "__main__":
    # drive.sh only needs ROS if the matching export is missing.
    with closing(open_recording(Path(sys.argv[1]))) as db:
        mode = recorded_suspension(db)
        if not live_xml(mode).is_file():
            print(mode)
