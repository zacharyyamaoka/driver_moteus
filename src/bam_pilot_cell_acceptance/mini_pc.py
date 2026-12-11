"""Two independent observations pulled from the arm mini PC: its recorder identity and a kernel uptime sample."""

import hashlib
import json
import math
import re
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

ARCHIVE = Path("/archive/datasets/bam_rig/minipc")
RUN = "run_20261208T145321Z"
HOST_SNAPSHOT = Path("rehome") / RUN / "rehome_box" / RUN / "fullarm_tview_stalls_145438.host_snapshot.txt"


# The pulled host snapshot has no hostname. Bind this replay to the verified file in the Dec 8 mini PC archive.
HOST_SNAPSHOT_SHA256 = "829e6114c2cf0d2835721766050f1a51aef4718c5fb6c435bd677310f4da8148"


def _source(path, data):
    return {"path": str(path), "sha256": hashlib.sha256(data).hexdigest()}


@dataclass(frozen=True)
class MiniPcArchive:
    identity: dict
    state_source: dict
    snapshot: dict | None
    recorder_disk: dict | None

    @classmethod
    def read(cls, root, expected):
        status_path = root / "remote_status.json"
        recorder_disk = None
        identity = {"want": dict(expected), "route": "archived data_recorder remote status (socket.gethostname)"}
        try:
            data = status_path.read_bytes()
            status = json.loads(data)
            if not isinstance(status, dict) or status.get("schema") != "data-recorder-remote/1":
                raise ValueError("expected data-recorder-remote/1")
            host, stamp = status.get("host"), status.get("time")
            if not isinstance(host, str) or not host or type(stamp) not in (int, float) or not math.isfinite(stamp):
                raise ValueError("missing or invalid host or capture time")
            identity.update(status="pass" if host == expected["hostname"] else "fail", got={"hostname": host},
                            source=_source(status_path, data), observed_at=stamp)
            recorder = status.get("recorder")
            if isinstance(recorder, dict):
                free, total, disk_stamp = (recorder.get(k) for k in ("disk_free_bytes", "disk_total_bytes", "time"))
                if (type(free) is int and type(total) is int and 0 <= free <= total
                        and type(disk_stamp) in (int, float) and math.isfinite(disk_stamp)):
                    recorder_disk = {"free_bytes": free, "total_bytes": total, "observed_at": disk_stamp,
                                     "source": identity["source"]}
        except (OSError, ValueError) as error:
            identity.update(status="not_run", reason=f"{status_path}: {error}")

        path = root / HOST_SNAPSHOT
        source = {"path": str(path)}
        snapshot = None
        try:
            data = path.read_bytes()
            source = _source(path, data)
            if source["sha256"] != HOST_SNAPSHOT_SHA256:
                raise ValueError("content differs from the recorded mini PC host snapshot")
            text = data.decode()
            header = re.search(r"^== (\S+) host snapshot before a powered start$", text, re.MULTILINE)
            reading = re.search(r"^\s*\d{1,2}:\d{2}:\d{2} up (\d+) days?,\s+(\d+):(\d+),\s+\d+ users?,\s+"
                                r"load average: ([\d.]+), ([\d.]+), ([\d.]+)\s*$", text, re.MULTILINE)
            if not header or not reading or not header[1].endswith("Z"):
                raise ValueError("no timestamped uptime and 1, 5, 15 minute load averages")
            stamp = datetime.fromisoformat(header[1]).timestamp()
            days, hours, minutes = map(int, reading.groups()[:3])
            load = list(map(float, reading.groups()[3:]))
            if hours >= 24 or minutes >= 60 or not all(math.isfinite(value) for value in load):
                raise ValueError("invalid uptime or load averages")
            # uptime(1) printed whole minutes. Keep that precision and only replay fields in this file.
            uptime = ((days * 24 + hours) * 60 + minutes) * 60
            source.update(observed_at=stamp, uptime_s=uptime, uptime_resolution_s=60, load_average=load)
            snapshot = {"time": stamp, "readings": {"boot_time": stamp - uptime, "loadavg": load}}
        except (OSError, ValueError) as error:
            source["reason"] = f"{path}: {error}"
        return cls(identity, source, snapshot, recorder_disk)

    def replay(self):
        from driver_computer.computer import ReplayComputer

        return ReplayComputer([self.snapshot])

    def readback(self, state, diagnostics=None):
        if self.snapshot is None:
            return {"status": "not_run", **self.state_source}
        from robot_drivers.compute import ComputerState

        source = self.state_source
        level = getattr(diagnostics, "level", None)
        expected = {"load_average": source["load_average"], "uptime_s": source["uptime_s"], "stamp": source["observed_at"]}
        readings = {}
        if isinstance(state, ComputerState):
            readings = {"load_average": state.load_average.tolist(), "uptime_s": state.uptime, "stamp": state.header.stamp}
        matches = level in ("ok", "warn") and readings == expected
        return {"status": "pass" if matches else "fail", "route": "like_keras Deployment 'pilot_cell' -> ComputePart.read",
                "source": source, "diagnostics": {"level": level, "message": getattr(diagnostics, "message", None)},
                "readings": readings,
                "unobserved": ["hostname in uptime sample", "board", "clock synchronization", "filesystems"]}
