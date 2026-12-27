"""Client-side ROS replay metrics for Linux. Sample process counters outside the timed call."""

import os
from pathlib import Path


def process_id(launcher, executable):
    # ros2 launch is started as a new session. Exclude any other user's nodes.
    for path in Path("/proc").glob("[0-9]*"):
        pid = int(path.name)
        try:
            if os.getsid(pid) == launcher and os.fsencode(executable) in (
                path / "cmdline"
            ).read_bytes().split(b"\0"):
                return pid
        except (ProcessLookupError, FileNotFoundError, PermissionError):
            continue
    raise RuntimeError(f"missing node {executable}")


def counters(pid):
    root = Path("/proc") / str(pid)
    status = {
        row.split(":")[0]: row.split()[1]
        for row in (root / "status").read_text().splitlines()
        if row.startswith(("VmRSS:", "VmHWM:"))
    }
    stat = (root / "stat").read_text().rsplit(")", 1)[1].split()
    return {
        "rss_kib": int(status["VmRSS"]),
        "peak_kib": int(status["VmHWM"]),
        "cpu_s": (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK"),
    }
