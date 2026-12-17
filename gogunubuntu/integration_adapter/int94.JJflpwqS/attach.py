"""Start a separate probe with exactly the running INT93 observer's ROS environment."""
import fcntl
import json
import os
from pathlib import Path
import sys
import tempfile
import time

stage = Path(sys.argv[1])
if stage.parent != Path("/tmp") or not stage.name.startswith("int93.") or not stage.is_dir():
    raise SystemExit("INT93 container stage not found")
observer = str(stage / "observe.py").encode()
pids = []
for proc in Path("/proc").iterdir():
    if proc.name.isdecimal():
        try:
            argv = (proc / "cmdline").read_bytes().split(b"\x00")
        except OSError:
            continue
        if observer in argv[1:] and argv[0].rsplit(b"/", 1)[-1].startswith(b"python"):
            pids.append(proc)
if len(pids) != 1:
    raise SystemExit(f"expected one running observer in {stage}, found {len(pids)}")
proc = pids[0]
raw = dict(pair.split(b"=", 1) for pair in (proc / "environ").read_bytes().split(b"\0") if b"=" in pair)
keys = ("PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH",
        "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI",
        "ROS_DISTRO", "ROS_VERSION", "ENABLE_AGNOCAST", "ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS")
env = {k: os.fsdecode(raw[k.encode()]) for k in keys if k.encode() in raw}
if (env.get("ROS_DOMAIN_ID") != "97" or env.get("ROS_LOCALHOST_ONLY") != "1" or
        "<Tag>int93-plan-" not in env.get("CYCLONEDDS_URI", "")):
    raise SystemExit("observer does not match the expected isolated INT93 DDS environment")
if env.get("ROS_DISCOVERY_SERVER") or env.get("ROS_STATIC_PEERS"):
    raise SystemExit("unexpected external DDS discovery")
work = Path(tempfile.mkdtemp(prefix="int94."))
env.update(ROS_LOG_DIR=str(work / "ros"), PYTHONDONTWRITEBYTECODE="1")
lock = open(stage.parent / (stage.name + ".int94.lock"), "a")
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
os.set_inheritable(lock.fileno(), True)
code = sys.stdin.read()
(work / "probe.py").write_text(code)
env["INT94_OBSERVER_PROC"] = str(proc)
env["INT94_STAGE"] = str(stage)
diag = stage / "out" / "diagnostics.json"
log = stage / "out" / "observer.log"
def read_text(path, n):
    try:
        return path.read_text(errors="replace")[-n:]
    except OSError:
        return None

print(json.dumps({"event": "attached", "stage": str(stage), "observer_pid": int(proc.name),
                  "observer_stdout": os.readlink(proc / "fd" / "1"),
                  "observer_wait_channel": read_text(proc / "wchan", 200),
                  "diagnostics_mtime_ns": diag.stat().st_mtime_ns if diag.exists() else None,
                  "observer_log_tail": read_text(log, 2500),
                  "private_domain": 97, "observed_ns": time.time_ns()}), flush=True)
os.execve("/usr/bin/python3", ["python3", "-u", str(work / "probe.py"), *sys.argv[2:]], env)
