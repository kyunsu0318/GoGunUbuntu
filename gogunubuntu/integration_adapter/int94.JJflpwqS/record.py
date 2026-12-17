"""Persist a bounded-frame live feed independently of INT93 stdout and RViz."""
import json
from pathlib import Path
import sys
import time


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)


def record(run):
    timestamps = {}
    with (run / "frames.jsonl").open("w", buffering=1) as trace:
        for raw in sys.stdin:
            try:
                event = json.loads(raw)
            except ValueError:
                print(raw.rstrip(), file=sys.stderr)
                continue
            kind = event["event"]
            trace.write(raw)
            if kind in ("summary", "attached", "graph", "guard", "relay", "observer_health"):
                save(run / (kind + ".json"), event)
            if kind == "frame" and time.monotonic() - timestamps.get(kind, 0.0) >= 0.20:
                save(run / "latest_frame.json", event)
                timestamps[kind] = time.monotonic()


if __name__ == "__main__":
    record(Path(sys.argv[1]))
