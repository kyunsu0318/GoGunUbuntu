"""Draw the real K-City ROS map and observed native/planning telemetry."""
import argparse
import base64
import json
from pathlib import Path
import sys

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from visualization_msgs.msg import Marker, MarkerArray

from geometry_probe import Centerlines

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "int92v.vIrDpX2v"))
from viewer import BLUE, GREEN, RED, WHITE, YELLOW, box, label, line, marker


def overlay(frame, alignment):
    reset = marker(Marker.LINE_STRIP, "reset", 0, WHITE, (0.0, 0.0, 0.0))
    reset.action = Marker.DELETEALL
    shapes = [reset]
    ego = frame.get("ego")
    if ego:
        x, y, z, yaw = ego["position"]
        # A visual locator only. No unverified ERP42 body dimensions.
        shapes.append(box((x, y, z + 0.35, yaw, 0.8, 0.48, 0.35), "Ego locator", 0, WHITE))
        align = alignment
        stopped = f'{ego["stopped_for_s"]:.1f}s'
        text = (f'Native Ego {ego["raw_speed_mps"]:.3f} m/s | stationary {stopped}\n'
                f'Lane {align["lanelet"]} | XY to center {align["xy_to_center_m"]:.2f}m | '
                f'Z delta {align["z_minus_center_m"]:+.2f}m | heading {align["heading_delta_deg"]:+.1f}°')
        if signal := frame.get("signal"):
            text += f'\nNative signal {signal["source_id"]}: {signal["code"]}'
        shapes.append(label(text, (x, y + 5.0, z + 3.0), "Ego / alignment", 0, height=2.1))
    native_objects = frame.get("objects", {})
    for i, obj in enumerate(native_objects.get("boxes", [])):
        shapes.append(box(obj, "MORAI objects / raw XYZ", i, RED))
    for i, obj in enumerate(frame.get("predicted_objects", [])):
        shapes.append(box(obj, "Planner predicted objects", i, RED))
    for i, (topic, path) in enumerate(sorted(frame.get("paths", {}).items())):
        points = path["points"]
        if points:
            color, width, lift = {"reference": (BLUE, 0.55, 0.10), "candidate": (YELLOW, 0.35, 0.18),
                                  "final": (GREEN, 0.18, 0.25)}[path["role"]]
            shapes.append(line(points, path["role"] + " " + topic, i, color, width, lift))
    return MarkerArray(markers=shapes)


def save(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2) + "\n")
    temp.replace(path)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("trace", type=Path)
    p.add_argument("map", type=Path)
    p.add_argument("ready", type=Path)
    args = p.parse_args()
    probe = Centerlines(args.map)
    rclpy.init(args=[])
    node = rclpy.create_node("viewer", namespace="/int93")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub = node.create_publisher(MarkerArray, "/int93/map_markers", qos)
    path_pub = node.create_publisher(MarkerArray, "/int93/overlay", qos)
    args.ready.touch()
    run = args.ready.parent
    latest_signal = {}
    last_connection = None
    try:
        with args.trace.open("rb") as stream:
            while rclpy.ok():
                latest = None
                while True:
                    offset = stream.tell()
                    raw = stream.readline()
                    if not raw.endswith(b"\n"):
                        stream.seek(offset)
                        break
                    record = json.loads(raw)
                    if record["event"] == "map":
                        map_pub.publish(deserialize_message(base64.b64decode(record["cdr"]), MarkerArray))
                        (run / "map.ready").touch()
                    elif record["event"] == "diagnostics":
                        save(run / "diagnostics.json", record["report"])
                        if record["report"]["planner"]:
                            (run / "planner.ready").touch()
                    elif record["event"] == "frame":
                        latest = record
                if latest is not None:
                    ego = latest.get("ego")
                    alignment = probe.nearest(ego["position"]) if ego else None
                    status = latest.get("native_graph")
                    signal = latest.get("signal")
                    if signal:
                        latest_signal[signal["source_id"]] = signal["code"]
                    no_writers = bool(status and not status["control_writers"])
                    confirmed = bool(ego and status and status["ego_publishers"] == 1 and
                                     no_writers and ego["stopped_for_s"] >= 2.0)
                    connection = {"native_graph": status, "ego": ego, "map_comparison": alignment,
                                  "native_stationary_samples_confirmed": confirmed,
                                  "native_object_boxes": len(latest.get("objects", {}).get("boxes", [])),
                                  "native_signal_codes_observed": latest_signal.copy(),
                                  "coordinates_corrected": False,
                                  "control": "CONTROL_BLOCKED", "driving_permitted": False}
                    if connection != last_connection:
                        save(run / "connection.json", connection)
                        if confirmed:
                            save(run / "stationary_connection_evidence.json", connection)
                        last_connection = connection
                    path_pub.publish(overlay(latest, alignment))
                rclpy.spin_once(node, timeout_sec=0.15)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
