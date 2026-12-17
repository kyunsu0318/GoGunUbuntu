"""Publish latched RViz MarkerArray snapshots on an isolated host ROS graph."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Point
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from session_data import ARCHIVE, BASE, CASES, CANDIDATES, OSM, VEHICLE, archive_frames, read_json

sys.path.insert(0, str(BASE / "int92n.u4DG1kK5"))
from geometry import contained, map_geometry, nearest, rectangle

GRAY = (0.62, 0.65, 0.69, 1.0)
BLUE = (0.10, 0.42, 1.0, 1.0)
YELLOW = (1.0, 0.87, 0.06, 1.0)
GREEN = (0.12, 0.94, 0.36, 1.0)
RED = (1.0, 0.17, 0.18, 1.0)
WHITE = (1.0, 1.0, 1.0, 1.0)
ORANGE = (1.0, 0.56, 0.23, 1.0)
CYAN = (0.22, 0.94, 1.0, 1.0)
PRIMARY = {"parked": "static_obstacle_avoidance", "ablc": "avoidance_by_lane_change"}


def marker(kind, ns, number, color, scale):
    m = Marker(type=kind, ns=ns, id=number)
    m.header.frame_id = "map"
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b, m.color.a = color
    m.scale.x, m.scale.y, m.scale.z = scale
    return m


def xyz(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def line(points, ns, number, color, width, lift, kind=Marker.LINE_STRIP):
    m = marker(kind, ns, number, color, (width, 0.0, 0.0))
    m.points = [xyz(x, y, z + lift) for x, y, z, *_ in points]
    return m


def box(values, ns, number, color):
    x, y, z, yaw, length, width, height = values
    m = marker(Marker.CUBE, ns, number, color, (length, width, height))
    m.pose.position = xyz(x, y, z)
    m.pose.orientation.z = math.sin(yaw/2)
    m.pose.orientation.w = math.cos(yaw/2)
    return m


def label(text, pos, ns, number, color=WHITE, height=1.8):
    m = marker(Marker.TEXT_VIEW_FACING, ns, number, color, (0.0, 0.0, height))
    m.pose.position = xyz(*pos)
    m.text = text
    return m


def tagged_point(markers, name, pos, number, color):
    x, y, z = pos
    m = marker(Marker.SPHERE, name, number, color, (0.9, 0.9, 0.9))
    m.pose.position = xyz(x, y, z + 0.5)
    markers.extend([m, label(name, (x, y + 2.7, z + 1.2), name, number + 100, color, 1.25)])


def planned_return(baseline, final, objects, source, threshold, tolerance):
    if len(baseline) < 2 or not final or not objects:
        return None
    reference = [p[:2] for p in baseline]
    front, rear, half = VEHICLE
    last_obstacle = max(nearest(o[:2], reference)[2] +
                        abs(o[4]*math.cos(o[3]))/2 + abs(o[5]*math.sin(o[3]))/2
                        for o in objects)
    projected = [nearest(p[:2], reference) for p in final]
    shifted = [i for i, (_, offset, _) in enumerate(projected) if abs(offset) >= threshold]
    if not shifted or projected[-1][0] > tolerance:
        return None
    returned = None
    for i in range(shifted[0] + 1, len(final)):
        distance, _, station = projected[i]
        x, y, z, yaw, _ = final[i]
        on_source = distance <= tolerance and contained(rectangle((x, y, yaw), front, rear, half), source)
        if not on_source:
            returned = None
        elif returned is None and station - rear > last_obstacle:
            returned = (x, y, z)
    return returned


class Scene:
    def __init__(self, scenario):
        self.scenario = scenario
        self.source = map_geometry(OSM)[1]
        archive = read_json(ARCHIVE / CASES["parked"] / "result.json")
        self.shift_threshold = archive["shift_threshold_m"]
        self.return_tolerance = archive["terminal_return_tolerance_m"]
        self.map = []
        self.last_candidate = {}

    def markers(self, frame):
        if "map" in frame:
            self.map = frame["map"]
        markers = [marker(Marker.LINE_STRIP, "reset", 0, WHITE, (0.0, 0.0, 0.0))]
        # DELETEALL is an action. Marker.type is a separate field.
        markers[0].action = Marker.DELETEALL
        for index, (kind, points) in enumerate(self.map):
            if kind == Marker.TRIANGLE_LIST:
                shade = marker(kind, "Map surfaces", index, (0.57, 0.59, 0.63, 0.25), (1.0, 1.0, 1.0))
                shade.points = [xyz(x, y, z) for x, y, z in points]
                markers.append(shade)
            else:
                markers.append(line(points, "Lane boundaries", index, GRAY, 0.14, 0.035, kind))
        baseline = frame.get("baseline", [])
        final = frame.get("final", [])
        if baseline:
            markers.append(line(baseline, "Baseline", 0, BLUE, 0.57, 0.10))
        for index, name in enumerate(CANDIDATES):
            points = frame.get("candidates", {}).get(name)
            if points:
                self.last_candidate[name] = points
            if name in self.last_candidate:
                markers.append(line(self.last_candidate[name], "Candidate / " + name,
                                    index, YELLOW, 0.36, 0.15))
        if final:
            markers.append(line(final, "Planner final output", 0, GREEN, 0.18, 0.22))
        for index, obj in enumerate(frame.get("objects", [])):
            markers.append(box(obj, "Obstacles", index, RED))
        if frame.get("ego"):
            x, y, z, yaw = frame["ego"]
            front, rear, half = VEHICLE
            ctr = (front - rear)/2
            ego = (x + ctr*math.cos(yaw), y + ctr*math.sin(yaw), z + 0.65, yaw, front+rear, 2*half, 1.3)
            markers.append(box(ego, "Ego", 0, WHITE))
        stops = {tuple(round(v, 2) for v in pos)
                 for positions in frame.get("stops", {}).values() for pos in positions}
        for index, pos in enumerate(sorted(stops)):
            tagged_point(markers, "Planner stop", pos, index, ORANGE)
        # Zero target speed on the emitted final path is distinct from a STOP factor.
        if final and abs(final[-1][4]) < 0.01 and not any(math.dist(final[-1][:3], p) < 0.75 for p in stops):
            tagged_point(markers, "Path end / zero speed", final[-1][:3], 0, ORANGE)
        returned = planned_return(baseline, final, frame.get("objects", []), self.source,
                                   self.shift_threshold, self.return_tolerance)
        if returned is not None:
            tagged_point(markers, "Planned return", returned, 0, CYAN)
        key = PRIMARY[self.scenario]
        current = frame.get("candidates", {}).get(key)
        state = ("valid" if current else "last valid retained" if key in self.last_candidate
                 else "empty" if frame.get("candidate_seen", {}).get(key) else "not observed")
        status = frame.get("status", "INT92S live / " + self.scenario)
        if not self.map:
            status += " / waiting for ROS map markers"
        markers.append(label(status + "\nCandidate (" + key + "): " + state,
                             (110.0, 10.0, 2.0), "Scenario", 0))
        return MarkerArray(markers=markers)


def tail(stream, offset):
    """Read only complete JSON lines even while the capture appends."""
    stream.seek(offset)
    frames = []
    while raw := stream.readline():
        if not raw.endswith(b"\n"):
            break
        frames.append(json.loads(raw))
        offset = stream.tell()
    return offset, frames


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenario", choices=CASES)
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--ready", type=Path)
    args = parser.parse_args()
    scene = Scene(args.scenario)
    replay = None if args.trace else iter(archive_frames(args.scenario))
    pending = next(replay) if replay is not None else {}
    next_frame = time.monotonic() + 2.0
    offset = 0
    rclpy.init(args=[])
    node = rclpy.create_node("viewer", namespace="/int92v")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(MarkerArray, "/int92v/markers", qos)
    try:
        pub.publish(scene.markers(pending))
        if args.ready:
            args.ready.touch()
        while rclpy.ok():
            frames = []
            if args.trace:
                with args.trace.open("rb") as stream:
                    offset, frames = tail(stream, offset)
            elif replay is not None and time.monotonic() >= next_frame:
                frames = [next(replay)]
                replay = None
            if frames:
                for update in frames:
                    pending.update(update)
                    last = scene.markers(pending)
                pub.publish(last)
            rclpy.spin_once(node, timeout_sec=0.10)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
