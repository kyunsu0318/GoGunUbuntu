"""Check reviewed Hjb callbacks with in-memory substitutes and list raw CSV candidates."""
import ast
import json
import math
import runpy
from types import SimpleNamespace as N

from city30_checks import CHECKS, LIVE

HJB = LIVE.parent
DEMO = HJB / "gogun_obstacle_demo"


def callback(path, cls, name, **types):
    """Compile one method only; do not import or initialize its ROS module."""
    tree = ast.parse(path.read_bytes(), filename=str(path))
    owner = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == cls)
    method = next(node for node in owner.body if isinstance(node, ast.FunctionDef) and node.name == name)
    scope = {"math": math, **types}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), scope)
    return scope[name]


class Tick:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def to_msg(self):
        return self.nanoseconds

    def __sub__(self, other):
        return Tick(self.nanoseconds - other.nanoseconds)


def capture():
    messages = []
    return messages, N(publish=messages.append)


def cloud_checks():
    # These tuples stand in for the ROS library's decoded XYZ values.
    reader = N(read_points=lambda msg, **_kwargs: iter(msg))
    detector = callback(DEMO / "detector.py", "ObstacleDetector", "lidar_callback",
                        point_cloud2=reader, Float32=N)
    monitor = callback(HJB / "obstacle_monitor.py", "ObstacleMonitor", "callback",
                       point_cloud2=reader, String=N)
    distances, distance_pub = capture()
    states, publisher = capture()
    monitor_fixture = N(publisher=publisher, get_logger=lambda: N(info=lambda _message: None))
    for cloud in ([(2, 2, 0), (4, 1, 0), (10, 0, 0)], [(8, 0, 0)], [], [(math.nan, 0, 0)], [(40, 0, 0)]):
        detector(N(distance_pub=distance_pub), cloud)
        monitor(monitor_fixture, cloud)
    observed_distances = [m.data if math.isfinite(m.data) else "inf" for m in distances]
    observed_states = [m.data for m in states]
    assert observed_distances == [4.0, 8.0, "inf", "inf", "inf"]
    assert observed_states == ["STOP", "SLOW_DOWN", "CLEAR", "CLEAR", "CLEAR"]
    return {"detector_min_x": observed_distances, "monitor_states": observed_states}


def planner_checks():
    def path_message():
        return N(header=N(), poses=[])

    def pose_message():
        return N(pose=N(position=N(), orientation=N()))

    def drive_message():
        return N(header=N(), drive=N())

    planner = callback(DEMO / "planner.py", "AvoidancePlanner", "publish_path",
                       Path=path_message, PoseStamped=pose_message)
    controller = callback(DEMO / "controller.py", "PathController", "control",
                           AckermannDriveStamped=drive_message)
    clock = lambda: N(now=lambda: Tick(1_000_000_000))
    result = {}
    for label, distance, stamp in [
        ("near_8m", 8.0, Tick(900_000_000)),
        ("shift_12m", 12.0, Tick(900_000_000)),
        ("infinite_distance", math.inf, Tick(900_000_000)),
        ("nan_distance", math.nan, Tick(900_000_000)),
        ("stale", 12.0, Tick(400_000_000)),
    ]:
        paths, path_pub = capture()
        planner(N(get_clock=clock, path_pub=path_pub, last_update=stamp, distance=distance))
        path, = paths
        commands, cmd_pub = capture()
        controller(N(get_clock=clock, cmd_pub=cmd_pub, path=path, last_path_time=Tick(900_000_000)))
        command, = commands
        result[label] = {
            "poses": len(path.poses),
            "max_y": max((pose.pose.position.y for pose in path.poses), default=None),
            "first_x_at_least_4_y": next((pose.pose.position.y for pose in path.poses
                                         if pose.pose.position.x >= 4), None),
            "end_y": path.poses[-1].pose.position.y if path.poses else None,
            "mock_target_speed_mps": command.drive.speed,
            "mock_target_steer_rad": command.drive.steering_angle,
        }
    assert result["shift_12m"] == {
        "poses": 41, "max_y": 1.5, "first_x_at_least_4_y": 0.0, "end_y": 0.0,
        "mock_target_speed_mps": 2.0, "mock_target_steer_rad": 0.0,
    }
    assert result["infinite_distance"]["poses"] == 41
    assert result["infinite_distance"]["mock_target_speed_mps"] == 2.0
    for label in ("near_8m", "nan_distance", "stale"):
        assert result[label]["poses"] == 0 and result[label]["mock_target_speed_mps"] == 0.0
    return result


def csv_candidates():
    web = runpy.run_path(str(LIVE / "kcity.py"))
    path = web["PATH"]
    destination = CHECKS["DESTINATION"]
    return [
        {"csv_data_index_zero_based": index, "x": point[0], "y": point[1],
         "raw_delta_to_fixed_goal": round(math.dist(point, destination), 3),
         "identity_matches_fixed_goal": CHECKS["goal_matches"]({"frame": "map", "goal_xy": point}),
         "erp42_map_compatibility": "unverified"}
        for index, point in enumerate(path)
        if index % 100 == 0 and 100 <= index < len(path) - 100
    ]


if __name__ == "__main__":
    candidates = csv_candidates()
    assert len(candidates) == 41 and not any(row["identity_matches_fixed_goal"] for row in candidates)
    print(json.dumps({"ros_or_simulator_started": False, "cloud_callbacks": cloud_checks(),
                      "planner_and_controller": planner_checks(), "csv_candidates": candidates},
                     indent=2, allow_nan=False))
