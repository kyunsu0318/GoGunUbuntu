"""Synthetic ERP42 start/stops and an HTTP model of the Autoware route contract."""
import math
import threading
import time
from dataclasses import dataclass
from types import SimpleNamespace as N

from city30_checks import CHECKS
from offline_http import RequestError

ENDPOINT = "/api/routing/set_route_points"
MAP_ID = "synthetic-erp42-int3-v1"
FRAME = "map"


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float

    def to_route_pose(self):
        return {
            "position": {"x": self.x, "y": self.y, "z": self.z},
            "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(self.yaw / 2), "w": math.cos(self.yaw / 2)},
        }


@dataclass(frozen=True)
class Stop:
    pose: Pose
    stopping_allowed: bool
    connected_to_start: bool


STOPS = {
    (10.0, 5.0): Stop(Pose(10.0, 5.0, 0.25, 0.0), True, True),
    (20.0, 8.0): Stop(Pose(20.0, 8.0, 0.5, math.pi / 2), True, True),
    (15.0, 5.0): Stop(Pose(15.0, 5.0, 0.25, 0.0), False, True),
    (22.0, 12.0): Stop(Pose(22.0, 12.0, 0.0, 0.0), True, False),
}


@dataclass(frozen=True)
class Fixture:
    start: Pose = Pose(2.0, 5.0, 0.25, 0.0)
    start_frame: str = FRAME
    fresh: bool = True

    def validate_start(self):
        if not self.fresh:
            raise RequestError(409, "stale_start")
        if not all(math.isfinite(value) for value in vars(self.start).values()):
            raise RequestError(422, "invalid_start")
        # ERP42 checks a pose against a same-frame trajectory. Here the trajectory
        # is the authored synthetic approach lane, not an Autoware output.
        position = N(x=self.start.x, y=self.start.y)
        odom = N(header=N(frame_id=self.start_frame), pose=N(pose=N(position=position)))
        track = N(header=N(frame_id=FRAME),
                  points=[N(pose=N(position=N(x=x, y=5.0))) for x in range(7)])
        try:
            lateral = CHECKS["path_error"](odom, track)
        except RuntimeError:
            raise RequestError(422, "invalid_start_frame") from None
        # The ERP42 distance helper uses a finite segment. Apply the fixture's
        # bounds and lane direction as independent start admission rules.
        if lateral > 0.5 or not 0 <= self.start.x <= 6 or abs(math.remainder(self.start.yaw, math.tau)) > 0.1:
            raise RequestError(422, "start_off_fixture_lane")

    def goal(self, x, y, yaw):
        self.validate_start()
        stop = STOPS.get((x, y))
        if stop is None:
            raise RequestError(422, "unknown_stop")
        if not stop.stopping_allowed:
            raise RequestError(422, "stop_not_allowed")
        if abs(math.remainder(yaw - stop.pose.yaw, math.tau)) > 0.1:
            raise RequestError(422, "wrong_stop_heading")
        return stop.pose


class MockRouteService:
    def __init__(self, scenario="normal"):
        self.scenario = scenario
        self.state = N(UNSET=1, SET=2, state=2 if scenario == "already_set" else 1)
        self.calls = []
        self.lock = threading.Lock()

    def __call__(self, method, endpoint, body):
        if (method, endpoint) != ("POST", ENDPOINT):
            raise RequestError(404, "not_found")
        with self.lock:
            self.calls.append(body)
        if self.scenario in ("timeout", "slow"):
            time.sleep(0.45 if self.scenario == "timeout" else 0.08)
        if self.scenario == "http_failure":
            return 503, {"error": "mock_unavailable"}
        if self.scenario == "invalid_reply":
            return 200, {"status": {"success": "true"}}
        with self.lock:
            return self.response(body)

    def response(self, body):
        if not isinstance(body, dict) or body.keys() != {"header", "option", "goal", "waypoints"}:
            return 400, {"error": "invalid_mock_request"}
        if (body["header"] != {"frame_id": FRAME, "stamp": {"sec": 0, "nanosec": 0}}
                or body["option"] != {"allow_goal_modification": False} or body["waypoints"] != []):
            return 400, {"error": "invalid_mock_request"}
        if CHECKS["route_state_name"](self.state) != "UNSET":
            return 200, {"status": {"success": False, "code": 1, "message": "route_not_unset"}}
        for stop in STOPS.values():
            if body["goal"] == stop.pose.to_route_pose() and stop.stopping_allowed and stop.connected_to_start:
                self.state.state = self.state.SET
                return 200, {"status": {"success": True, "code": 0, "message": "mock_route_set"}}
        return 200, {"status": {"success": False, "code": 2, "message": "no_mock_route"}}
