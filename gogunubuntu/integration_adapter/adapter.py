"""Offline Hjb LIVE-compatible goal adapter with a private Autoware mock."""
import argparse
import http.client
import math
import re
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager

from mock_route import ENDPOINT, FRAME, MAP_ID, Fixture, MockRouteService
from offline_http import HTTPPeer, RequestError, request_http, serve_tcp

DEDUPE_SECONDS = 30.0
MAX_JOBS = 256
ID_PATTERN = re.compile(r"[A-Za-z0-9_-]{1,64}")


def validate_goal(body):
    if not isinstance(body, dict):
        raise RequestError(400, "goal_object_required")
    required = {"x", "y", "yaw", "frame_id", "dispatch"}
    if not required <= body.keys() <= required | {"request_id"}:
        raise RequestError(400, "invalid_goal_fields")
    if body["frame_id"] != FRAME:
        raise RequestError(422, "invalid_frame")
    if type(body["dispatch"]) is not bool:
        raise RequestError(400, "dispatch_must_be_boolean")
    if "request_id" in body and (
        not isinstance(body["request_id"], str) or not ID_PATTERN.fullmatch(body["request_id"])
    ):
        raise RequestError(400, "invalid_request_id")
    coordinates = []
    for key in ("x", "y", "yaw"):
        value = body[key]
        try:
            valid = type(value) in (int, float) and math.isfinite(value)
        except OverflowError:
            valid = False
        if not valid:
            raise RequestError(422, "invalid_coordinates")
        coordinates.append(float(value))
    return tuple(coordinates)


class Adapter:
    def __init__(self, fixture, backend, timeout):
        self.fixture = fixture
        self.backend = backend
        self.timeout = timeout
        self.lock = threading.Lock()
        self.jobs = {}
        self.request_ids = {}
        self.legacy = {}
        self.preview = None
        self.latest_job_id = None
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mock-route")

    def close(self):
        self.worker.shutdown(wait=True)

    def __call__(self, method, path, body):
        if (method, path) == ("GET", "/telemetry"):
            return 200, self.telemetry()
        if (method, path) == ("POST", "/goal"):
            return self.goal(body)
        if method == "GET" and path.startswith("/jobs/"):
            with self.lock:
                entry = self.jobs.get(path.removeprefix("/jobs/"))
                if entry is not None:
                    return 200, dict(entry)
        raise RequestError(404, "not_found")

    def telemetry(self):
        with self.lock:
            recent = self.jobs.get(self.latest_job_id)
            response = {
                "enabled": self.fixture is not None, "fresh": False, "frame": FRAME,
                "mode": "mock_only" if self.fixture is not None else "coordinate_blocked",
                "real_route_blocked": True, "goal": self.preview,
                "latest_job": dict(recent) if recent else None,
                "route_fresh": False, "perception_fresh": False,
            }
        if self.fixture is not None:
            try:
                self.fixture.validate_start()
            except RequestError:
                return response
            response.update(x=self.fixture.start.x, y=self.fixture.start.y, speed=0.0, fresh=True)
        return response

    def goal(self, body):
        coordinates = validate_goal(body)
        if not body["dispatch"]:
            with self.lock:
                self.preview = {key: body[key] for key in ("x", "y", "yaw", "frame_id", "dispatch")}
            return 200, {"queued": False, "dispatch": False, "state": "preview_only",
                         "route_accepted": None, "real_route_blocked": True}
        if self.fixture is None:
            raise RequestError(409, "coordinate_identity_unverified")
        pose = self.fixture.goal(*coordinates)
        request_id = body.get("request_id")
        with self.lock:
            previous = self.duplicate(request_id, coordinates)
            if previous is not None:
                return 200, {**previous, "duplicate": True}
            if len(self.jobs) >= MAX_JOBS:
                raise RequestError(503, "offline_job_capacity_reached")
            job_id = uuid.uuid4().hex
            job = {
                "id": job_id, "request_id": request_id, "queued": True, "dispatch": True,
                "state": "queued", "route_accepted": None, "map_id": MAP_ID,
                "mock_only": True, "real_route_blocked": True, "status_path": f"/jobs/{job_id}",
            }
            self.jobs[job_id] = job
            if request_id is None:
                self.legacy[coordinates] = (time.monotonic(), job_id)
            else:
                self.request_ids[request_id] = (coordinates, job_id)
            self.latest_job_id = job_id
            initial = {**job, "duplicate": False}
            self.worker.submit(self.route, job_id, pose)
            return 202, initial

    def duplicate(self, request_id, coordinates):
        if request_id is not None:
            known = self.request_ids.get(request_id)
            if known is None:
                return None
            previous, job_id = known
            if previous != coordinates:
                raise RequestError(409, "request_id_conflict")
            return self.jobs[job_id]
        previous = self.legacy.get(coordinates)
        if previous is not None and time.monotonic() - previous[0] <= DEDUPE_SECONDS:
            return self.jobs[previous[1]]
        return None

    def route(self, job_id, pose):
        with self.lock:
            self.jobs[job_id]["state"] = "requesting_mock_route"
        payload = {
            "header": {"frame_id": FRAME, "stamp": {"sec": 0, "nanosec": 0}},
            "option": {"allow_goal_modification": False},
            "goal": pose.to_route_pose(),
            "waypoints": [],
        }
        try:
            status, result = request_http(self.backend, "POST", ENDPOINT, payload, self.timeout)
            if status != 200:
                update = {"state": "communication_failure", "upstream_http_status": status}
            else:
                reply = result.get("status") if isinstance(result, dict) else None
                if (not isinstance(reply, dict) or type(reply.get("success")) is not bool
                        or type(reply.get("code")) is not int or not isinstance(reply.get("message"), str)):
                    update = {"state": "invalid_mock_reply"}
                else:
                    accepted = reply["success"]
                    update = {"state": "route_accepted" if accepted else "route_rejected",
                              "route_accepted": accepted, "route_status": reply}
        except TimeoutError:
            update = {"state": "route_timeout"}
        except (OSError, http.client.HTTPException):
            update = {"state": "communication_failure"}
        except ValueError:
            update = {"state": "invalid_mock_reply"}
        with self.lock:
            self.jobs[job_id].update(update)


@contextmanager
def offline_system(*, fixture=None, scenario="normal", timeout=0.25, tcp=False):
    # The route destination is always the in-process mock over an in-memory HTTP transport.
    # No URL, ROS adapter, service name override, or real mode is configurable.
    with ExitStack() as stack:
        mock = MockRouteService(scenario)
        backend = HTTPPeer(mock if fixture is not None and scenario != "connection_failure" else None)
        stack.callback(backend.close)
        adapter = Adapter(fixture, backend, timeout)
        stack.callback(adapter.close)
        frontend = HTTPPeer(adapter)
        stack.callback(frontend.close)
        if tcp:
            stack.enter_context(serve_tcp(adapter))
        yield frontend, mock


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", action="store_true", help="allow only authored synthetic start and stops")
    args = parser.parse_args()
    with offline_system(fixture=Fixture() if args.fixture else None, tcp=True):
        print("Offline adapter: http://127.0.0.1:8765 | CONTROL_BLOCKED DRIVING_PERMITTED=false", flush=True)
        threading.Event().wait()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
