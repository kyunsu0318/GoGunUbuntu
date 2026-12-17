import math
import json
from uuid import UUID, uuid4
from threading import Lock
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# OFFLINE TEST ONLY: 실제 정차 승인 좌표가 아님

from pathlib import Path

CANDIDATES = json.loads(
    Path(__file__).with_name(
        "candidate_stops.json"
    ).read_text()
)["stops"]

STOP_META = {
    (c["x"], c["y"]): c for c in CANDIDATES
}

STOPS = list(STOP_META)
assert len(STOPS) == 75


jobs = {}
requests = {}
lock = Lock()

def create_job(d):
    if d.get("frame_id") != "map":
        raise ValueError("INVALID_FRAME")

    x, y = d["x"], d["y"]

    if any(type(v) not in (int, float) for v in (x, y)):
        raise ValueError("INVALID_COORDINATE")

    if not all(math.isfinite(v) for v in (x, y)):
        raise ValueError("INVALID_COORDINATE")

    if (x, y) not in STOPS:
        raise ValueError("UNAPPROVED_STOP")

    soc = d["initial_soc"]
    limit = d["limit"]

    if type(soc) is not int or not 0 <= soc <= 40:
        raise ValueError("INVALID_SOC")

    if type(limit) is not int or not 50 <= limit <= 100:
        raise ValueError("INVALID_LIMIT")

    request_id = str(UUID(d["request_id"]))
    fingerprint = (x, y, soc, limit)

    with lock:
        if request_id in requests:
            old, jid = requests[request_id]

            if old != fingerprint:
                raise ValueError("REQUEST_CONFLICT")

            return jobs[jid]

        jid = str(uuid4())

        job = dict(
            id=jid,
            request_id=request_id,
            frame_id="map",
            goal_x=x,
            goal_y=y,
            goal_z=STOP_META[(x,y)]["z"],
            goal_yaw=STOP_META[(x,y)]["yaw"],
            lanelet_id=STOP_META[(x,y)]["lanelet_id"],
            stop_approved=False,
            x=0.0,
            y=0.0,
            speed=0.0,
            soc=soc,
            limit=limit,
            progress=0.0,
            kwh=0.0,
            amount=0,
            power=0,
            lane="미수신",
            signal="미수신",
            obstacle="미수신",
            paid=False,
            phase="failed",
            reason="OFFLINE_TEST_ONLY",
            telemetry_valid=False,
            driving_permitted=False
        )

        jobs[jid] = job
        requests[request_id] = (fingerprint, jid)
        return job


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, data):
        b = json.dumps(
            data, ensure_ascii=False, allow_nan=False
        ).encode()

        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        if self.path == "/map":
            self.reply(200, {
                "stops": [
                    {"x": x, "y": y} for x, y in STOPS
                ],
                "test_only": True
            })
        elif self.path.startswith("/jobs/"):
            jid = self.path.split("/")[-1]
            job = jobs.get(jid)
            self.reply(
                200 if job else 404,
                job or {"error": "NOT_FOUND"}
            )
        else:
            self.reply(404, {"error": "NOT_FOUND"})

    def do_POST(self):
        try:
            if self.path.endswith("/payment"):
                self.reply(409, {
                    "error": "PAYMENT_DISABLED"
                })
                return

            if self.path != "/jobs":
                self.reply(404, {"error": "NOT_FOUND"})
                return

            n = int(self.headers["Content-Length"])

            if not 0 < n <= 8192:
                raise ValueError("INVALID_BODY_SIZE")

            d = json.loads(self.rfile.read(n))

            if not isinstance(d, dict):
                raise ValueError("INVALID_BODY")

            job = create_job(d)

            self.reply(200, {
                "id": job["id"],
                "test_only": True,
                "driving_permitted": False
            })

        except (ValueError, KeyError, TypeError) as e:
            self.reply(400, {"error": str(e)})

    def log_message(self, *args):
        pass
