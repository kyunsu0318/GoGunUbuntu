import json
import threading
import urllib.request
import urllib.error
from uuid import uuid4
from jobs_api import Handler, ThreadingHTTPServer
from model import generate_customer

server = ThreadingHTTPServer(
    ("127.0.0.1", 0), Handler
)

thread = threading.Thread(
    target=server.serve_forever,
    daemon=True
)
thread.start()

URL = f"http://127.0.0.1:{server.server_port}"

def call(path, data=None):
    req = urllib.request.Request(
        URL + path,
        data=None if data is None else json.dumps(data).encode(),
        headers={"Content-Type": "application/json"}
    )
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            return r.status, json.load(r)
    except urllib.error.HTTPError as e:
        return e.code, json.load(e)

try:
    status, m = call("/map")
    assert status == 200 and m["test_only"]

    points = [
        (p["x"], p["y"]) for p in m["stops"]
    ]

    customer = generate_customer("INT75", points)
    customer["limit"] = 80

    status, r = call("/jobs", customer)
    assert status == 200
    assert not r["driving_permitted"]
    jid = r["id"]

    print("CUSTOMER:", customer)

    status, job = call("/jobs/" + jid)
    assert status == 200
    assert job["reason"] == "OFFLINE_TEST_ONLY"
    assert job["soc"] == customer["initial_soc"]

    assert call("/jobs", customer)[1]["id"] == jid

    for change in [
        {"frame_id": "odom"},
        {"x": 999999},
        {"initial_soc": 101},
        {"limit": 20},
        {"x": float("nan")},
        {"request_id": "invalid"}
    ]:
        bad = dict(customer, request_id=str(uuid4()))
        bad.update(change)
        assert call("/jobs", bad)[0] == 400

    assert call("/jobs", dict(customer, limit=90))[0] == 400
    assert call("/jobs/" + jid + "/payment", {})[0] == 409
    assert call("/jobs/unknown")[0] == 404

    print("INT75 WEBAPP JOB API OFFLINE PASS")
    print("CONTROL_BLOCKED")
    print("DRIVING_PERMITTED=false")

finally:
    server.shutdown()
    server.server_close()
    thread.join()
