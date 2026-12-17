import json
import math
import runpy
import subprocess
import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor

from adapter import offline_system
from city30_checks import LIVE
from mock_route import Fixture, Pose
from offline_http import OfflineHTTPConnection, request_http

TERMINAL = {"route_accepted", "route_rejected", "route_timeout", "communication_failure", "invalid_mock_reply"}


def goal(x=10.0, y=5.0, yaw=0.0, **extra):
    return {"x": x, "y": y, "yaw": yaw, "frame_id": "map", "dispatch": True, **extra}


class OfflineIntegration(unittest.TestCase):
    def system(self, fixture=Fixture(), **kwargs):
        return offline_system(fixture=fixture, **kwargs)

    def post(self, socket_path, body):
        return request_http(socket_path, "POST", "/goal", body)

    def wait_for_result(self, socket_path, job_id):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            status, job = request_http(socket_path, "GET", f"/jobs/{job_id}")
            self.assertEqual(status, 200)
            if job["state"] in TERMINAL:
                return job
            time.sleep(0.01)
        self.fail(f"job {job_id} failed to reach terminal state")

    def assert_queued(self, socket_path, body):
        status, job = self.post(socket_path, body)
        self.assertEqual(status, 202)
        self.assertEqual(job["state"], "queued")
        self.assertTrue(job["queued"])
        self.assertIsNone(job["route_accepted"])
        return job

    def test_all_41_unmodified_hjb_candidates_are_blocked(self):
        src = runpy.run_path(str(LIVE / "kcity.py"))
        with self.system(fixture=None) as (sock, mock):
            _, telemetry = request_http(sock, "GET", "/telemetry")
            self.assertFalse(telemetry["enabled"])
            self.assertFalse(telemetry["fresh"])
            self.assertTrue(telemetry["real_route_blocked"])
            self.assertEqual(len(src["STOPS"]), 41)
            for x, y in src["STOPS"]:
                i = src["INDEX"][(x, y)]
                nx, ny = src["PATH"][i + 1]
                with self.subTest(x=x, y=y):
                    status, result = self.post(sock, goal(x, y, math.atan2(ny - y, nx - x)))
                    self.assertEqual(status, 409)
                    self.assertEqual(result["error"], "coordinate_identity_unverified")
                    self.assertFalse(result["queued"])
            self.assertEqual(mock.calls, [])

    def test_preview_does_not_queue(self):
        with self.system(fixture=None) as (sock, mock):
            status, result = self.post(sock, goal(120, 1400, 0) | {"dispatch": False})
            self.assertEqual(status, 200)
            self.assertEqual(result["state"], "preview_only")
            self.assertFalse(result["queued"])
            self.assertIsNone(result["route_accepted"])
            self.assertEqual(mock.calls, [])
            _, telemetry = request_http(sock, "GET", "/telemetry")
            self.assertEqual(telemetry["goal"]["y"], 1400)
            self.assertIsNone(telemetry["latest_job"])

    def test_original_hjb_customer_generator_to_http_boundary(self):
        payload = subprocess.check_output([
            sys.executable, "-B", str(LIVE / "generate_request.py"), "INT-3",
        ], text=True)
        customer = json.loads(payload)
        source = runpy.run_path(str(LIVE / "kcity.py"))
        xy = customer["x"], customer["y"]
        self.assertIn(xy, source["STOPS"])
        self.assertEqual(customer["frame_id"], "map")
        self.assertIn(customer["initial_soc"], range(41))
        nx, ny = source["PATH"][source["INDEX"][xy] + 1]
        body = goal(*xy, math.atan2(ny - xy[1], nx - xy[0]))
        with self.system(fixture=None) as (peer, mock):
            status, result = self.post(peer, body)
            self.assertEqual(status, 409)
            self.assertEqual(result["error"], "coordinate_identity_unverified")
            self.assertEqual(mock.calls, [])

    def test_fixture_start_and_two_dynamic_goals(self):
        for xy_yaw, z in [((10, 5, 0), 0.25), ((20, 8, math.pi / 2), 0.5)]:
            with self.subTest(goal=xy_yaw), self.system(scenario="slow") as (sock, mock):
                _, telemetry = request_http(sock, "GET", "/telemetry")
                self.assertTrue(telemetry["enabled"])
                self.assertTrue(telemetry["fresh"])
                self.assertEqual((telemetry["x"], telemetry["y"]), (2, 5))
                queued = self.assert_queued(sock, goal(*xy_yaw))
                finished = self.wait_for_result(sock, queued["id"])
                self.assertEqual(finished["state"], "route_accepted")
                self.assertTrue(finished["route_accepted"])
                self.assertTrue(finished["real_route_blocked"])
                self.assertEqual(len(mock.calls), 1)
                payload = mock.calls[0]
                self.assertEqual(payload["header"]["frame_id"], "map")
                self.assertEqual(payload["goal"]["position"], dict(zip(("x", "y", "z"), (*xy_yaw[:2], z))))
                self.assertAlmostEqual(payload["goal"]["orientation"]["z"], math.sin(xy_yaw[2] / 2))
                self.assertAlmostEqual(payload["goal"]["orientation"]["w"], math.cos(xy_yaw[2] / 2))
                self.assertEqual(payload["waypoints"], [])
                self.assertFalse(payload["option"]["allow_goal_modification"])
                self.assertNotIn("start", payload)

    def test_rejections_remain_distinct_from_queue_ack(self):
        for scenario, body, code in [
            ("normal", goal(22, 12, 0), "no_mock_route"),
            ("already_set", goal(), "route_not_unset"),
        ]:
            with self.subTest(scenario=scenario), self.system(scenario=scenario) as (sock, mock):
                queued = self.assert_queued(sock, body)
                finished = self.wait_for_result(sock, queued["id"])
                self.assertEqual(finished["state"], "route_rejected")
                self.assertFalse(finished["route_accepted"])
                self.assertEqual(finished["route_status"]["message"], code)
                self.assertEqual(len(mock.calls), 1)

    def test_invalid_coordinates_frame_stop_and_yaw(self):
        cases = [
            (goal() | {"x": True}, "invalid_coordinates"),
            (goal() | {"x": "10"}, "invalid_coordinates"),
            (goal() | {"frame_id": "base_link"}, "invalid_frame"),
            (goal(300, -20), "unknown_stop"),
            (goal(15, 5), "stop_not_allowed"),
            (goal(20, 8, 0), "wrong_stop_heading"),
            (goal() | {"dispatch": 1}, "dispatch_must_be_boolean"),
            (goal() | {"start": {"x": 2, "y": 5}}, "invalid_goal_fields"),
        ]
        with self.system() as (sock, mock):
            for body, error in cases:
                with self.subTest(error=error):
                    status, response = self.post(sock, body)
                    self.assertIn(status, (400, 422))
                    self.assertEqual(response["error"], error)
                    self.assertFalse(response["queued"])
            conn = OfflineHTTPConnection(sock)
            try:
                conn.request("POST", "/goal", '{"x":NaN}', {"Content-Type": "application/json"})
                response = conn.getresponse()
                self.assertEqual(response.status, 400)
                self.assertEqual(json.load(response)["error"], "invalid_json")
            finally:
                conn.close()
            self.assertEqual(mock.calls, [])

    def test_invalid_starts_are_blocked_before_any_route_call(self):
        for fixture, code in [
            (Fixture(fresh=False), "stale_start"),
            (Fixture(start_frame="odom"), "invalid_start_frame"),
            (Fixture(start=Pose(2, 7, 0.25, 0)), "start_off_fixture_lane"),
            (Fixture(start=Pose(2, 5, 0.25, math.pi)), "start_off_fixture_lane"),
            (Fixture(start=Pose(2, 5, math.inf, 0)), "invalid_start"),
        ]:
            with self.subTest(error=code), self.system(fixture=fixture) as (sock, mock):
                status, result = self.post(sock, goal())
                self.assertIn(status, (409, 422))
                self.assertEqual(result["error"], code)
                self.assertEqual(mock.calls, [])

    def test_legacy_and_explicit_duplicate_calls_are_atomic(self):
        for extras in ({}, {"request_id": "customer-009"}):
            with self.subTest(extras=extras), self.system(scenario="slow") as (sock, mock):
                body = goal(**extras)
                with ThreadPoolExecutor(max_workers=4) as pool:
                    replies = list(pool.map(lambda _: self.post(sock, body), range(4)))
                self.assertEqual(sorted(status for status, _ in replies), [200, 200, 200, 202])
                self.assertEqual(sum(result["duplicate"] for _, result in replies), 3)
                ids = {result["id"] for _, result in replies}
                self.assertEqual(len(ids), 1)
                job = self.wait_for_result(sock, ids.pop())
                self.assertTrue(job["route_accepted"])
                self.assertEqual(len(mock.calls), 1)
                if extras:
                    status, conflict = self.post(sock, goal(20, 8, math.pi / 2, **extras))
                    self.assertEqual(status, 409)
                    self.assertEqual(conflict["error"], "request_id_conflict")
                    self.assertEqual(len(mock.calls), 1)

    def test_transport_failure_http_error_and_invalid_response(self):
        for scenario, expected, count in [
            ("connection_failure", "communication_failure", 0),
            ("http_failure", "communication_failure", 1),
            ("invalid_reply", "invalid_mock_reply", 1),
        ]:
            with self.subTest(scenario=scenario), self.system(scenario=scenario) as (sock, mock):
                queued = self.assert_queued(sock, goal())
                terminal = self.wait_for_result(sock, queued["id"])
                self.assertEqual(terminal["state"], expected)
                self.assertIsNone(terminal["route_accepted"])
                self.assertEqual(len(mock.calls), count)
                if scenario == "http_failure":
                    self.assertEqual(terminal["upstream_http_status"], 503)

    def test_timeout_unknown_late_acceptance_and_no_retry(self):
        with self.system(scenario="timeout", timeout=0.1) as (sock, mock):
            body = goal(request_id="timed-out")
            queued = self.assert_queued(sock, body)
            terminal = self.wait_for_result(sock, queued["id"])
            self.assertEqual(terminal["state"], "route_timeout")
            self.assertIsNone(terminal["route_accepted"])
            # Mock may commit after the caller timed out. No retry or status overwrite.
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                with mock.lock:
                    if mock.state.state == mock.state.SET:
                        break
                time.sleep(0.01)
            else:
                self.fail("mock never completed its delayed route operation")
            status, repeat = self.post(sock, body)
            self.assertEqual(status, 200)
            self.assertTrue(repeat["duplicate"])
            self.assertEqual(repeat["state"], "route_timeout")
            self.assertIsNone(repeat["route_accepted"])
            self.assertEqual(len(mock.calls), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
