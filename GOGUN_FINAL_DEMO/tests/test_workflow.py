"""Offline fixture checks only; no ROS, MORAI, network or payment provider."""
import copy
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "webapp"))
from charge_model import advance_soc, mock_receipt, verify_report
from model import Demo
from kcity import STOPS

def fixture():
    goal = dict(x=10., y=20., z=0., yaw=0., frame_id="map")
    job = dict(request_id="demo", created_at=1, goal=goal)
    route = dict(connected=True, official_stop=True, paused=True, route_state="ARRIVED",
                 updated_at=100, goal=goal.copy())
    report = dict.fromkeys(("trial_pass", "destination_arrived", "parked_restored", "hold_confirmed",
        "official_stop_restored", "pause_ack", "producer_restored", "original_latch_preserved"), True)
    report.update(writer_exitcode=0, production_drive_authorized=False,
        measurements=dict(state="STOPPED", speed=.0001, brake=1., routing_state="ARRIVED",
          stop_trigger="GOAL_ARRIVED", arrival_confirmed=True,
          map_end=dict(frame="map", xy=[10., 20.], goal_xy=[10., 20.])))
    telemetry = dict(localization_fresh=True, morai_fresh=True, frame="map", x=10., y=20.,
                     dispatch_enabled=False, vehicle_command_publishing=False,
                     morai=dict(speed_kmh=.0001, brake=1.))
    return job, report, route, telemetry

class Workflow(unittest.TestCase):
    def test_existing_web_demo_20_to_80_and_payment(self):
        d = Demo(goal=STOPS[0], initial_soc=20, limit=80, start=100, running=True)
        self.assertEqual(d.snapshot(100)["soc"], 20)
        self.assertEqual(d.snapshot(103)["phase"], "driving")
        self.assertEqual(d.snapshot(130)["soc"], 50)
        self.assertEqual(d.snapshot(140)["phase"], "payment")
        self.assertEqual(d.snapshot(140)["soc"], 80)
        d.paid, d.paid_at = True, 140
        self.assertTrue(d.snapshot(141)["paid"])
        self.assertEqual(d.snapshot(153)["phase"], "done")

    def test_virtual_charge_20_to_80(self):
        soc = 20
        for _ in range(60):
            soc = advance_soc(20, 80, soc, 1)
        self.assertEqual(soc, 80)
        self.assertEqual(advance_soc(20, 80, soc, 1), 80)
        receipt = mock_receipt("test", 20, 80, soc)
        self.assertEqual(receipt["kwh"], 36)
        self.assertEqual(receipt["amount_krw"], 11520)
        self.assertEqual(receipt, mock_receipt("test", 20, 80, soc))

    def test_early_payment_rejected(self):
        with self.assertRaises(ValueError):
            mock_receipt("test", 20, 80, 79)

    def test_stale_charge_rejected(self):
        with self.assertRaises(ValueError):
            advance_soc(20, 80, 20, 4)

    def test_arrival_proof(self):
        self.assertEqual(verify_report(*fixture(), 10, 101)["arrival_error_m"], 0)

    def test_failed_report_rejected(self):
        job, report, route, telem = fixture()
        report["trial_pass"] = False
        with self.assertRaises(ValueError):
            verify_report(job, report, route, telem, 10, 101)

    def test_wrong_goal_rejected(self):
        job, report, route, telem = fixture()
        route["goal"]["x"] = 30
        with self.assertRaises(ValueError):
            verify_report(job, report, route, telem, 10, 101)

    def test_vehicle_moving_rejected(self):
        job, report, route, telem = fixture()
        telem["morai"]["speed_kmh"] = 1
        with self.assertRaises(ValueError):
            verify_report(job, report, route, telem, 10, 101)

    def test_stale_or_unpaused_rejected(self):
        for key, value in (("updated_at", 1), ("paused", False), ("official_stop", False)):
            with self.subTest(key=key):
                job, report, route, telem = fixture()
                route[key] = value
                with self.assertRaises(ValueError):
                    verify_report(job, report, route, telem, 10, 101)

    def test_old_report_rejected(self):
        with self.assertRaises(ValueError):
            verify_report(*fixture(), 0, 101)

if __name__ == "__main__":
    unittest.main(verbosity=2)
