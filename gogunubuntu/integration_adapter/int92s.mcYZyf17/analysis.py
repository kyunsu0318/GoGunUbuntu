"""Audit the recorded INT92R output and distinguish its scenario gate from path quality."""
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
RUN = BASE / "int92r.woIi7bNw/run.TYerv1bU"
sys.path.insert(0, str(BASE / "int92n.u4DG1kK5"))
sys.path.insert(0, str(BASE / "int92q.Q6wO8Li6"))
from cdr_path import decode
from geometry import gap, interpolate, rectangle


def read(path):
    return json.loads(path.read_text())


def original_predicates(out):
    g = out["path_geometry"]
    f = g["final"]
    return {
        "final_exists": bool(f),
        "baseline_intersects_obstacle": g["normal"]["obstacle_intersection_footprints"] > 0,
        "final_lateral_threshold": f["peak_abs_lateral_m"] is not None
            and f["peak_abs_lateral_m"] >= out["shift_threshold_m"],
        "scored_footprints_positive": f["scored_footprints"] > 0,
        "zero_final_overlap": f["obstacle_intersection_footprints"] == 0,
        "zero_boundary_intrusion": f["boundary_intrusions"] == 0,
        "progress_at_least_8m_past_obstacle": f["past_obstacle_m"] >= 8,
        "returned_to_source_footprint": bool(f["returned_to_source_footprint_after_obstacle"]),
        "terminal_return_tolerance": out["terminal_return_deviation_m"] is not None
            and out["terminal_return_deviation_m"] <= out["terminal_return_tolerance_m"],
    }


def history():
    normal = RUN / "normal_lane_change"
    parked = RUN / "parked"
    n = read(normal / "result.json")
    p = read(parked / "result.json")
    old = original_predicates(p)
    assert all(old.values()) == p["final_avoidance_verified"]
    cfg = read(parked / "live_parameters.json")
    markers = n["normal_lane_change_debug"]["module_marker_text"]
    rtc_snapshot = read(normal / "rtc_report.json")["observed_messages"]
    rtc = [status for key, messages in rtc_snapshot.items() if "cooperate_status/lane_change_right" in key
           for m in messages for status in m.get("statuses", [])]
    debug = read(parked / "avoidance_debug.json")["records"]
    factors = [f for k, messages in debug.items() if k.startswith("obstacle:") and "planning_factors" in k
               for m in messages[-1:] for f in m.get("factors", [])]
    samples = decode((parked / "behavior_path.cdr").read_bytes(), lane_ids=True)
    offset = 1.80
    overlap_fixture = rectangle((55.0, offset, 0.0), 2.0, 2.0, 0.9)
    v = p["path_geometry"]["scoring"]["vehicle"]
    baseline_overlap_fixture = sum(gap(rectangle((x, y, yaw), v["front"], v["rear"], v["half_width"]),
                                       overlap_fixture) == 0
                                   for x, y, yaw, _ in interpolate(samples) if x >= 14.8)
    assert baseline_overlap_fixture > 0
    return {"historical_native_route": "PASS_REUSED_INT92R",
            "normal_lane_change": {"geometry": n["normal_lane_change"], "markers": markers,
                                   "rtc_right": rtc, "candidate_counts": n["candidate_counts"]["lane_change_right"]},
            "parked": {"original_predicates": old,
                       "failed_original_predicates": [k for k, v in old.items() if not v],
                       "original_final_avoidance_verified": p["final_avoidance_verified"],
                       "geometry": p["path_geometry"], "terminal_return_m": p["terminal_return_deviation_m"],
                       "stationary_hard_margin_m": cfg["avoidance.target_object.car.lateral_margin.hard_margin_for_parked_vehicle"],
                       "soft_margin_m": cfg["avoidance.target_object.car.lateral_margin.soft_margin"],
                       "envelope_buffer_m": cfg["avoidance.target_object.car.envelope_buffer_margin"],
                       "class_markers": p["planner_exclusion_markers"], "planning_factors": factors},
            "parked_overlap_scenario_dry_check": {"pose_x_m": 55, "pose_y_m": offset,
                                                  "same_archived_baseline_overlap_samples": baseline_overlap_fixture},
            "avoidance_by_lane_change": {"historical": p["avoidance_by_lane_change_diagnostic"],
                                         "captured_settings": {k: v for k, v in cfg.items() if
                                           k.startswith("avoidance_by_lane_change.") and
                                           ("execute" in k or ".car." in k or "simultaneous" in k)}}}


if __name__ == "__main__":
    result = history()
    (HERE / "analysis.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: result[k] for k in ("parked_overlap_scenario_dry_check", "avoidance_by_lane_change")},
                     indent=2))
    print(result["parked"]["failed_original_predicates"])
