"""Extract INT92P evidence without replaying the trial."""
import json
from pathlib import Path

from cdr_path import decode
from geometry import map_geometry, nearest
from placement import distances, lane_geometry
from scenarios import go_no_go, lane_change_debug, parking_survey, stop_profile

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
RUN = BASE / "int92p.VNiLwyw7/run.PG7SzX1r"
OSM = BASE / "int92m.aBPwExG5/int92m_vector_fixture.osm"


def load(file):
    return json.loads((RUN / (file + ".json")).read_text())


def main():
    result, fixture = load("result"), load("fixture")
    debug, rtc = load("avoidance_debug")["records"], load("rtc_report")["observed_messages"]
    log = (RUN / "behavior_planner.log").read_text()
    track = map_geometry(OSM)
    ref = [p[:2] for p in track[0]]
    project = lambda p: nearest((p["x"], p["y"]), ref)[2]
    live = load("live_parameters")
    parking = parking_survey(lane_geometry(OSM), distances(live), live,
                             project(fixture["start"]), project(fixture["goal"]))
    normal, final, candidate = (
        decode((RUN / (name + ".cdr")).read_bytes(), lane_ids=not name.startswith("candidate"))
        for name in ("behavior_path", "blocked_path", "candidate_static_obstacle_avoidance")
    )
    obstacle = tuple(fixture["obstacle"][k] for k in ("x", "y", "yaw"))
    stop = stop_profile(normal, final, obstacle, track, result["path_geometry"]["scoring"]["vehicle"],
                        fixture["start"])
    factors = [f for k, messages in debug.items() if k.startswith("obstacle:") and "/planning_factors/static" in k
               for m in messages[-1:] for f in m.get("factors", []) if f.get("behavior") == 3]
    flags = "avoidance_by_lane_change"
    evidence = {"source": str(RUN), "classification": result["planner_exclusion_markers"],
                "manual_policy": live["avoidance.target_filtering.avoidance_for_ambiguous_vehicle.policy"],
                "go_no_go": go_no_go(log),
                "observed_rtc_requested_statuses": [s for k, messages in rtc.items()
                                                    if k.startswith("obstacle:") and "/cooperate_status/static" in k
                                                    for m in messages for s in m.get("statuses", [])],
                "stop_control_points": [c for f in factors for c in f["control_points"]],
                "archived_normal_stop": stop, "parking_preflight": parking,
                "avoidance_by_lane_change": lane_change_debug(debug, log, result["candidate_counts"][flags]),
                "historical_static_candidate": result["path_geometry"]["candidates"]["static_obstacle_avoidance"],
                "historical_candidate_final_lateral_from_center_m": nearest(candidate[-1][:2], ref)[1],
                "historical_final_path_geometry": result["path_geometry"]["final"]}
    (HERE / "analysis.json").write_text(json.dumps(evidence, indent=2, allow_nan=False) + "\n")
    print(json.dumps({key: evidence[key] for key in ("archived_normal_stop", "parking_preflight",
                                                     "go_no_go", "avoidance_by_lane_change")}, indent=2))
    assert stop["planned_stop_before_object"] and stop["stop_speed_mps"] == 0.0
    assert not parking["placement"]


if __name__ == "__main__":
    main()
