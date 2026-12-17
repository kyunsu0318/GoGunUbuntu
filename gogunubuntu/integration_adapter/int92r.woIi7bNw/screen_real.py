"""Check the two surveyed road edges of the 15 INT92L pairs for legal fixture placement."""
import json
from pathlib import Path
import sys

import numpy as np
from shapely.geometry import LineString, Point

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
sys.path.insert(0, str(BASE / "int92m.aBPwExG5"))
import int92m as builder

prior = builder.prior
OLD = BASE / "int92l.CmuLyvfs/verification.json"
SETTINGS = BASE / "int92q.Q6wO8Li6/run.iKq0rIhe/stopped/live_parameters.json"
PARK = "avoidance.target_filtering.parked_vehicle."


def one_side(center, other, groups, side, windows, settings):
    half = 0.9
    envelope = settings["avoidance.target_object.car.envelope_buffer_margin"]
    shoulder = settings[PARK + "min_road_shoulder_width"]
    center_min = settings[PARK + "th_offset_from_centerline"]
    ratio_min = settings[PARK + "th_shiftable_ratio"]
    all_outer = [LineString(p[3][:, :2]) for p in groups[0]]
    # Bound distance to the outer boundary using the known projected raw edges.
    # Determinate complete sections are used for the parking and passing checks.
    rows = []
    coverage = 0
    for lo, hi in windows:
        grid = prior.grid(lo, hi)
        for s in (grid[1:] + grid[:-1]) / 2:
            coverage += 1
            active = [[p for p in group if p[0] <= s <= p[1]] for group in groups]
            if any(len(group) != 1 for group in active):
                continue
            section = prior.cross_section(center, s, [group[0][3] for group in active] + [other])
            if section is None:
                continue
            points, mid, normal = section
            outer, shared, far, target = (points[:, :2] - mid[:2]) @ normal * (1 if side == "left" else -1)
            if not outer < 0 < shared < target < far:
                continue
            # The orthogonal section limits the physical center offset. The parking model measures
            # nearest 2D distance from the centerline to the outer line plus fallback shoulder.
            nearest_outer = min(line.distance(Point(mid[:2])) for line in all_outer)
            denominator = nearest_outer - half + shoulder
            if denominator <= 0:
                continue
            maximum = -outer - half - envelope
            required = max(center_min, ratio_min * denominator)
            rows.append((float(maximum), float(required), float(maximum / denominator), float(far)))
    return {"station_samples": coverage, "ordered_samples": len(rows),
            "max_geometric_offset_m": max((r[0] for r in rows), default=None),
            "min_parking_offset_m": min((r[1] for r in rows), default=None),
            "max_shiftable_ratio": max((r[2] for r in rows), default=None),
            "min_offset_shortfall_m": min((r[1] - r[0] for r in rows), default=None),
            "sections_passing_parking": sum(r[0] > r[1] for r in rows)}


def main():
    audit = prior.read(OLD)
    settings = prior.read(SETTINGS)
    links, marks = prior.records("link"), prior.records("lane_boundary")
    rows = []
    for row in audit["candidates"]:
        forward = builder.candidate_geometry(row, links, marks)
        inverse = {**row, "source": row["destination"], "destination": row["source"],
                   "side": "left" if row["side"] == "right" else "right"}
        reverse = builder.candidate_geometry(inverse, links, marks)
        evidence = []
        for local_row, (center, other, groups) in ((row, forward), (inverse, reverse)):
            runs = [(a, b) for a, b, obj, _ in groups[1] if obj["lane_shape"] == ["broken"]
                    and not obj.get("pass_restr")]
            evidence.append(one_side(center, other, groups, local_row["side"], runs, settings))
        length_pass = any(r["geometry_screen"] for r in row["broken_runs"])
        permitted = row["forward_allowed_mgeo"] and row["reverse_allowed_mgeo"] and row["same_direction"]
        parking_pass = any(r["sections_passing_parking"] for r in evidence)
        eligible = permitted and length_pass and row["boundary_verified"] and not row["junction_evidence"]
        rows.append({"source": row["source"], "destination": row["destination"],
                     "length_and_avoid_return_screen": length_pass, "boundary_verified": row["boundary_verified"],
                     "junction_evidence": row["junction_evidence"], "both_directions_allowed": permitted,
                     "directional_double_stripe": any(m["shape"] not in (["solid"], ["broken"])
                                                      for group in row["mark_groups"] for m in group),
                     "both_outer_edges": evidence, "eligible_before_parking": eligible,
                     "screen_pass": eligible and parking_pass})
    assert len(rows) == 15
    result = {"candidate_pairs": rows, "pairs_passing_length_and_boundary_no_junction":
              [x["source"] for x in rows if x["eligible_before_parking"]],
              "selected": [x["source"] for x in rows if x["screen_pass"]],
              "outer_geometry_basis": "MGeo measured boundaries; no assumed pavement outside the marked corridor",
              "installed_parking_thresholds": {k: v for k, v in settings.items() if k.startswith(PARK)}}
    (HERE / "real_screen.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
