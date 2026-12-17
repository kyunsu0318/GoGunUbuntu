"""Read Hjb and ERP42 map evidence without projecting customer coordinates."""
import ast
import hashlib
import json
import math
import runpy
from pathlib import Path

from city30_checks import CHECKS, ERP42, LIVE, SOURCE


def main():
    kcity = runpy.run_path(str(LIVE / "kcity.py"))
    path, stops = kcity["PATH"], kcity["STOPS"]
    start, goal = kcity["HOME"], CHECKS["DESTINATION"]
    builder = ERP42 / "04_map_planning/build_city_map.py"
    offsets = {
        target.id: ast.literal_eval(node.value)
        for node in ast.parse(builder.read_bytes()).body if isinstance(node, ast.Assign)
        for target in node.targets if isinstance(target, ast.Name) and target.id in ("DX", "DY")
    }
    tools = Path.home() / "morai_ws/tools"
    required = [
        tools / "kcity_loop/kcity_loop_candidate.json",
        tools / "kcity_loop/kcity_loop_geometry.json",
        tools / "kcity_city/city30_final_review_1797142625121323453/city30_release_1797146685363937348.json",
        Path.home() / "city30_checkpoints/20261214_060243_579490/manifest.json",
    ]
    report = {
        "scope": "Hjb LIVE and ERP42 CITY30 only",
        "csv_sha256": hashlib.sha256((LIVE / "path.csv").read_bytes()).hexdigest(),
        "erp42_source_sha256": hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
        "web_path_rows": len(path),
        "web_path_xy_range": [[min(axis), max(axis)] for axis in zip(*path)],
        "web_garage_csv_xy": start,
        "web_candidate_count": len(stops),
        "erp42_fixed_goal_xy": goal,
        "nearest_web_candidate_distance_raw_xy": round(min(math.dist(p, goal) for p in stops), 3),
        "candidates_matching_erp42_fixed_goal_under_identity": sum(
            CHECKS["goal_matches"]({"frame": "map", "goal_xy": p}) for p in stops
        ),
        "erp42_builder_offsets_observed_not_applied": offsets,
        "tracked_tree_map_assets": [
            str(p.relative_to(ERP42)) for p in sorted(ERP42.rglob("*")) if p.is_file()
            and (p.suffix.lower() in (".osm", ".pcd") or "map_projector" in p.name)
        ],
        "expected_host_artifacts_present": {str(p): p.is_file() for p in required},
        "coordinate_identity_verified": False,
        "garage_is_actual_erp42_start_verified": False,
        "approved_real_stops": [],
        "erp42_route_geometry_verified": False,
        "real_route_blocked": True,
    }
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
