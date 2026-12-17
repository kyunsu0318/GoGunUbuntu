#!/usr/bin/env bash
set -Eeo pipefail
stage=$1
cd -- "$stage"
mkdir out
children=()
phase=setup
cleanup() {
  local code=$?
  trap - EXIT
  for child in "${children[@]}"; do kill -TERM "$child" 2>/dev/null || true; done
  for child in "${children[@]}"; do wait "$child" 2>/dev/null || true; done
  if [[ ! -f "$stage/out/result.json" ]]; then
    status=FAIL
    [[ $phase == behavior ]] && status=PARTIAL
    printf '{"status":"%s","phase":"%s","exit_code":%s,"driving_permitted":false,"control":"CONTROL_BLOCKED"}\n' "$status" "$phase" "$code" >"$stage/out/result.json"
  fi
  exit "$code"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
source /opt/ros/humble/setup.bash
source /opt/autoware/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 ENABLE_AGNOCAST=0
export ROS_LOG_DIR="$stage/out/ros" PYTHONDONTWRITEBYTECODE=1
unset CYCLONEDDS_URI
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s RMW_IMPLEMENTATION=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY" "$RMW_IMPLEMENTATION" >out/isolation.txt


phase=domain_preflight
python3 - <<'PY' >out/domain.log 2>&1
import time
import rclpy
rclpy.init(args=[])
node = rclpy.create_node('preflight', namespace='/int92r')
try:
    until = time.monotonic() + 3
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.2)
        foreign = set(node.get_node_names_and_namespaces()) - {('preflight','/int92r')}
        if foreign:
            raise RuntimeError(f'ROS domain 97 already in use: {sorted(foreign)}')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
phase=map_dependencies
map_projection=$(ros2 pkg prefix autoware_map_projection_loader)/lib/autoware_map_projection_loader/autoware_map_projection_loader_node
map_loader=$(ros2 pkg prefix autoware_map_loader)/lib/autoware_map_loader/autoware_lanelet2_map_loader
map_path=$stage/synthetic.osm
projector=$stage/map_projector_info.yaml
"$map_projection" --ros-args -r __ns:=/int92r -r __node:=map_projection_loader \
  -p "lanelet2_map_path:=$map_path" -p "map_projector_info_path:=$projector" \
  -r /map/map_projector_info:=/int92r/map/map_projector_info \
  -r '~/map_projector_info:=/int92r/map/map_projector_info' >out/projection.log 2>&1 &
children+=("$!")
"$map_loader" --ros-args -r __ns:=/int92r -r __node:=lanelet2_map_loader \
  -p "lanelet2_map_path:=$map_path" -p 'lanelet2_map_metadata_path:=""' \
  -p center_line_resolution:=5.0 -p allow_unsupported_version:=true \
  -p use_waypoints:=true -p enable_selected_map_loading:=false \
  -r /map/map_projector_info:=/int92r/map/map_projector_info \
  -r /map/vector_map:=/int92r/map/vector_map \
  -r output/lanelet2_map:=/int92r/map/vector_map >out/map_loader.log 2>&1 &
children+=("$!")
phase=synthetic_native_route
timeout --kill-after=5s 60s cmake -S "$stage" -B "$stage/build" >out/build.log 2>&1
timeout --kill-after=5s 150s cmake --build "$stage/build" -j2 >>out/build.log 2>&1
cd out
timeout --signal=TERM --kill-after=5s 50s "$stage/build/route_check" >route.log 2>&1
printf 'INT92R synthetic native map and routing PASS\n'
phase=behavior
for scenario in normal_lane_change parked; do
  mkdir "$scenario"
  (
    cd "$scenario"
    cp ../route_report.json ../normal_route_segments.json .
    timeout --signal=TERM --kill-after=8s 150s python3 "$stage/behavior.py" "$map_path" "$scenario" >behavior_driver.log 2>&1
  ) || printf '%s exit=%s\n' "$scenario" "$?" >&2
done
python3 - <<'PYQ'
import json
from pathlib import Path
cases = {}
for name in ("normal_lane_change", "parked"):
    p = Path(name) / "result.json"
    cases[name] = json.loads(p.read_text()) if p.exists() else {"status": "NOT_VERIFIED"}
report = {"status": "PARTIAL", "real_map": "NO_ELIGIBLE_PARKING_CORRIDOR",
          "synthetic_algorithm": "PASS" if all(v["status"] == "PASS" for v in cases.values()) else "NOT_VERIFIED",
          "cases": cases, "control": "CONTROL_BLOCKED", "driving_permitted": False,
          "pcd_registration": "UNRESOLVED", "real_erp42_dimensions": "UNVERIFIED"}
Path("result.json").write_text(json.dumps(report, indent=2) + "\n")
print(f"INT92R PARTIAL | synthetic={report['synthetic_algorithm']} | real_map=NO_ELIGIBLE_PARKING_CORRIDOR")
raise SystemExit(2)
PYQ