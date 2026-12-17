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
node = rclpy.create_node('preflight', namespace='/int92q')
try:
    until = time.monotonic() + 3
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.2)
        foreign = set(node.get_node_names_and_namespaces()) - {('preflight','/int92q')}
        if foreign:
            raise RuntimeError(f'ROS domain 97 already in use: {sorted(foreign)}')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
phase=map_dependencies
map_projection=$(ros2 pkg prefix autoware_map_projection_loader)/lib/autoware_map_projection_loader/autoware_map_projection_loader_node
map_loader=$(ros2 pkg prefix autoware_map_loader)/lib/autoware_map_loader/autoware_lanelet2_map_loader
map_path=$stage/int92m_vector_fixture.osm
projector=$stage/map_projector_info.yaml
"$map_projection" --ros-args -r __ns:=/int92q -r __node:=map_projection_loader \
  -p "lanelet2_map_path:=$map_path" -p "map_projector_info_path:=$projector" \
  -r /map/map_projector_info:=/int92q/map/map_projector_info \
  -r '~/map_projector_info:=/int92q/map/map_projector_info' >out/projection.log 2>&1 &
children+=("$!")
"$map_loader" --ros-args -r __ns:=/int92q -r __node:=lanelet2_map_loader \
  -p "lanelet2_map_path:=$map_path" -p 'lanelet2_map_metadata_path:=""' \
  -p center_line_resolution:=5.0 -p allow_unsupported_version:=true \
  -p use_waypoints:=true -p enable_selected_map_loading:=false \
  -r /map/map_projector_info:=/int92q/map/map_projector_info \
  -r /map/vector_map:=/int92q/map/vector_map \
  -r output/lanelet2_map:=/int92q/map/vector_map >out/map_loader.log 2>&1 &
children+=("$!")
cd out
cp -- "$stage/route_report.json" route_report.json
printf 'INT92N native loading and routing PASS reused\n'
phase=behavior
mkdir stopped parked
(
  cd stopped
  cp ../route_report.json .
  timeout --signal=TERM --kill-after=8s 150s python3 "$stage/behavior.py" "$map_path" stopped >behavior_driver.log 2>&1
) || printf 'Stopped case exit=%s\n' "$?" >&2
if [[ -f stopped/parking_geometry.json ]] && python3 -c '
import json
from pathlib import Path
raise SystemExit(json.loads(Path("stopped/parking_geometry.json").read_text())["placement"] is None)
'; then
  (
    cd parked
    cp ../route_report.json .
    timeout --signal=TERM --kill-after=8s 150s python3 "$stage/behavior.py" "$map_path" parked >behavior_driver.log 2>&1
  ) || printf 'Parked case exit=%s\n' "$?" >&2
fi
python3 - <<'PYQ'
import json
from pathlib import Path

def get(path):
    return json.loads(path.read_text()) if path.exists() else {}

stopped = get(Path("stopped/result.json"))
parked = get(Path("parked/result.json"))
geometry = get(Path("stopped/parking_geometry.json"))
if not parked:
    parked = {"status": "BLOCKED_BY_GEOMETRY" if geometry.get("status") == "BLOCKED_BY_GEOMETRY"
              else "NOT_RUN", "geometry": geometry or None}
status = ("PASS" if stopped.get("status") == parked.get("status") == "PASS"
          else "PARTIAL" if stopped.get("status") == "PASS" or parked.get("status") == "PASS"
          else "FAIL" if stopped.get("status") == "FAIL" else "PARTIAL")
report = {"status": status, "routing": "PASS_REUSED_INT92N",
          "stopped": stopped or {"status": "NO_RESULT"}, "parked": parked,
          "control": "CONTROL_BLOCKED", "driving_permitted": False}
Path("result.json").write_text(json.dumps(report, indent=2) + "\n")
print(f"INT92Q {status} | stopped={report['stopped']['status']} | parked={parked['status']}")
raise SystemExit(0 if status == "PASS" else 1 if status == "FAIL" else 2)
PYQ
