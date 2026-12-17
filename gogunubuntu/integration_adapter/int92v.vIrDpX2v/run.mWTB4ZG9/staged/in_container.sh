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
printf "%s\n" "$$" > "$stage/supervisor.pid"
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
node = rclpy.create_node('preflight', namespace='/int92s')
try:
    until = time.monotonic() + 3
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.2)
        foreign = set(node.get_node_names_and_namespaces()) - {('preflight','/int92s')}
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
"$map_projection" --ros-args -r __ns:=/int92s -r __node:=map_projection_loader \
  -p "lanelet2_map_path:=$map_path" -p "map_projector_info_path:=$projector" \
  -r /map/map_projector_info:=/int92s/map/map_projector_info \
  -r '~/map_projector_info:=/int92s/map/map_projector_info' >out/projection.log 2>&1 &
children+=("$!")
"$map_loader" --ros-args -r __ns:=/int92s -r __node:=lanelet2_map_loader \
  -p "lanelet2_map_path:=$map_path" -p 'lanelet2_map_metadata_path:=""' \
  -p center_line_resolution:=5.0 -p allow_unsupported_version:=true \
  -p use_waypoints:=true -p enable_selected_map_loading:=false \
  -r /map/map_projector_info:=/int92s/map/map_projector_info \
  -r /map/vector_map:=/int92s/map/vector_map \
  -r output/lanelet2_map:=/int92s/map/vector_map >out/map_loader.log 2>&1 &
children+=("$!")
phase=visualization
python3 -u "$stage/capture.py" "$stage/out/capture.ready" 2>out/capture.log &
capture_pid=$!
children+=("$capture_pid")
map_viz=$(ros2 pkg prefix autoware_lanelet2_map_visualizer)/lib/autoware_lanelet2_map_visualizer/autoware_lanelet2_map_visualizer
"$map_viz" --ros-args -r __ns:=/int92s -r __node:=lanelet2_map_visualizer \
  -r input/lanelet2_map:=/int92s/map/vector_map \
  -r output/lanelet2_map_marker:=/int92v/source/map_markers >out/map_visualizer.log 2>&1 &
children+=("$!")
for (( attempt=0; attempt<100; attempt++ )); do
  [[ -f "$stage/out/capture.ready" ]] && break
  kill -0 "$capture_pid" || exit 3
  sleep 0.1
done
if [[ ! -f "$stage/out/capture.ready" ]]; then
  printf 'Map visualization output unavailable\n' >&2
  exit 3
fi
cd out
cp -- "$stage/route_report.json" route_report.json
printf 'INT92R synthetic loading and routing PASS reused\n'
phase=behavior
scenario=ablc_static_queue
mkdir "$scenario"
cp route_report.json "$scenario/"
set +e
(
  cd "$scenario"
  exec timeout --signal=TERM --kill-after=8s 150s python3 "$stage/behavior.py" "$map_path" "$scenario" >behavior_driver.log 2>&1
) &
behavior_pid=$!
children+=("$behavior_pid")
wait "$behavior_pid"
behavior_code=$?
set -e
sleep 0.3
python3 - "$scenario" "$behavior_code" <<'PYRESULT'
import json
from pathlib import Path
import sys
case = Path(sys.argv[1]) / "result.json"
data = json.loads(case.read_text()) if case.exists() else {"status": "NOT_VERIFIED"}
data["behavior_exit_code"] = int(sys.argv[2])
Path("result.json").write_text(json.dumps(data, indent=2) + "\n")
print("INT92V_RESULT " + json.dumps({"status": "INT92S live / AvoidanceByLaneChange / " + data["status"]}))
PYRESULT
wait_running=0
kill -0 "$capture_pid" 2>/dev/null || wait_running=1
exit "$wait_running"
