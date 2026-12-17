"""Build the INT92V adapters from checked-in INT92S files in a new run directory."""
from pathlib import Path
import sys

from session_data import BASE

HERE = Path(__file__).resolve().parent
INT92S = BASE / "int92s.mcYZyf17"


def replace_once(source, before, after):
    if source.count(before) != 1:
        raise ValueError(f"Expected one INT92S insertion point for {before!r}")
    return source.replace(before, after, 1)


def stage(target):
    target.mkdir(exist_ok=True)
    behavior = (INT92S / "behavior.py").read_text()
    before = '    source = source.replace("/int92b", NS)'
    tap = """    replace("        baseline = msg", '''        baseline = msg
        baseline_pub = n.create_publisher(PathWithLaneId, "/int92v/source/baseline", qos)
        baseline_pub.publish(baseline)''')
"""
    fixture = (BASE / "int92b.fEtaX3gF/behavior_fixture.py").read_text()
    if fixture.count("        baseline = msg") != 1:
        raise ValueError("INT92B baseline insertion point changed")
    behavior = replace_once(behavior, before, tap + before)
    behavior = replace_once(
        behavior, '("behavior_path_planner", NS)}',
        '("behavior_path_planner", NS), ("lanelet2_map_visualizer", NS), ("capture", "/int92v")}',
    )
    compile(behavior, str(target / "behavior.py"), "exec")
    (target / "behavior.py").write_text(behavior)

    supervisor = (INT92S / "in_container.sh").read_text()
    before = 'trap cleanup EXIT\ntrap'
    supervisor = replace_once(supervisor, before, 'trap cleanup EXIT\nprintf "%s\\n" "$$" > "$stage/supervisor.pid"\ntrap')
    before = 'cd out\ncp -- "$stage/route_report.json" route_report.json'
    additions = """phase=visualization
python3 -u "$stage/capture.py" "$stage/out/capture.ready" 2>out/capture.log &
capture_pid=$!
children+=("$capture_pid")
map_viz=$(ros2 pkg prefix autoware_lanelet2_map_visualizer)/lib/autoware_lanelet2_map_visualizer/autoware_lanelet2_map_visualizer
"$map_viz" --ros-args -r __ns:=/int92s -r __node:=lanelet2_map_visualizer \\
  -r input/lanelet2_map:=/int92s/map/vector_map \\
  -r output/lanelet2_map_marker:=/int92v/source/map_markers >out/map_visualizer.log 2>&1 &
children+=("$!")
for (( attempt=0; attempt<100; attempt++ )); do
  [[ -f "$stage/out/capture.ready" ]] && break
  kill -0 "$capture_pid" || exit 3
  sleep 0.1
done
if [[ ! -f "$stage/out/capture.ready" ]]; then
  printf 'Map visualization output unavailable\\n' >&2
  exit 3
fi
"""
    supervisor = replace_once(supervisor, before, additions + before)
    supervisor, sep, _ = supervisor.partition("for scenario in parked_overlap ablc_static_queue; do")
    if not sep:
        raise ValueError("INT92S scenario loop changed")
    supervisor += """scenario=ablc_static_queue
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
Path("result.json").write_text(json.dumps(data, indent=2) + "\\n")
print("INT92V_RESULT " + json.dumps({"status": "INT92S live / AvoidanceByLaneChange / " + data["status"]}))
PYRESULT
wait_running=0
kill -0 "$capture_pid" 2>/dev/null || wait_running=1
exit "$wait_running"
"""
    (target / "in_container.sh").write_text(supervisor)


if __name__ == "__main__":
    stage(Path(sys.argv[1]))
