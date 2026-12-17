#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
base=$(dirname -- "$here")
container=${INT92R_CONTAINER:-autoware-morai}
previous=$base/int92b.fEtaX3gF
native=$base/int92n.u4DG1kK5
prepared=$base/int92p.VNiLwyw7
policy=$base/int92q.Q6wO8Li6
python3 - "$here/real_screen.json" <<'PY'
import json, sys
from pathlib import Path
report = json.loads(Path(sys.argv[1]).read_text())
if report["selected"]:
    raise SystemExit("This runner is for the synthetic fallback only")
PY
if ! docker inspect -f '{{.State.Running}}' "$container" | grep -qx true; then
  printf 'Docker access or running container unavailable: %s\n' "$container" >&2
  exit 2
fi
(cd -- "$here" && sha256sum -c synthetic.sha256)
result=$(mktemp -d "$here/run.XXXXXXXX")
stage=$(docker exec "$container" mktemp -d /tmp/int92r.XXXXXXXX)
cleanup() {
  local code=$?
  trap - EXIT
  docker cp "$container:$stage/out/." "$result/" 2>/dev/null || true
  printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$result"
  exit "$code"
}
trap cleanup EXIT
for file in "$here/CMakeLists.txt" "$here/route_check.cpp" "$here/in_container.sh" \
  "$here/behavior.py" "$here/movement.py" "$here/synthetic.osm" "$here/synthetic_geometry.json" \
  "$here/map_projector_info.yaml" "$native/geometry.py" "$prepared/placement.py" "$policy/scenarios.py" \
  "$previous/behavior_fixture.py" "$previous/test_behavior.py"; do
  docker cp "$file" "$container:$stage/"
done
docker exec "$container" bash --noprofile --norc "$stage/in_container.sh" "$stage" | tee "$result/console.log"
