#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
base=$(dirname -- "$here")
container=${INT92S_CONTAINER:-autoware-morai}
previous=$base/int92b.fEtaX3gF
native=$base/int92n.u4DG1kK5
prepared=$base/int92p.VNiLwyw7
policy=$base/int92q.Q6wO8Li6
reference=$base/int92r.woIi7bNw
native_route=$reference/run.TYerv1bU/route_report.json
if ! docker inspect -f '{{.State.Running}}' "$container" | grep -qx true; then
  printf 'Docker access or running container unavailable: %s\n' "$container" >&2
  exit 2
fi
(cd -- "$reference" && sha256sum -c synthetic.sha256)
printf '%s  %s\n' d73ebbddf6edc50f729d2f81216e28cc70f383266cde03c5641477d0624d445d "$native_route" | sha256sum -c -
result=$(mktemp -d "$here/run.XXXXXXXX")
stage=$(docker exec "$container" mktemp -d /tmp/int92s.XXXXXXXX)
cleanup() {
  local code=$?
  trap - EXIT
  docker cp "$container:$stage/out/." "$result/" 2>/dev/null || true
  printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$result"
  exit "$code"
}
trap cleanup EXIT
for file in "$native_route" "$here/in_container.sh" \
  "$here/behavior.py" "$reference/movement.py" "$reference/synthetic.osm" \
  "$reference/map_projector_info.yaml" "$native/geometry.py" "$prepared/placement.py" "$policy/scenarios.py" \
  "$previous/behavior_fixture.py" "$previous/test_behavior.py"; do
  docker cp "$file" "$container:$stage/"
done
docker exec "$container" bash --noprofile --norc "$stage/in_container.sh" "$stage" | tee "$result/console.log"
