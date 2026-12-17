#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
base=$(dirname -- "$here")
container=${INT92Q_CONTAINER:-autoware-morai}
map=$base/int92m.aBPwExG5
previous=$base/int92b.fEtaX3gF
native=$base/int92n.u4DG1kK5
route=$native/run.pypaDQ2Q/route_report.json
prepared=$base/int92p.VNiLwyw7
if ! docker inspect -f '{{.State.Running}}' "$container" | grep -qx true; then
  printf 'Docker access or running container unavailable: %s\n' "$container" >&2
  exit 2
fi
(
  cd -- "$map"
  sha256sum -c - <<'HASHES'
1ab1bb7a662aa97af0c4e1dbaa0be5f5d588278769cfc7891476b8f5c547302d  int92m_vector_fixture.osm
a6fb6af33e164e61a075f9a79eeffa5eca3ead4435dc3de49e811525175b8307  map_projector_info.yaml
HASHES
)
printf '%s  %s\n' 0b95eeee1b9459b67ebb3f72d6cb54a9453818d037b1a06d79473e16eb885c84 "$route" | sha256sum -c -
result=$(mktemp -d "$here/run.XXXXXXXX")
stage=$(docker exec "$container" mktemp -d /tmp/int92q.XXXXXXXX)
cleanup() {
  local code=$?
  trap - EXIT
  docker cp "$container:$stage/out/." "$result/" 2>/dev/null || true
  printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$result"
  exit "$code"
}
trap cleanup EXIT
for f in "$here/in_container.sh" "$prepared/placement.py" "$here/scenarios.py" "$route" \
  "$here/behavior.py" "$native/geometry.py" "$map/int92m_vector_fixture.osm" \
  "$map/map_projector_info.yaml" "$previous/behavior_fixture.py" "$previous/test_behavior.py"; do
  docker cp "$f" "$container:$stage/"
done
docker exec "$container" bash --noprofile --norc "$stage/in_container.sh" "$stage" | tee "$result/console.log"
