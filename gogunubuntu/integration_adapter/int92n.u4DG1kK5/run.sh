#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
base=$(dirname -- "$here")
container=${INT92N_CONTAINER:-autoware-morai}
map=$base/int92m.aBPwExG5
previous=$base/int92b.fEtaX3gF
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
result=$(mktemp -d "$here/run.XXXXXXXX")
stage=$(docker exec "$container" mktemp -d /tmp/int92n.XXXXXXXX)
cleanup() {
  local code=$?
  trap - EXIT
  docker cp "$container:$stage/out/." "$result/" 2>/dev/null || true
  printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$result"
  exit "$code"
}
trap cleanup EXIT
for f in "$here/CMakeLists.txt" "$here/route_check.cpp" "$here/in_container.sh" \
  "$here/behavior.py" "$here/geometry.py" "$map/int92m_vector_fixture.osm" \
  "$map/map_projector_info.yaml" "$previous/behavior_fixture.py" "$previous/test_behavior.py"; do
  docker cp "$f" "$container:$stage/"
done
docker exec "$container" bash --noprofile --norc "$stage/in_container.sh" "$stage" | tee "$result/console.log"
