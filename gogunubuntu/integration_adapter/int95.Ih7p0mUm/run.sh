#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
container=${INT95_CONTAINER:-autoware-morai}
stage=${INT95_INT93_STAGE:-/tmp/int93.MzMT8PHI}
run=$(mktemp -d "$here/run.XXXXXXXX")
printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$run"
if ! docker inspect -f '{{.State.Running}}' "$container" 2>"$run/docker.log" | grep -qx true; then
  printf 'Docker 접근이 차단되었습니다. 기존 세션을 유지하고 일반 Ubuntu 터미널에서 실행하세요.\n' >&2
  exit 2
fi
docker exec -i "$container" python3 -u -c "$(cat "$here/attach.py")" "$stage" "$@" \
  <"$here/live.py" 2>"$run/live.log" |
  python3 -u -c '
import json, pathlib, sys
run = pathlib.Path(sys.argv[1])
with (run / "events.jsonl").open("w", buffering=1) as events:
    for line in sys.stdin:
        data = json.loads(line)
        events.write(line)
        if data["event"] in ("attached", "installed_perception_inventory", "summary", "guard"):
            file = run / (data["event"] + ".json")
            file.write_text(json.dumps(data, indent=2) + "\n")
' "$run"
printf 'SUMMARY=%s\n' "$run/summary.json"
