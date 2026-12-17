#!/usr/bin/env bash
set -euo pipefail

base=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$base/../int30/dds_env.sh"

case "${1:-}" in
  check)
    if [[ $# -gt 2 || ($# == 2 && "$2" != /*) ]]; then
      printf 'check의 차량 YAML 인자는 컨테이너 절대 경로여야 합니다.\n' >&2
      exit 2
    fi
    terminal=(-i)
    ;;
  status)
    [[ $# == 1 ]] || exit 2
    terminal=(-i)
    ;;
  start)
    if [[ $# != 2 || "$2" != /* ]]; then
      printf 'start에는 검증된 ERP42 vehicle_info.yaml의 컨테이너 절대 경로가 필요합니다.\n' >&2
      exit 2
    fi
    [[ -t 0 && -t 1 ]] || { printf '대화형 터미널에서 start를 실행하세요.\n' >&2; exit 2; }
    terminal=(-it)
    ;;
  *)
    printf 'Usage: %s {check [/container/path/erp42_vehicle_info.yaml]|status|start /container/path/erp42_vehicle_info.yaml}\n' "$0" >&2
    exit 2
    ;;
esac

exec docker exec "${terminal[@]}" "${INT39_CONTAINER:-autoware-morai}" \
  bash --noprofile --norc -c "$(declare -f int30_apply_dds)"$'\n'"$(cat "$base/session.sh")" \
  int39 "$1" "${2:-}" "$(cat "$base/verify.py")"
