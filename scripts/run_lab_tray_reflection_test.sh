#!/usr/bin/env bash
# B: 공통 명목 모델에 실측 평면의 크기/윤곽 근거 검증을 추가한다. A로 자동 전환하지 않는다.
set -eo pipefail
for arg in "$@"; do
    case "$arg" in --tray-method|--tray-method=*) echo "오류: 이 실행기는 reflection 방식 고정입니다. --tray-method를 추가하지 마세요." >&2; exit 2 ;; esac
done
scripts="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$scripts/run_lab_tray_test.sh" --tray-method reflection "$@"
