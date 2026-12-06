#!/usr/bin/env bash
# A: 원본 중심/법선과 종류별 넓은 면 실측 모델. 실행 본체는 공통 런처를 사용한다.
set -eo pipefail
for arg in "$@"; do
    case "$arg" in --tray-method|--tray-method=*) echo "오류: 이 실행기는 center_normal 방식 고정입니다. --tray-method를 추가하지 마세요." >&2; exit 2 ;; esac
done
scripts="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$scripts/run_lab_tray_test.sh" --tray-method center_normal "$@"
