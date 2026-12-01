#!/usr/bin/env bash
set -eu

# 물품 촬영·RGB-D 데이터 수집 UI 진입점입니다.
# 실제 수집 로직과 모델 목록은 기존 return_selection_dev 구현을 재사용합니다.
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd -- "$script_dir/.." && pwd)"
runtime="${LOCKERBOT_UI_RUNTIME:-$project_root/return_selection_dev}"

exec python3 -B "$project_root/return_selection_dev/field_trial_ui.py" \
  --runtime "$runtime" "$@"
