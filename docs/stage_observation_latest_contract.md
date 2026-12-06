# 최신 수납 본체에 맞춘 관측 연결 계약

기준: 원격 `main`의 `166c26b6313c958541a0696f897e37aecd90a8d7`(2026-12-05).
새 관측·연결부를 이 기준에 맞췄으며, 후속 사용자 승인으로 명시 선택형 main 연결도 추가했다.
최종 연결 방식과 이번 시험 결과는 [main 연결 안내](stage_observation_main.md)를 우선 참고한다.
기존 출근/복귀의 파지 자세·법선·+20 mm 실행 위치 보정·속도·힘·서랍 개폐·배치 본체를 변경하지 않는다.
실제 로봇/그리퍼/서랍/센서 및 운영 DB 시험을 수행한 문서가 아니다.

## 반영한 계약

- 파지/상승 오류와 사용자 중단을 원래 예외로 전달한다. 관측 모듈의 파지 상태와 최신 본체의 복구 처리가 충돌하여 오류 뒤 임의 개방/닫기/복귀를 추가하지 않도록 연결부에서 상태와 복구 책임을 관리한다.
- 기본 스캔의 손가락 영역·깊이와 높이 제한을 재사용한다. 같은 한 번의 추론에서 원본 검출과 채택·제외 검출을 구분하며, 제외된 검출이 장면에 다시 들어가지 않게 한다.
- 전체 장면에서 알고 있는 물품과 현재 파지 후보, 가려져 보류한 물품을 구분한다. 보류/실패가 남아 있으면 전체 수납 완료로 보고하지 않는다.
- 파지 전 확인부터 실제 파지까지의 경과시간을 검사한다. 서랍 관측·계획·작업자 대기 때문에 만료된 자료는 유효시간을 늘리는 방식으로 승인하지 않는다.
- 개요 관측과 최종 파지 관측의 목적을 구분한다. 위치 확인용 옵션을 최종 파지의 방향 안정성 승인으로 사용하지 않는다.

능동 관측을 선택한 기본 정상 수납은 `SessionStoreAdapter`를 통해 원래 계획 수납 본체를 실행한다.
하강과 그리퍼 닫기 직전에 `validate_pick`으로 기한·확인된 장면 변경을 검사한다.
관측 공급자가 없는 기존 정상 호출은 직접 실행 경로를 유지한다.
능동 관측과 사용자 정의 `normal_store`를 함께 사용할 때는 `guarded_motion` 키워드 인자를 받고
해당 객체를 원본 수납 함수의 self로 쓰는 명시적 콜백이 필요하다. 원래 motion을 숨겨 호출하는
콜백은 실제 파지 직전 검사를 보장할 수 없으므로 실행 전 거부한다.

정상 장면의 여러 물품 처리는 원본 일괄 수납을 유지하며 각 파지 전 검사를 수행한다.
겹침 장면은 상부 한 개를 처리한 뒤 새 Session으로 재관측한다.
`requires_rescan_after_pick`는 이 겹침 경우에만 적용하고,
`requires_recheck_before_each_pick`는 정상/겹침 모두에 적용한다.

`metadata_for()`는 장면에서 알려진 물품·현재 파지 후보·시점별 미검출·보류 물품을
구분한다. 다른 시점의 미검출만으로 물품이 없어졌다고 판단하지 않는다.
`TrayResult.failed`와 `item_failures()`는 최신 세션 호출부가 받는 실패 목록으로
변환할 수 있게 한다. 부분 종료를 빈 실패 목록이나 전체 완료로 바꾸지 않는다.

하강/닫기 직전 검사는 원 촬영 시각과 기존 유효시간을 유지한다. 서랍 계획이나
작업자 대기 중 만료되면 `TrayPlanExpired`를 전달하여 기존 재관측 처리를 사용한다.
이미 파지 접근을 시작했으므로 마지막 관측 자세와 현재 TCP가 같아야 한다고 요구하지 않는다.
RPC에 소요된 시간도 검사하며 확인된 장면 변경은 관련 장면을 무효화한다.

## 스캔 재사용과 자료 보존

`lab_tray_scan_contract.py`는 최신 본체의 `tray_ceiling(teaching)`과
`RG2_IDLE_OPENING`, 손가락 깊이 제외 함수를 재사용한다. 개요 관측은
`require_axis=False`, 최종 파지 관측은 `True`이며 개요 자료로 파지 승인을 대신하지 않는다.
실물용 factory는 이 API가 없는 구형 본체를 이동 전에 거부한다.

원 `scan_items`의 동일 code object를 호출별 namespace로 실행하며 `_predict`의 결과를
그 호출 안에서 관찰한다. 전역 함수 교체·카메라 중복 생성·같은 프레임 재추론은 없다.
최종 파지용 새 정지 촬영은 별도 목적의 촬영이며 이미 처리한 자료의 중복 추론이 아니다.
원본 마스크와 채택 결과, 깊이 누락/높이/손가락/파지 조건별 제외 사유를 구분하여
프레임과 JSON/NPZ에 보존한다. 제외 검출을 통합 장면의 물품으로 다시 넣지 않는다.

후보 평가의 예상 2D 그리퍼 가림과 실측 깊이를 통한 그리퍼 제외는 구분한다.
영상상 같은 영역이라도 그리퍼보다 먼 물체 깊이는 보존하며, 미검증 장착 모델로
실측 자료를 지우지 않는다. 최신 기본 손가락 모델도 근사이며 장착물 전체 간섭 검증은 아니다.

## 오류 상태와 향후 main 연결 조건

어댑터는 최초 오류 객체를 보존하고 이후 추가 장비 명령을 차단한다.
원본 함수가 예외를 잡고 반환해도 같은 오류를 다시 전달한다. 직접 호출한 함수뿐 아니라
원본의 대기/작업자 확인에서 발생한 중단도 cleanup 전에 확인한다.
해제 성공 전까지 파지 상태를 보수적으로 유지하며 실패한 어댑터는 재사용하지 않는다.

`motion.tray_in_hand`, `motion.tray_execution_error`, `motion.open_drawer_level`에
상태를 노출한다. 명시 선택형 main 연결은 `tray_active_cycle`/`tray_auto_recovery_allowed`도 확인하여
`_restore_cycle_to_waiting`/수납 예외/바깥 반복 루프의 추가 자동 복구를 제한한다.
기존 필수 로봇 정지 처리는 유지하며 기본 수납 경로의 복구를 전체 비활성화하지 않는다.
어댑터 시험 통과를 전체 main 복구 경로의 실물 검증으로 해석하지 않는다.

## 생성자 판단 정정

이전 검토에서 기본 `lab_entry_vision.LabVision`에 `load_card` 인자가 없다는 사실을
트레이 시험기의 생성자 오류로 분류했다. 실제 `lab_tray_test.run()`은
`from lab_tray_vision import TrayVision as LabVision`을 사용한다.
이 클래스에는 이미 `load_card` 호환 인자와 카드 로더 생략 처리가 있어 해당 실행 경로의 오류가 아니다.
호환 코드를 중복 추가하거나 카드/얼굴 모델을 새로 로드하는 변경은 하지 않는다.

`test_lab_stage_latest_runner.py`는 실제 생성자 호출 없이 이 연결과 인자 bind를 검사한다.
별도 프로세스에서는 장비 초기화와 DB 연결을 금지한 상태로 import, 기본 실행, `--help` 경로를 확인한다.
실물 시험기의 기본 실행은 `--execute`를 요구하는 오류로 끝나야 하며 장비를 열어서는 안 된다.

별도로 발견한 준비 폭 불일치는 보완했다. 최신 `prepare_handover`의 기본 개방 명령과
최신 기본 스캔이 사용하는 `RG2_IDLE_OPENING`은 같다고 가정할 수 없다.
실물 시험기는 해당 완성본 상수를 준비 함수의 `opening` 인자로 전달하며, 55 mm를 새 상수로 복사하지 않는다.
준비 함수가 이 인자를 지원하는지 장비를 열기 전에 서명 bind로 확인한다.
구형 본체에 대기 폭 상수 자체가 없으면 기존 준비 함수 호출을 유지한다.
정상 수납 래퍼는 원 본체의 실패 목록 반환값도 그대로 전달한다.

## 최신 Mock 자료

최신 계획 수납은 서랍 배치의 손목 이동 비용을 계산할 때 `teaching['tray_scan']['joints']`와
IK의 숫자 6관절 반환값을 사용한다. 기존 시험 자료에 이 항목만 합성 값으로 보완했다.
실제 teaching/좌표 파일에는 값을 추가하거나 덮어쓰지 않는다.

최신 본체에는 정상 적치 뒤 55 mm 대기 개방 명령이 추가됐다.
따라서 총 그리퍼 호출 횟수 하나로 고장 동작을 판단하지 않는다.
고장 주입 시점 이후 추가 그리퍼 명령이 없고, 원래 예외 객체·미수납·파지 상태가 보존되는지를 검사한다.

## 변경 파일

| 범위 | 파일 |
|---|---|
| 최신 스캔 재사용 | `scripts/lab_tray_scan_contract.py`, `lab_tray_vision.py` |
| 관측 원자료·그리퍼 가림·실물 API 사전 확인 | `scripts/lab_stage_observation/`의 `types.py`, `recording.py`, `perception.py`, `occlusion.py`, `borrowed.py`, `factory.py`, `session.py` |
| 파지 전 최신성 | `scripts/lab_stage_observation/handoff.py` |
| 수납 연결·실패/보류·오류 상태 | `scripts/lab_tray_integration.py`, `lab_tray_original.py`, `lab_tray_motion.py`, `lab_tray_flow.py`, `lab_tray_types.py` |
| 시험기 준비 폭·실패 목록 | `scripts/lab_tray_test.py` |
| 신규 회귀 시험 | `test_lab_stage_latest_runner.py`, `test_lab_stage_native_scan_contract.py`, `test_lab_stage_completion_contract.py`, `test_lab_tray_execution_contract.py` |

관련 기존 관측·인계·flow·modes·diagnostics·session·integration·nominal_face·dispatch 시험도
최신 인터페이스에 맞는 합성 입력으로 보완했다. 실제 설정 파일 변경은 없다.

## 이전 연결 전 오프라인 확인 — 2026-12-06

서브 에이전트 3개가 스캔 계약, 실행 오류 계약, 호환 시험을 나누어 수정했고
총괄이 다음 두 환경에서 관련 시험을 합쳐 실행했다. 독립 모델 3종 평가를 뜻하지 않는다.

| 환경 | 수집 | 통과 | 건너뜀 | 실패/오류 |
|---|---:|---:|---:|---:|
| 현재 로컬 본체 `73ec3d8` + 기존 사용자 변경 + 수정 관측 모듈 | 230 | 221 | 9 | 0/0 |
| 최신 `166c26b` 원본의 임시 사본 + 수정 관측 모듈 | 240 | 239 | 1 | 0/0 |

로컬 9개는 최신 본체에만 있는 스캔/실행 동작 시험이다. 최신 사본에서는 실행했다.
최신 사본의 1개는 `.git` 이력이 필요한 원본 보존 검사이며 로컬에서는 통과했다.
후속 확인에서 이 검사는 이력뿐 아니라 과거 `d4dada` vision 바이트를 고정 요구한다는 점도 확인했다.
따라서 최신 사본에서 이력만 제공해도 실패한다. 이후 사용자 승인으로 고정 `166c26b` 원본 명세로
승격했고, 위 main 연결 안내의 최종 299개 시험에서는 건너뜀 없이 통과했다.
대신 사본의 본체·vision·dialog·drawer·model·tracker·서랍 설정·보정 원본 8개는
원격 Git blob SHA와 대조하여 일치를 확인했다. 원격 코드의 merge/checkout은 하지 않았다.
이전 실행에서 쓰던 보정 `None` 및 빠진 합성 관절/시험기 파일로 생긴 시험 오류는
실제 인터페이스에 맞는 합성 입력과 완전한 시험 사본으로 정정하여 재실행했다.

실행 범위는 `test_lab_stage_*.py` 전체와 관련 트레이 실행·세션·연결·면 판단·flow·modes·관측·진단·회귀 시험,
최신 사본에서는 원격 `test_lab_tray_scan.py`도 포함한다.
시험 로그/수치는 `/tmp/lockerbot-contract-verify-3k7rciu6/`에 보관했다.
수정 전 최소 범위 백업은 `/tmp/lockerbot-latest-contract-before-xd96hel4/`에 있다.
보호 대상 로컬 본체/설정/법선·겹침 파일 10개와 기존 +20 mm 실행 보정·파지 준비 함수의 보존을 확인했다.

장비 초기화 금지 하의 import/기본 실행/`--help` 시험을 포함한다.
실제 센서·모델 추론·로봇·그리퍼·서랍·운영 DB 검증은 수행하지 않았다.
합성 자료 시험 통과를 실물 관측 성공이나 중간 이동 경로 검증으로 표시하지 않는다.

## 실행과 남은 조건

프로젝트 루트에서 아래 명령은 장비를 열지 않는다. Python은 사용자가 제공한 기존 환경을 사용한다.

```bash
export LOCKERBOT_LAB_PYTHON="/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_checkout/runtime/app/.venv/bin/python"
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --help
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --check-config --model-layout
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --demo objects --model-layout
PYTHONDONTWRITEBYTECODE=1 "$LOCKERBOT_LAB_PYTHON" -m unittest discover -s return_selection_dev/tests -p 'test_lab_stage_*.py'
```

`--model-layout`은 기존 모델 생성 경로를 명시적으로 선택한다. 실제 호출에서는 전달받은
`teaching`이 우선이다. 지정 관측 중심과 영역의 기하학적 중심을 통일하지 않으며
기존 340×250 mm 운영 영역을 실물 250×250 mm 경계로 확정하지 않는다.

실물용 후보 자세·조준 조정 한계·그리퍼 장착 모델·전체 이동/복귀 경로 검증값은
여전히 현장 설정이 필요하다. 현재 작업 트리에는 최신 스캔 API를 반영했다.
기본 null 설정이나 runtime 콜백 누락은 장비 준비 전에 거부한다.
main의 명시 선택 연결 및 중단 상태 전달은 추가했으나, 기존 실물 실행 명령이나 `--execute`는 실행하지 않았다.
