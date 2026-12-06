# 스테이지 전체 능동 다시점 관측

현재 상태(2026-12-05): 아래 진입점 설명은 초기 구현 당시 기준이다. 이후 `lab_entry.py`와
`lab_dialog.py`는 원격 완성본을 채택했으며 기본 실행에는 능동 관측이 연결되지 않았다.
전체 통합은 보류 상태다. 정상/상부 조건 분리·그리퍼 구도·병목 보완의 현재 결과는
[수납 관측 보완 기록](stage_observation_storage_update.md)을 참고한다.

2026-12-04 구현. 범위는 독립 관측 코드와 오프라인 시험이다. 실제 카메라 확인,
로봇 이동, RG2 작동, 서랍 개폐, 운영 DB 변경은 수행하지 않았다.
기존 겹침 수납은 완성된 사용자 기능으로 유지한다. 이후 사용자 승인으로 관측 교체 API를 추가했다.
기본 실물 명령은 자동 변경하지 않았다. 최신 연결 방법은 `stage_observation_integration.md`를 참고한다.

## 확인한 완성본과 보호 경계

- 현재 브랜치: `main`, HEAD `73ec3d87a7aff236ac61c671e97ab3f3956fb183`.
- 참고 자료: 로컬에 이미 존재한 `origin/feat/tray-overlap-module-api-20261204`,
  커밋 `f2cae105eb36d8efa4f1f36ebd65a8456382d719`. 원격 갱신/브랜치 전환 없음.
- 초기 관측 독립 구현 시 `lab_model_layout.py`, `lab_tray_integration.py`, `lab_tray_vision.py`가 위 참조와
  바이트 단위로 같음을 확인했다. 이후 관측 교체 승인에 따라 integration/flow에 선택적 훅을 추가했다. 로컬 `lab_entry.py` 등에는 별도의 사용자 수정이 있다.
- 작업 시작 시 수정 상태였던 파일은 `docs/lab_entry_guide.md`,
  `scripts/card_tracker/track_card.py`, `track_card_v2.py`, `scripts/lab_dialog.py`,
  `lab_entry.py`, `lab_entry_vision.py`이다. 겹침 모듈/관련 시험 상당수는 미추적 상태였다.
  초기에는 새 파일만 추가했다. 이후 승인된 관측 연결 수정 전에는 해당 파일을 /tmp에 백업했다.
  파지·수납 본체와 관련 없는 사용자 파일은 수정하지 않았다. commit/push/merge/stash 등도 수행하지 않았다.

현재 사용자 명령의 진입점은 `run_lockerbot_lab.sh → lab_entry.py:run()`이다.
`--tray-overlap`일 때 `TrayVision`, `TrayMotion`을 만들고 `store_tray()`를 호출한다.
그 내부에서 `motion.taught('tray_scan') → observe_tray() → scan_items()`를 수행하며,
같은 정지 프레임으로 겹침을 판정한다. 비겹침은 원래 `ItemDetection`으로 기존 수납을,
겹침은 `analyze_overlap() → make_grasp_plan() → store_overlap()`으로 계획 수납을 실행한다.
`lab_tray_original.py`의 어댑터가 원래 `LabMotion.store_items_planned()` 본체를 재사용한다.

참고 브랜치의 `run_entry_tray()`는 호출부의 `motion`, `vision`, `calibration`,
`teaching`과 수납/재배치 콜백을 주입받는다. `borrow_vision()`은 카메라나 모델을 새로
만들지 않으며 빌린 객체를 닫지 않는다. 새 모듈도 이 소유권을 따른다.
실제 `LabVision`은 한 `SharedSource`와 항목 모델을 공유하며 `RLock`으로 스캔을 보호한다.
새 어댑터는 원래 `scan_items()`가 잠금을 한 번 획득하게 하며 외부 중첩 잠금을 추가하지 않는다.

현재 출근 경로의 파지 방식 기본은 `center_normal`, 별도 트레이 시험기는
`--tray-method center_normal|reflection` 명시 선택이다. 새 기능은 이 선택을 변경하지 않는다.
확인한 보호값에는 겹침 파지 실행 위치의 물체 방향 보정 20 mm,
원래 벌림 여유 22 mm/최대 110 mm, 하강 25 mm/s,
기본 RG2 힘 12.5→20 N/차키 20→30 N이 포함된다. 접근·상승·정렬·서랍·기록은 전혀 변경하지 않았다.
기존 스캔 기본은 8프레임/15초, `store_tray`의 관측 시도는 최초 포함 4회이다.
장비 이동 예외와 파지 상태 예외는 기존 경로가 처리한다.

`TrayPolicy.max_plan_age_seconds=15`와 observation/plan 시각 필드는 존재한다.
현재 로컬 `TrayMotion.validate_plan()`에는 그 값을 이용한 경과시간 거부가 없음을 확인했다.
이번 변경으로 기존 파지 검사를 수정하거나 비활성화된 간섭 검사를 연결하지 않았다.
새 관측은 별도로 원래 촬영 시각 기준 최대 15초를 적용하고 파지 전 재확인이 필요하다고 반환한다.

## 추가 파일과 입출력

| 파일 | 책임 |
|---|---|
| `scripts/lab_stage_scan.py` | 무장비 CLI: 설정 확인/합성 시험/원자료 재생 |
| `scripts/lab_stage_observation/types.py` | 설정, 원자료, 시점, 후보, 검사 증거, 결과 계약 |
| `geometry.py` | teaching 운영 영역/격자, 카메라·플랜지·TCP 변환 |
| `config.py` | 기존 설정 로딩/모델 생성 재사용, 명시적 후보 생성 |
| `perception.py` | 정지 RGB-D 처리, 기존 스캐너 프레임 어댑터 |
| `planner.py` | 장면 갱신, 물품 연결, 대표 윗면, 후보 점수 |
| `session.py` | 기준→반복 선택→관측→종료, 시간/시도/상태 관리 |
| `borrowed.py` | 이미 열린 객체를 빌리는 현장용 API 경계, 부분 IK/FK 검사 |
| `recording.py`, `demo.py`, `__init__.py` | 원자료 저장/재생, 명시적 합성 자료, 패키지 |
| `config/lab/stage-observation.json` | 후보 8슬롯과 미확정 실물 이동 설정 |
| `return_selection_dev/tests/test_lab_stage_observation.py` | 필요한 새 오프라인 시험 |
| `docs/stage_observation.md` | 이 설명서 |

입력: 실제 호출부 `teaching`, 기존 hand-eye 행렬과 출처, 기준 시점,
추가 후보, 관측 전용 backend, 설정 `Policy`.
출력: `Result`의 종료 원인, 원자료 이력 `scene.views`, 유효 장면, 서로 다른 시점 수,
물품별 대표 윗면/원 촬영 시각/나이/기울기/신뢰도/선택 이유/주변 관측 상태,
예상 이득과 실제 이득 및 검사 근거 로그.
`TrayObservation`이나 `ItemDetection`으로 여러 시점을 강제 변환하지 않는다.

## 운영 영역·실물 경계·기준점·조준점

운영 좌표는 `Stage.from_teaching()`으로 전달된 값을 우선 사용한다.
`tray_corner_a/b.tcp[:3]`가 기존 XY 운영 범위와 기준 Z,
`tray_pick_axis.tcp[:3]`가 지정 관측 경로 기준점이다. 기하학적 중심은 영역에서 따로 계산한다.
`Candidate.aim_point_base_mm`은 선택적 조준점이며 경로 기준점과 구분한다.

장비 없는 `--model-layout`은 기존 `cabinet_positions(REFERENCE_UPPER_GRIP)`를 호출한다.
확인된 결과는 운영 범위 X 195~535/Y -125~125/Z 0 mm, 지정 기준점 (325,0,0),
기하학적 중심 (365,0,0) mm이다. 새 코드에 이 좌표 상수를 중복 정의하지 않았다.
이 **340×250 mm 운영 영역은 실물 250×250 mm 경계의 실측 결과가 아니다.**
결과의 `physical_boundary_confirmed`는 false이고 Base 실물 모서리는 미확정이다.
상판의 작업대 대비 +10 mm를 Base Z에 더하지 않는다.

`--teaching`은 기존 `lab_entry.load_teaching()`을 사용한다.
현재 저장된 `lab-teaching.json`에는 서랍 관측 자세만 있다. 필요한 트레이 키가 없으면 오류를 내며
모델이나 0으로 대체하지 않는다. `--model-layout`은 명시적으로 모델 운영 영역을 요청하는 선택이다.
무장비 모델 계획에는 `tray_scan`을 가짜로 만들지 않는다.
향후 이미 열린 로봇을 사용한 모델 교시는 기존 `lab_entry.model_teaching()`을 재사용할 수 있으나
이번에는 호출하지 않았다.

카메라 보정은 기존
`ws_cobot2/src/lockerbot_perception/config/handover_hand_eye.json`의
`T_flange_camera_mm`이다. 이동 성분은 대략 (24.887,75.245,22.586) mm이며 회전도 적용한다.
파일의 표본 수 12, 검증 최대 오차 7.773 mm/1.497도는 저장된 보정 기록이며 이번 실측값이 아니다.

`T_base_camera = T_base_flange @ T_flange_camera`.
기존 `track_card.transform_points()`를 재사용하고, 방향/법선에는 회전만 적용한다.
후보를 TCP 자세로 바꿀 때는
`T_base_tcp = T_base_camera @ inverse(T_flange_camera) @ T_flange_tcp`를 사용한다.
`T_flange_tcp` 전체를 입력받으며 기록된 250 mm를 별도로 다시 더하지 않는다.
기존 `camera_centered_pose()`와 v5의 관측 이동/IK/FK 코드를 분석했고,
`check_existing_kinematics()`는 v5 `camera_target_joints()`의 IK/FK/관절 범위 판정을 재사용한다.

## 후보 생성과 선택

기준 1시점은 추가 후보 8개에 포함하지 않고 총 방문 상한에는 포함한다.
8개를 고정 순서로 방문하거나 360도 돌지 않는다. 실제 방문·서로 다른 유효 시점·프레임·재시도는 따로 기록한다.
`build_candidates()`는 **명시적으로 제공된** BASE xyz 회전(deg)과 이동(mm)을
지정 기준점에 적용한다. 선택적 `aim_offset_mm`으로 조준점을 달리할 수 있다.
작은 기울기를 고려할 수 있지만 실물 기본 각도/반지름은 정하지 않았다.
설정 파일의 null은 현장 미확정값이고 합성 데모 수치는 현장값으로 사용하지 않는다.

후보마다 현재 자세와 관절에서 다음을 새로 계산한다.

1. 이전 시점/현재 자세와 사실상 같은 위치·방향이면 제외.
2. 현재 시작 관절·카메라 자세, 목표 카메라 자세·관절·경유점, 검사 시각에 묶인 증거 확인.
3. 운영 격자와 실제 관측 물품 표면의 투영으로 그리퍼 가림을 계산.
   알려진 관심 영역 가림 비율이 0.35를 넘으면 제외. 마스크/출처가 없으면 미검증 감점.
4. 미확인 격자 1.0/기확인 격자 0.1, 대표 표면 부족 1.0/관측 물품 0.25,
   충돌 관계의 관련 셀 0.5를 가중치로 사용.
5. 기존 시점과 광선 방향 차이의 대용 지표 `min(1-dot(direction,new_direction))`를 사용.
   예상 이득은 `sum(weight × visible × (0.2+novelty))/전체 격자 수`.
6. 이동 비용은 현재→경유점→목표 각 구간의 최대 관절 변화 절댓값 합/180도.
   최종 점수는 `예상 이득 - 0.25×이동 비용 - 가림 감점`.

점수는 순위용 규칙이며 관측 성공 확률이 아니다. 숨은 뒤쪽 형상이나 미래 깊이를 생성하지 않는다.
관측 물품 자체의 정밀 가림/뒤쪽 표면 ray tracing은 구현하지 않았고, 예상과 실제 이득은 따로 기록한다.
실제 이득은 새로 확인한 격자 수 + 같은 윗면의 새 관측 셀 수 + 새 관계 수의 증가분을
전체 운영 격자 수로 나눈 초기 지표이다. 반복 점군 표본 수는 포함하지 않는다.

실물 이동 검사는 `ik/fk/joint_limits/continuity/wrist/swept_path/exit_path/tool_clearance`
모두 필요하다. IK/FK만 있는 부분 결과, 시작/목표가 다른 검사, 오래된 검사,
오프라인 모의 증거는 실제 이동을 통과시키지 못한다. `via_joints`로 구간 분할을 표현한다.
180도 분할이나 주변 장애물이 없다는 설명으로 중간 경로/케이블 안전을 보장하지 않는다.
새 관측의 검사는 기존 파지 검사 연결과 별개이다.

## 정지 프레임·원자료·여러 시점

- 기존 `scan_items()`의 정지 판정(프레임 전후 flange 0.5 mm/0.25도),
  8프레임 및 최소 5/8 안정성, 깊이 범위 150~1000 mm를 재사용한다.
- `capture_shared()`는 원래 스캐너의 `_ScanCapture` 연결점을 사용한다.
  같은 프레임에서 깊이/RGB/마스크/실제 flange를 복사하고 추가 추론을 하지 않는다.
  원래 최종 파지 계산 오류는 반환/어댑터 기록에 남기며 개요 관측의 파지 승인으로 바꾸지 않는다.
- 기존 `lab_card_geometry.RealSenseSource`는 컬러 정렬 깊이를 mm로 변환하며 해당 경로에는
  hole-filling이 없다. 다른 ROS 인식 노드의 기본 hole-filling과 혼동하지 않는다.
  외부 보간 마스크가 전달되면 보간 픽셀은 실측 통합에서 제외한다.
- 기존 소스는 센서 노출 시각/센서 시계 대응을 반환하지 않는다. 어댑터는 호스트 read 구간과
  flange 응답 시각을 저장하며 `exposure_sync_verified=False`를 남긴다.
  이것만으로 정확한 노출-자세 대응을 검증했다고 하지 않는다. 현장 완료 판정을 위해서는
  정지 후 버퍼 처리와 노출 시각 대응을 확인한 관측 backend가 필요하다.
- 그리퍼 제외 픽셀과 깊이 누락은 unknown이다. 마스크를 지웠다고 그 뒤를 empty로 만들지 않는다.
  실제 상판에 가까운 깊이가 반복 확인된 영역만 empty, 물체 표면은 observed로 구분한다.
- 기존 `fit_surface()`/`surface_stability_reason()`/`detect_overlap()`을 재사용한다.
  같은 면의 프레임 간 위치/법선 안정성을 적용하며 최종 파지 자세를 새로 만들지 않는다.
- 종류뿐 아니라 관측 셀 교차와 공간 거리로 물품을 연결한다. 가능한 연결이 여러 개면 불확실하게 남긴다.
  같은 종류가 여러 개면 인스턴스를 보존하고 종류당 하나인 완성본 관계/수납 API로 합치지 않는다.
- 대표 윗면은 안정 자료 중 깊이 유효 비율, RMS 오차, 원 촬영 시각 순으로 하나를 선택한다.
  다른 면은 보존하되 점/법선을 합치지 않는다. 같은 면 판단은 법선 5도/평면 거리 3 mm/공간 교차이다.
  표면 영역 중심은 물리적 고정점이 아니며 중심 차이만으로 물품 이동을 확정하지 않는다.
- 시점별 미검출은 물품 제거가 아니다. 과거 관측은 원 시각이 유효한 동안 남는다.
  사람 재배치 확인 이벤트는 이력을 무효화한다. 자동 변화 감지는 과거 안정 물체 영역의
  대부분이 새 실측 빈 상판으로 확인되는 제한된 경우이다. 완전한 변화 감지기는 아니다.
- 관계가 반대이거나 clear와 상하 관계가 충돌하면 uncertain이다.
  주위 한 격자 폭의 empty/observed/unknown 개수를 별도로 제공하지만 3D 파지 여유 승인으로 쓰지 않는다.

원자료 저장은 새 디렉터리에만 허용된다. `session.json`, `events.jsonl`,
`observation-NNN.json/.npz`, `result.json`에 설정/보정 행렬/출처/프레임/깊이/마스크/
RGB/카메라·flange 자세/Base 점군/유효 깊이를 보관한다. NPZ는 pickle 없이 읽는다.
재생은 원래 monotonic 시각의 가상 시계를 사용한다. 현재 시각으로 갱신하지 않는다.
재생 가능한 기록의 시각 순서 밖 후보는 선택할 수 없으며 이는 실물 도달 불가 판정이 아니다.

## 초기 임계값과 종료

아래는 실험 전 개발값이며 현장 검증값이 아니다. `config`의 `policy`에 같은 이름으로 설정할 수 있다.

| 설정 | 초기값 | 단위·적용 범위 |
|---|---:|---|
| `candidate_count` | 8 | 기준 외 추가 후보 슬롯 |
| `frames_per_view`, `min_fraction` | 8, 0.6 | 시점당 정지 프레임/최소 확인 비율, 기존 조건 완화 금지 |
| `retries_per_view` | 1 | 최초 촬영 외 재시도 수, 같은 방문에서 새 프레임 수집 |
| `max_visits` | 9 | 기준 포함 방문 상한, 실패 촬영 방문도 포함 |
| `max_seconds`, `capture_timeout_s` | 90, 15 | 전체/1시도 초 |
| `max_age_s` | 15 | 원 촬영 기준 유효시간 초, 15초보다 늘릴 수 없음 |
| `max_pose_skew_s` | 0.25 | read 구간 길이/촬영-자세 차/현재 자세 및 검사 나이 초 |
| `min_additional_views` | 2 | 기준 외 서로 다른 유효 추가 시점 최소 개수 |
| `duplicate_position_mm`, `duplicate_rotation_deg` | 10, 3 | 둘 다 이보다 가까우면 같은 시점 |
| `grid_mm`, `floor_tolerance_mm` | 10, 3 | 운영 영역 격자/상판 표면 높이 허용 mm |
| `min_stage_coverage` | 0.90 | 전체 운영 격자 중 실측 확인 비율 |
| `min_item_coverage` | 0.80 | 개별 대표 마스크의 유효 깊이 비율 |
| `small_gain_fraction`, `stable_updates` | 0.02, 2 | 정규화 정보 증가 감소 임계/연속 갱신 횟수 |
| `association_mm` | 30 | 종류+셀 교차를 전제로 한 공간 연결 거리 mm |
| `same_face_angle_deg`, `same_face_plane_mm` | 5, 3 | 같은 면 일관성 도/mm |
| `scene_change_height_mm`, `scene_change_cells`, `scene_change_fraction` | 8, 3, 0.8 | 과거 물체→빈 상판 높이 차 mm/최소 셀/물체 확인 셀 중 변화 비율 |
| `max_gripper_occlusion` | 0.35 | 후보 운영/관심 물품 투영의 가림 비율 |
| `movement_weight`, `unknown_gripper_penalty` | 0.25, 0.3 | 후보 순위용 무차원 가중치 |

목표 충족은 기준+추가 2시점 이상, 충분한 운영 영역/물품 깊이, 같은 물품의
여러 시점 윗면 일관성, 관계 안정, 연속 작은 정보 증가를 함께 요구한다.
배경의 작은 구멍과 개별 물품 정보 충분성은 따로 표현한다.
물품 미검출만으로 empty를 선언하지 않으며 등록 물품 전부의 출현을 요구하지 않는다.

충분한 서로 다른 시점 뒤 정보 증가만 멈췄지만 불확실성이 남으면 partial이다.
상한/후보 소진/오류를 성공으로 바꾸거나 원래 단일 시점 수납으로 돌아가지 않는다.

| 상태 | 의미 |
|---|---|
| `observation_goal_fulfilled` | 위 관측 목표 충족, 파지 승인과는 별개 |
| `partial_information` | 정보 증가 정체 또는 후보 소진, 미확인 정보 잔존 |
| `time_or_visit_limit` | 전체 시간/방문 상한 |
| `no_feasible_candidate` | 현재 자세에서 검사된 새 후보 없음 |
| `sensor_transform_observation_error` | 센서/변환/프레임/재시도 오류 |
| `scene_changed` | 확인된 장면 변화로 이력 무효화 |
| `user_interrupted` | Ctrl-C 중단을 기록한 뒤 KeyboardInterrupt를 소유자에게 전달 |

실물 backend 예외도 결과를 기록하고 원 소유자에게 다시 전달한다. 자동 복귀·그리퍼 해제 없음.
backend는 주어진 deadline/timeout 안에 반환하고 원래 정지 처리를 연결해야 한다.
Python callback을 강제 종료하는 watchdog은 구현하지 않았다.

## 실행과 설정

아래 명령은 `lockerbot_main`에서 실행한다. 사용자가 알려준 인터프리터만 외부 checkout의 것을 빌린다.
기존 `run_lockerbot_lab.sh --execute`나 실물 트레이 시험기는 오프라인 시험에 사용하지 않는다.

```bash
export LOCKERBOT_LAB_PYTHON="/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_checkout/runtime/app/.venv/bin/python"
export PYTHONDONTWRITEBYTECODE=1

# 기본/도움말: 장비 연결 없음
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --help

# 기존 모델 운영 영역과 미확정 후보 설정 확인. 로봇/카메라 없음
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --check-config --model-layout

# 호출부가 보관한 기존 teaching을 쓰는 경우(트레이 키가 실제 있어야 함)
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --check-config --teaching /path/to/teaching.json

# 합성 시험. --output은 존재하지 않는 새 경로로 지정
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --demo objects --model-layout --output /tmp/stage-demo-new
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --replay /tmp/stage-demo-new
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --demo empty --model-layout
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --demo missing-depth --model-layout

# 새 시험
"$LOCKERBOT_LAB_PYTHON" -m unittest discover -s return_selection_dev/tests -p test_lab_stage_observation.py -v
```

목표 충족 종료코드는 0, 부분 관측/제한/설정·관측 오류는 2, 사용자 중단은 130이다.
`--demo missing-depth`의 종료코드 2는 정상적인 불완전 관측 시험 결과다.

현장 준비는 `stage-observation.json`의 null을 실측/검사된 후보 회전·이동·관절·경유점,
정확도를 확인한 그리퍼 마스크와 출처로 채우는 것부터 시작한다.
새 모서리 파일은 필수 조건이 아니며 운영 teaching은 그대로 사용할 수 있다.
`baseline_from_teaching(teaching, calibration, flange_tcp, intrinsics, source=...)`로
기존 `tray_scan`에서 기준 카메라 자세를 만들고 `build_candidates()`로 추가 후보를 만든다.

현장 관측 전용 연결의 API 형태는 아래와 같다. **이번에 실행하지 않았고 원클릭 실물 CLI도 활성화하지 않았다.**
`robot`, `vision`, 아래 검사/이동 콜백은 현장 소유자가 이미 준비한 객체여야 한다.

```python
from lab_stage_observation.borrowed import BorrowedBackend
from lab_stage_observation.session import Session

backend = BorrowedBackend(
    vision, robot, calibration, policy,
    phase=current_phase, scene_change=confirmed_scene_change,
    evaluate_route=check_full_observation_route, move_checked=move_checked_observation_route,
    gripper_mask=validated_gripper_mask, gripper_source=mask_source,
)
# 기본값으로는 실물 이동하지 않음. 현장 승인 후 관측 전용 호출에만 명시적으로 허용.
result = Session(teaching, candidates, baseline, calibration, calibration_source,
                 backend, policy=policy, teaching_source=teaching_source).run()
```

향후 실물 이동을 허용하는 경우에만 `.run(allow_observation_motion=True)`를 사용한다.
이 옵션도 전체 경로 검사 부재를 우회하지 못한다. 현재 BorrowedBackend 기본 검사는 미검증이다.
관측 어댑터가 반환하는 노출 동기화 미검증 상태도 완료 판정에 남는다.
새 카메라/그리퍼/서랍 초기화나 운영 DB 연결을 자동으로 하지 않는다.

## 기존 수납과의 관측 교체

이후 사용자 확인은 **관측 과정 교체, 파지·수납 유지**이다.
`run_entry_tray(observation_provider=...)`와 `run_entry_tray_active()`를 추가하여
관측 공급자를 교체할 수 있다. 실제 경로/설정이 준비되지 않은 기본 실물 명령을 자동 변경하지 않았다.
다시점 자료를 단일 시점 자료로 합치지 않고, 새 정지 프레임 확인 후 같은 프레임의
원 파지용 검출 객체를 기존 계산에 전달한다.
후보는 장면에 따라 조준 자세를 갱신할 수 있으며 파지·수납 본체는 유지한다.
연결 범위·실패 처리·제약·사용법은 [관측 교체 설명서](stage_observation_integration.md)를 참고한다.

## 시험 기록과 현장 확인 항목

새 시험 36개 통과: 보정/회전/단위/TCP 중복, teaching 우선순위와 두 중심,
중복 시점, 그리퍼 가림, 보간/누락, 윗면 분리, 중복 종류 인스턴스,
관계 충돌, 시점별 미검출/실제 제거, 유효시간, 종료 상태/중단/예외,
원자료 보존, 기본/import/help의 장비 비초기화, 원래 8회 추론 재사용.
사용자 인터프리터 Python 3.12.3, NumPy 1.26.4/SciPy 1.11.4/OpenCV 4.11.0에서 실행했다.

관련 기존 시험은 별도의 무장비 실행으로 모두 통과했다:
`test_lab_tray_observation.py` 21개, `integration` 10개, `dispatch_regressions` 15개,
`flow` 30개, `session` 8개, 총 84개.
이 실행은 시스템 Python 3.12.3/NumPy 1.26.4/SciPy 1.11.4/OpenCV 4.6.0이었다.
기존 모의 파지 계획/수납 콜백을 시험한 것이며 실물 파지나 운영 DB 시험이 아니다.

합성 물품/빈 영역/깊이 누락 CLI와 JSON/NPZ 저장 후 재생도 확인했다.
실제 센서·로봇 성공률을 측정한 결과는 없다.

현장에서 남은 항목: grip 전체 변환과 hand-eye 적용/재현 오차, 노출-자세 대응과 이동 후
센서 버퍼, 실제 FOV와 운영 영역/물리 스테이지 차이, 허용 후보 기울기·거리·조준점,
IK/FK 및 모든 중간/탈출 구간, 손목/관절 연속성, 카메라·브래킷·RG2·케이블 여유,
그리퍼 마스크의 관심 영역 가림 정확도, 장면 변화 임계값과 15초 안 유효 시점 확보,
원래 수납으로 넘길 최신 입력 경계이다.

## 연구 참고 범위

[MVP](https://arxiv.org/abs/1809.08564)의 공개 초록에서 확인한 불확실성 기반 시점 선택,
[Heuristic Active Vision](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2021.696587/full)의
본문에서 확인한 미관측 영역에 대한 규칙 기반 방향 선택,
[Closed-Loop NBV](https://arxiv.org/abs/2207.10543)의 공개 초록에서 확인한 반복 관측/계획 갱신,
[GPD](https://arxiv.org/abs/1706.09911)의 공개 초록에서 확인한 부분·잡음 RGB-D의 파지 인식 한계를 참고했다.
확인하지 않은 논문 세부 알고리즘의 재현을 주장하지 않는다.
논문 학습 모델/파지 방식/점수/장비 성공률은 적용하지 않았다.
스테이지 전체 격자, 점수 가중치, 종료 임계값은 이번 프로젝트의 초기 적용 설계이다.
