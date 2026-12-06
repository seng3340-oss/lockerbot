# 능동 관측 단일 실행기 — 연결 전 준비와 현장 확인

## 현재 시험: 능동 관측 → 파지 → 서랍 수납만 실행

2026-12-06 사용자 확인을 반영한 **모듈 단독 시험**은 아래 명령을 사용한다.
이 절의 명령이 아래의 이전 전체 업무 실행 안내보다 우선한다.

```bash
cd "/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_main"
bash scripts/run_lockerbot_stage_test.sh --execute
```

- 초기 RG2 개방·대기 자세 준비 → 기존 `tray_scan` 정지 관측 → 추가 관측 자세 자동 계산
  → 선택한 시점으로 이동·정지 촬영·장면 갱신 → 기존 파지·서랍 수납 순서다.
- 얼굴·카드·음성·근태 흐름을 시작하지 않는다. 수납 완료 기록은 시험 로그에만 남기며 운영 DB를 열지 않는다.
  카드 관측 자세의 기존 기하 보정은 `tray_scan` 생성에만 사용하고 카드 인식은 실행하지 않는다.
- 추가 관측 자세를 미리 교시할 필요가 없다. 기본 설정은 `config/lab/stage-observation-test.json`이며
  `candidate_generation.mode: from_baseline_rgbd`가 첫 실제 촬영 자세·깊이·화각과 호출부 teaching의
  운영 영역에서 후보 8개를 계산한다. 기준 관측은 후보 8개에 포함하지 않는다.
- 계산 초기 범위는 `각도=min(수평·수직 화각)/(2×후보 수)`,
  `변위=min(운영 영역 짧은 변/후보 수, 측정 깊이×tan(각도))`다.
  이는 기하 휴리스틱이며 실측 이동 승인 범위나 충돌 검증 결과가 아니다.
  깊이·변환이 없거나 기존 중복 시점 기준보다 변위가 작으면 임의 거리로 대체하지 않고 원인을 반환한다.
- 매 촬영 후 미확인 깊이·물품 표면·겹침·그리퍼 가림을 반영해 조준점과 후보 순위를 갱신한다.
  모든 후보를 순서대로 방문하지 않으며, 선택한 후보만 기존 IK/FK/MoveJ 함수로 준비·이동한다.
  그리퍼 장착 형상이 미검증이면 가림 예측도 미검증으로 남는다. 가림이 반드시 해소된다고 보장하지 않는다.
- 실제 저장 teaching이 생성한 모델 teaching보다 우선한다. 독립 실행도 기존 `model_teaching()`을 사용하며
  관측 중심 325 mm와 운영 영역의 기하학적 중심 365 mm를 통일하지 않는다.
  운영 영역 340×250 mm를 실물 250×250 mm 경계로 표시하거나 보정하지 않는다.
- 관측 실패·시간 상한·후보 소진을 성공으로 바꾸거나 단일 시점 수납으로 우회하지 않는다.
  파지 방식 기본값은 기존 A(`center_normal`)이며 별도 최종 재촬영은 추가하지 않는다.

제공된 Python/DSR 경로, domain 30, FastDDS를 기본으로 사용한다. 기존 드라이버 재사용이 기본이며
준비 중인 기존 드라이버는 최대 150초 기다린다. TCP 읽기 후 기존 `open_robot()`이 `grip` 선택·검증을 맡는다.
새 드라이버가 필요하면 실제 컨트롤러 IP를 명시해야 하며 실행기가 임의 주소로 연결하거나 기존 컨테이너를 교체하지 않는다.

장비를 열지 않는 사전 확인:

```bash
bash scripts/run_lockerbot_stage_test.sh --check --json
bash scripts/run_lockerbot_stage_test.sh --import-check --json
```

`--check`의 `runtime_pending: candidate_settings, adaptive_settings`는 수동 설정 누락이 아니다.
첫 실제 RGB-D 이후 계산한다는 뜻이다. `blocked`가 비어 있어야 한다.
`--help`·기본 실행·import는 장비를 열지 않는다. 실제 조회는 명시적인 `--live-check` 또는 `--execute`에서만 한다.

시험 로그는 `runs/stage-module-test/session-*/`에 저장된다. `summary.json`에서 완료·보류·실패와
`failed_phase`를 확인하고 이벤트 로그에서 후보 계산/선택, 촬영·추론 소요시간을 구분한다.
시험 중단 시 원본 정지 처리를 사용하고 임의 자동 복귀·그리퍼 해제·서랍 닫기를 추가하지 않는다.

모듈 단독 실행기 추가 후 최종 오프라인 회귀 시험은 **482개 통과**(관측·트레이 436,
최신 공통 연결 Mock 31, 중단 처리 15), 실패·오류·건너뜀 0이다.
고정 Git 원본 보존 검사와 시험 중 소스 변경 0을 확인했다.
결과: `/tmp/lockerbot-full-conflict-swxs4k59/module-only-final-confirmed/`.
별도 교차 검토에서는 기본 자동 설정 그대로 합성 기준+추가 2시점의 목표 충족과
깊이 전부 누락 시 추가 이동 없이 오류 반환을 확인했다. 실제 센서·로봇 통합 시험 결과는 아니다.

아래의 수동 후보 null 설정 요구와 얼굴·카드 자산 준비는 이전 전체 업무 실행기
`run_lockerbot_stage.sh`의 안내다. 현재 모듈 단독 시험의 필수 조건으로 적용하지 않는다.

이 문서는 최신 완성본 `166c26b`를 기준으로 추가한 현장 runtime/실행기 안내다.
기존 파지·수납 동작과 모델·teaching 로딩은 그대로 사용한다.
이번 작업에서 실제 로봇·그리퍼·서랍·센서 연결·운영 SQLite는 실행하지 않았다.

## 지금 완료한 소프트웨어 준비

- `scripts/run_lockerbot_stage.sh`가 이 프로젝트 소스를 사용한다. Python은 제공된
  `../lockerbot_checkout/runtime/app/.venv/bin/python`, DSR은 `/home/rokey/ws_cobot_pjt/ws_dsr`,
  ROS domain은 `30`을 실행 프로세스에만 적용한다. 각 기존 환경변수/옵션으로 재정의 가능하다.
- 기본 runtime은 저장소의 `lab_stage_observation.runtime:build`이며 별도의 모듈명을 작성할 필요가 없다.
  새 기본 설정은 `runtime.validation_mode: native`로 원본 `camera_target_joints()`의 IK/FK/관절 범위와
  `HandoverRobot.move_camera_view()`의 시작 자세·동기 MoveJ·도착·중단 처리를 재사용한다.
  후보 전체의 IK를 미리 계산하지 않고 기하 순위에서 선택한 후보만 준비한다.
- `--execute`에만 자산 준비 → 정적 점검 → 실제 import/ABI 검사 → 기존 driver 재사용
  → 기존 main 연결이 포함된다. 기본 실행/`--check`/`--help`는 장비를 열지 않는다.
- 기존 등록 얼굴 배열은 원본 내용을 바꾸지 않고 `runtime/stage-face/`의 NPZ 읽기 캐시로 복원했다.
  원본 3개 NPY와 캐시 내부 바이트 해시가 일치한다. 등록자·특징·인증 정책을 바꾸지 않았으며
  `--test-unknown-face`나 `--accept-any-card`를 자동으로 켜지 않는다. `/runtime/`은 기존 Git 제외 영역이다.
- 실제 선택 Python에서 NumPy/SciPy/OpenCV/Torch/Ultralytics/RealSense/YAML/InsightFace/ONNX Runtime 및
  ROS/DSR/OnRobot 서비스 타입 import/ABI 검사를 통과했다. 카메라·노드·모델·DB·네트워크 생성은 차단했다.
- 별도 프로세스에서 기존 얼굴/카드/물품 로더와 실제 로컬 가중치를 읽어 검은 합성 CPU 영상으로
  검출 호출을 완료했다. 카메라·로봇·운영 DB·네트워크는 차단했으며 실제 얼굴 인식 정확도 시험은 아니다.
- 기본 `frame_metadata_mode: native_stationary`는 원본 `scan_items()`의 촬영 전후 flange 비교를 사용한다.
  SDK clock 옵션 변경·warmup·fresh-frame 재읽기·별도 SDK 사전 probe를 추가하지 않는다.
  원촬영 시각과 촬영 전후 자세를 보존하며 `exposure_sync_verified=False`로 SDK 노출 동기 검증과 구분한다.
- 관측 완료 뒤 별도 최종 8프레임을 다시 촬영하지 않고, Session에 보존한 유효 시점의 원본 스캔 결과를 재사용한다.
  원본 `_stable_grasp()`의 실제 성공 결과만 인계하며 불안정 물품은 보류한다. 여러 시점의 점/법선을 섞지 않는다.
  같은 관측·정책 객체·파지 방식·기준 높이에 대한 `analyze_overlap()` 결과도 인계와 수납 사이에서 재사용한다.
- 검증한 경로 증거와 SDK 노출 동기 검사가 필요한 별도 실험에서는 기존 `validation_mode: certified`,
  `frame_metadata_mode: sdk_exposure_pose_bracket`를 명시할 수 있다. 설정을 생략한 과거 사용자 파일도
  기존 엄격 모드를 유지한다. 새 기본 설정 파일의 native 모드는 추가 형상 검증을 했다는 의미가 아니다.

## 후보 계산과 이동 직전 시각 확인

후보 순위 계산은 시작/완료 시각의 차이로 정상 후보를 거부하지 않는다.
현재 자세와 후보의 시작·목표·경유 경로, 기존 검사 결과를 연결해 비교하며, 이 결과 자체는 이동 허가가 아니다.
후보 생성이 끝나면 실제 현재 자세를 읽고, 선택한 후보만 관절 자세를 준비한다.
기하 비교 자체에는 로봇 조회가 없으며, 실제 이동 시 원본 이동 함수를 호출한다.
원본 이동 함수가 실제 시작 자세·관절·목표 FK·도착을 확인한다.
native 모드의 파지 유효시간은 원본처럼 **배치의 마지막 실제 측정 시각으로부터 15초**다.
스캔에 시간이 걸렸다는 이유로 배치 첫 프레임에 추가 15초 검사를 적용하지 않는다.
각 프레임의 원촬영 시각·나이와 실제 flange 대응은 그대로 보존한다.
이전 certified 모드는 기존의 개별 프레임 유효시간 조건을 유지한다.
`policy.retain_overview_history: true`는 세션 내 전체 배치 이력만 유지한다.
이전 시각을 갱신하지 않으며 파지 입력을 오래 사용하도록 허가하지 않는다. 장면 변경 시 이력은 무효화한다.
후보 준비·평가 중 전체 시간 상한에 도달하면 이동하지 않고 시간 상한으로 종료한다.
기존 파지·수납 동작은 유지한다. 추가 최종 촬영을 없앤 현재 구조의 검증 결과는 아래에 별도로 기록한다.
이전 시각 문제 수정 단계에서는 367개 회귀 시험이 통과했다. 현재 원본 재사용 변경의 최종 검증은 아래에 기록한다.

## 현재 바로 실물 실행할 수 없는 이유

기존 teaching의 기준 중심·운영 영역은 재사용한다. 새로운 실물 모서리 파일을 요구하지 않는다.
다만 저장소에서 **추가 관측 후보와 적응형 조준의 실제 허용값을 찾지 못했다.**
현재 template의 후보 회전/변위 8개와 `adaptive.max_aim_shift_mm/max_rotation_deg`는 null이므로
이 두 설정은 여전히 이동 전 확인이 필요하다. 기존 중심/운영 영역을 임의로 축소하거나 새 이동값을 만들지 않는다.

native 모드는 추가 수동 경로 certificate나 임의 구간 관절 변화 한계를 요구하지 않는다.
미검증 그리퍼 형상은 가림을 줄이는 구도 선택에 참고하고 전체 후보를 일괄 차단하는 근거로 쓰지 않는다.
실제 영상의 그리퍼 제외와 깊이·파지 안정성 판단은 원본 스캐너를 그대로 따른다.
원본 IK/FK/MoveJ 검사로 중간 경로·카메라/케이블·복귀 여유가 별도 검증됐다고 표시하지 않는다.
동기 이동 중 Python의 전체 관측 기한이 원본 컨트롤러 명령을 강제로 중단시키는 구조도 아니다.
명령 반환 후 시간이 초과하면 후속 촬영/이동을 중단한다.

현장 설정 파일 우선순위는 `--config` > `LOCKERBOT_STAGE_CONFIG` >
존재하는 `config/local/stage-observation.json` > 저장소 template다.
`config/local/`은 기존 Git 제외 영역이다. 확인한 현장 파일을 여기에 보존하면 업데이트 때 잃지 않는다.
template의 null을 임의 숫자로 채우거나 `mounting_verified:false`를 true로 바꾸지 않는다.
기존 현장 사용자 파일에 새 원본 방식을 적용하려면 `runtime.validation_mode: native`,
`runtime.frame_metadata_mode: native_stationary`, `policy.retain_overview_history: true`를 명시한다.
개방 폭은 기존 `lab_entry.RG2_IDLE_OPENING / 10`에서 해석한다.

## 케이블 연결 전 실행 가능한 명령

프로젝트 루트에서 실행한다. 환경변수를 따로 입력하지 않아도 제공된 기존 경로를 기본으로 사용한다.

```bash
bash scripts/run_lockerbot_stage.sh --check
bash scripts/run_lockerbot_stage.sh --import-check --json
bash scripts/run_lockerbot_stage.sh --prepare-assets
bash scripts/run_lockerbot_stage.sh --print-command
```

`--import-check`만 자식 프로세스에서 ROS/DSR setup을 source한다. rclpy.init/노드·센서·모델·DB·네트워크
초기화는 금지한다. Ultralytics/Albumentations의 선택적 버전 네트워크 조회는 설치된 코드가 지원하는
offline 환경변수로 억제하고 guard를 유지한다. 설정/캐시는 임시 디렉터리만 사용한다.
실행기가 자동 pip/apt 설치·버전 변경·이미지 pull·sudo를 수행하지 않는다.

## 현장 파일을 확인한 뒤 쓰는 단일 명령

기존 driver를 재사용하는 경우:

```bash
bash scripts/run_lockerbot_stage.sh --execute
```

driver까지 새로 시작하는 경우 실제 확인한 컨트롤러 IP를 명시한다:

```text
bash scripts/run_lockerbot_stage.sh --execute --driver start --robot-host <실제_컨트롤러_IP>
```

기존 운영기에 `192.168.1.100` 기본값이 있지만 이 장비의 실제 주소를 확인한 자료는 없으므로
새 driver 기동에서는 예시/default 주소를 확정하지 않는다. 이미 준비된 driver 재사용에는 IP가 필요하지 않다.
사용자 지시에 따라 기본값은 기존 겹침 수납과 같은 `reuse`이다. 새 driver를 자동 기동하지 않는다.
기존 driver가 준비되지 않았다면 원래 사용하던 방식으로 연결한 뒤 다시 실행한다.
기존 컨테이너는 교체/삭제하지 않고, 이 실행기가 실패 후 driver를 임의 stop/kill하지도 않는다.

실행 기본값은 기존과 같은 `--model-layout --drawer-io controller --drawer-plan --typed-input --no-voice
--no-wall-push`와 명시적인 능동 관측/A 방식이다. `--tray-grasp-method reflection`을 주면 그 값을 그대로 전달한다.
기존 사용자·카드 확인과 작업 구역 확인 절차는 유지한다. 이 단일 명령을 이번 작업에서 실행하지 않았다.

`--live-check`는 사용자가 명시적으로 선택할 때만 ROS 상태/TCP 읽기·그리퍼 서비스 존재·카메라 목록을 확인한다.
pipeline·그리퍼 명령·이동·운영 DB를 시작하지 않지만 실제 연결 조회이므로 이번에는 실행하지 않았다.

## 실패 시 확인 순서

실행기는 stage 설정, import/ABI, driver 준비, ROS 읽기, gripper 서비스, camera inventory,
초기 SDK metadata, 관측 중단 원인을 구분한다. 상태 6/서비스 오류를 자동 해제하거나
단일 시점 수납으로 조용히 바꾸지 않는다. 기존 필수 정지를 유지하고 원예외/파지 상태를 전달한다.
카메라가 늦게 반환한 자료는 시간 제한 내 성공으로 바꾸지 않는다. 원 촬영 시각과 15초 파지 유효시간은 유지한다.

## 2026-12-06 최종 확인

| 확인 | 실제 결과 |
|---|---|
| 기존 관측/수납 + 신규 runtime/SDK/시작/실행기 시험 | 317개 통과 |
| 최신 공유 API/원본 보존/기록 Mock | 31개 통과 |
| 중단/파지 전 만료/원관측 보존 | 15개 통과 |
| 합계 | **363개 통과, 실패/오류/건너뜀 0** |
| 시험 중 소스 고정 | 71개 소스/시험/설정의 전후 SHA256 변경 0 |
| 실제 import/ABI | 제공 venv의 9개 라이브러리 + rclpy/DSR/OnRobot 서비스 타입 통과 |
| 실제 가중치 무장비 시험 | 기존 얼굴/출입증/물품 로더 및 검은 합성 CPU 영상 검출 호출 통과 |
| 기존 등록 자료 | NPZ 캐시 내부 바이트가 기존 NPY 3파일과 일치 |
| 현재 정적 현장 준비 | **5항목 미설정으로 차단**; 장비/DB/driver/ROS source 0 |

import 때 Ultralytics의 선택적 DNS 조회가 guard에 막힌 첫 결과가 있었다. 설치된 공식 코드의
`YOLO_OFFLINE=true`를 확인해 적용한 뒤 재실행했고 모든 항목이 통과했다. 네트워크 guard를 없애지 않았다.
시험 모듈 격리 때문에 OpenCV를 재import하던 오류도 테스트 초기 import 순서로 수정했으며,
깨끗한 별도 프로세스의 실제 OpenCV 4.11.0 import는 정상임을 확인했다.

실제 확인한 버전은 NumPy 1.26.4, SciPy 1.11.4, OpenCV 4.11.0, Torch 2.9.1+cpu,
Ultralytics 8.4.220, pyrealsense2 2.59.2, YAML 6.0.1, InsightFace 0.7.3, ONNX Runtime 1.32.0이다.
패키지 설치/버전 변경은 하지 않았다. 새로운 실물 검증값도 생성하지 않았다.
현장 파일과 실제 주소(새 driver가 필요한 경우)를 확인하기 전에는 전체 실물 실행 준비 완료로 판정하지 않는다.

전체 모의 결과는 `/tmp/lockerbot-full-conflict-swxs4k59/cable-command-final/`에 있다.
실제 모델 합성 시험 결과는 `/tmp/lockerbot-stage-model-proof-i1lbg506/result.json`에 있으며,
Mock 시험 수와 합치지 않는다. 임시 로그는 영구 운영 기록이 아니다.

## 계산 지연 확인

Session 로그의 `candidates_regenerated.planning_seconds`, `candidate_ranking.ranking_seconds`,
`selected_candidate_prepared.preparation_seconds`와 기존 관측의 `processing_seconds/capture_diagnostics`를 구분한다.
후보 순위 계산은 controller RPC 0회이며, 선택 후보 준비와 실제 촬영/추론 시간을 별도로 확인할 수 있다.
실제 장비의 소요시간 개선율은 아직 측정하지 않았다.

## 이번 변경의 오프라인 확인

- 합성 자료에서 추가 후보 8개의 기하 순위 계산은 controller RPC 0회였다.
- 기준 1시점 + 추가 2시점 예제에서 초기/갱신 후보 전체의 IK 준비는 0회, 선택 후보 준비는 2회였다.
- 관측 완료 뒤 추가 최종 촬영은 0회다. 이 예제의 프레임/추론 수는 이전 32개에서 24개로 줄었다.
- 동일한 원자료의 장면 통합과 겹침 분석을 반복 계산하지 않는 회귀 시험을 통과했다.
- 원본 깊이·정지·파지 안정성 조건과 위치/방향/오프셋/속도/힘/서랍 동작은 변경하지 않았다.
- 실제 카메라/로봇/그리퍼/서랍/운영 DB는 실행하지 않았다. 실물 처리 시간이나 성공률을 측정한 결과가 아니다.

최종 관련 회귀 시험은 **394개 모두 통과**했다(관측/트레이 348, 최신 공통 연결 Mock 31, 중단 처리 15).
실패·오류·건너뜀은 0개이며 시험 중 소스 변경도 없었다. 고정 Git 원본 보존 검사와 독립 교차 검토를 포함한다.
결과: `/tmp/lockerbot-full-conflict-swxs4k59/native-efficiency-final/`

주요 변경 파일은 `runtime.py`(원본 이동/정지 검사), `factory.py`·`planner.py`·`session.py`(선택 후보만 준비),
`perception.py`·`borrowed.py`(원본 정지 관측 재사용), `handoff.py`·`lab_tray_scan_contract.py`·`lab_tray_vision.py`
(원본 파지 안정성 증거/기존 자료 인계), `lab_tray_flow.py`(같은 분석 결과 재사용/승인 후보 필터)다.
설정은 `config/lab/stage-observation.json`, 사전 점검은 `scripts/lab_stage_preflight.py`에 반영했다.
`lab_entry_vision.py`, `lab_entry.py`의 `LabMotion`, 기존 파지 기하/오프셋 구현은 이 변경에서 수정하지 않았다.

## 관측 차단과 통합 충돌 보완

- native 배치 유효시간은 `freshness.observation_fresh()`를 장면 등록·유지·인계에서 함께 사용한다.
  마지막 실측 기준 15초이며 각 원프레임의 미래/비정상 시각은 계속 거부한다. 원시각을 갱신하지 않는다.
- 미등록 전경은 원본 `lab_drawer_space`의 `RASTER_MM=2`, `SPECK_AREA_MM2=150`,
  `OCCUPIED_HEIGHT_MM=12`와 3×3 형태 필터를 재사용한다. 기존 5/8 프레임 지지가 있어야 전경으로 남긴다.
  서로 떨어진 깊이 이상점 두 개를 10mm 격자 두 칸의 물체로 확대 해석하지 않는다.
  같은 영역의 후속 안정 물품 또는 측정된 빈 바닥은 예전 미등록 전경을 해소한다.
  깊이 누락·미관측만으로 전경을 삭제하거나 빈 공간을 확정하지 않는다.
- 스테이지 가시점이 0인 후보는 이미 계산한 투영 결과로 제외한다. 추가 IK/4모서리 투영 검사를 하지 않는다.
- 최신 시점의 미검출은 이전 유효 파지 자료 탐색을 막지 않는다. 진짜 빈 배치는 알려진 물품이 없고
  그 시점의 빈 상판 증거가 있을 때만 선택한다. 서로 다른 시점의 좌표·법선을 섞지 않는다.
- active 부분 수납의 실제 `TrayResult`를 정상 복귀 후에도 반환해 `--once`의 종료 코드 2로 전달한다.
  기존 근태·DB 기록과 실제 복귀 정책은 변경하지 않았다.
- 관측 자체 예산의 초과는 `BudgetExceeded`로 구분해 시간 상한 상태를 반환한다.
  실제 RPC `RuntimeError/TimeoutError`나 사용자 중단은 원래 오류와 정지 처리를 유지한다.
- 예외가 난 최근 Session의 결과도 현재 관측 결과와 이력에 보존한다.

### 상판 평면은 운영 좌표와 별도

상판과 teaching 기준면이 다르면, 호출부 teaching의 `tray_surface_reference`에
`point_base_mm`(실측 Base XYZ 점), `normal_base`(Base 위쪽 법선), `source`(측정 출처)를 전달할 수 있다.
독립 설정은 같은 형식의 `surface_reference`를 선택적으로 제공한다. 실제 호출부 입력이 우선이다.
값이 없으면 기존 teaching 평면을 그대로 사용하며, 새로운 모서리 4점 파일을 필수로 요구하지 않는다.
관측 중심·운영 경계·기하학적 중심·기존 파지 입력은 변경하지 않는다.
작업대 대비 +10mm를 Base Z=10mm로 넣지 않으며 null을 임의 실측값으로 채우지 않는다.
이 평면 입력만으로 250×250mm 실물 경계가 검증됐다고 표시하지 않는다.
원본과 같은 12mm 이하 미등록 저물체를 전경 차단으로 모두 검출한다고 보장하지 않는다.
바닥의 높이 차이를 임의로 빈 공간으로 바꾸지 않으므로 빈 스테이지 확인에는 실제 기준면 정합이 필요하다.

### 기본 시간 로그

새 기본 설정의 `observation_logging.enabled: true`는 Session 통계만
`runtime/stage-observation-events/session-*/events.jsonl`에 보존한다.
첫 이벤트 이전에는 파일을 만들지 않고, RGB-D·점군 압축은 하지 않는다.
기하 계획·순위·선택 후보 준비·이동 직전 검사·이동 완료 시간과 촬영/추론 통계가 구분된다.
로그 IO가 실패하면 해당 sink만 중단하고 원래 장비 오류·관측 결과를 보존한다.
과거 설정에서 이 블록을 생략하거나 enabled:false로 두면 기존 메모리 이벤트만 유지한다.

### Git 통합 범위

최신 원본 166c26b의 공통 진입점 최소 연결과 새 관측 파일만 분리 통합한다.
원본 작업 트리의 HEAD/인덱스/브랜치·사용자 미커밋/미추적 작업은 변경하지 않는다.
과거 HEAD 기준으로 최신 내용을 재병합할 때 생기는 9개 텍스트 충돌과 달리,
통합 패치는 최신 커밋을 직접 기준으로 만든다. 다른 서랍 모듈·runtime·사용자 데이터는 포함하지 않는다.
검증한 통합 사본과 최신 기준 패치 경로는 최종 작업 보고에 기록한다.

이번 보완의 최종 관련 회귀 시험은 **420개 모두 통과**했다(관측/트레이 374, 최신 공통 Mock 31, 중단 처리 15).
실패·오류·건너뜀은 0개이며 원본 보존 검사도 포함한다.
결과: `/tmp/lockerbot-full-conflict-swxs4k59/active-repair-verified/`
기존의 최신 미검출 즉시중단 기대 1개는 유효 이전 관측 재사용 계약으로 수정했고, 삭제/skip하지 않았다.
실제 센서·로봇·그리퍼·서랍·운영 DB는 실행하지 않았다. 후보/적응 범위 null은 그대로이며 실측 완료로 바꾸지 않았다.
