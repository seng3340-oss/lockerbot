# LockerBot 능동 관측 모듈 개발 인수인계

작성 기준일: 2026-12-06. 수신 대상은 현재 모듈을 기반으로 새 모듈을 개발할 담당자 또는 코딩 에이전트다.
현재 모듈은 기존 겹침 물품 수납의 **관측 과정을 능동 다시점 관측으로 확장**하고, 완성된 파지·서랍 수납을 재사용한다.
새 모듈의 목적과 변경 범위는 아직 지정되지 않았다. 반환 기능 개발이나 파지 방식 교체로 임의 해석하지 않는다.

## 1 바로 전달할 자료

| 자료 | 용도 |
|---|---|
| [이 문서](README.md) | 요구사항·구조·계약·설정·실패 대응 전체 설명 |
| [다음 작업 시작 지침](NEXT_AGENT_PROMPT.md) | 새 대화에 그대로 전달할 문구 |
| [파일 목록과 해시](files.json) | 현재 소스·설정·시험·문서의 경로와 SHA256 |
| [현재 Git 상태](git-status.txt) | 인수인계 당시 수정·미추적 파일 목록 |
| [직전 회귀 시험 결과](verification.json) | 실제 기록된 482개 오프라인 시험 결과 사본 |
| [현장 실행 안내](../stage_observation_runbook.md) | 현재 모듈 전용 명령과 로그 확인 방법 |

이 폴더는 문서와 상태 증거다. 코드·가중치·ROS 환경 전체를 복제한 설치 패키지가 아니다.
다른 컴퓨터로 이전할 때는 `files.json`의 파일과 기존 프로젝트 의존성을 함께 전달해야 한다.
이전 문서는 개발 단계별 상태가 섞여 있으므로 현재 기본 실행과 자동 후보 정책은 이 문서와 runbook 첫 절을 우선한다.

## 2 확정된 사용자 의도

1. 처음 소지품이 어떻게 놓여 있든 물품 더미 중심을 먼저 구하지 않고 기존 스테이지 운영 좌표로 관측을 시작한다.
2. 초기 자세는 사용자가 알고 있는 기존 `tray_scan`이다. 그 위치에서 촬영·물품 인식·깊이 분석·다음 자세 계산을 진행한다.
3. 추가 관측 자세를 사용자가 미리 설정하지 않는다. 초기 실제 RGB-D와 현재 장면에서 자동으로 계산한다.
4. 처음부터 겹침이 없거나 잡을 물품 하나가 보여도 전체 다시점 관측을 생략하지 않는다.
5. 촬영 중 얻은 자료로 관측에 유리한 방향·조준점과 다음 후보 순위를 계속 갱신한다.
6. 관측 결과를 기존 파지·서랍 수납으로 연결한다. 모듈 시험은 관측만이 아니라 수납 완료까지 포함한다.
7. 얼굴·카드·음성·근태·운영 DB를 포함하는 전체 업무 흐름은 모듈 단독 시험에서 제외한다.
8. 기존 Git 완성본의 일반 수납과 겹침 파지를 우선한다. 겹침 전용 검사를 일반 물품까지 확대하지 않는다.
9. 불필요한 중복 추론·전체 후보 IK·관측 후 최종 8프레임 재촬영을 추가하지 않는다.
10. 계산 시작·완료 시각 차이만으로 정상 후보를 버리지 않는다. 실제 촬영 시각과 기존 파지 유효시간은 보존한다.

## 3 작업 위치와 Git 기준

| 항목 | 확인한 값 |
|---|---|
| 작업 소스 | `/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_main` |
| 원격 저장소 | `https://github.com/seng3340-oss/lockerbot.git` |
| 현재 로컬 브랜치 | `main` |
| 현재 로컬 HEAD | `73ec3d87a7aff236ac61c671e97ab3f3956fb183` |
| 직전 작업에서 확보해 비교한 Git 완성본 | `166c26b6313c958541a0696f897e37aecd90a8d7` |
| 처음 전달받은 참고 브랜치 | `feat/tray-overlap-module-api-20261204` |
| 초기 참고 커밋 | `f2cae105eb36d8efa4f1f36ebd65a8456382d719` |

로컬 HEAD가 비교 완성본보다 이전이어도 현재 작업 트리 파일에는 최신 코드와 사용자 변경이 함께 있다.
현재 파일을 HEAD만 보고 옛 코드로 교체하면 안 된다. 신규 모듈 파일도 다수 미추적 상태다.
`166c26b`는 마지막으로 확인한 비교 기준이며, 이 문서 작성 중 원격 최신성을 다시 조회하지 않았다.
새 작업 시 원격이 달라졌다면 읽기 전용으로 비교한 뒤 필요한 변경 범위를 정한다.

임의 `pull/reset/checkout/clean/stash/commit/push/merge/rebase/cherry-pick` 금지.
다른 checkout·장비 workspace와 현재 별도 개발 중인 `lab_drawer_overlap_*` 파일은 수정하지 않는다.
실제 브랜치 통합이나 새 모듈의 실행 경로 변경은 요청된 범위에서만 한다.

## 4 하드웨어와 실행 환경

- 두산 M0609 6축, OnRobot RG2, 로봇 말단 RealSense D435i 한 대.
- TCP 이름 `grip`, 닫힌 손끝 기준. 기록상 플랜지 기준 위치 오프셋 `[0, 0, 250] mm`.
  새 코드에서 이 수치를 더하지 않고 실제 전체 플랜지→TCP 변환을 전달받는다.
- 실물 스테이지 250×250 mm, 작업대보다 10 mm 높음. 이 높이가 Base Z=10 mm라는 뜻은 아니다.
- 카메라는 그리퍼 위쪽이며 영상에 그리퍼가 보인다. 원형 이동만으로 가림이 해소된다고 보장하지 않는다.
- Python: `/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_checkout/runtime/app/.venv/bin/python`.
  실행 환경만 빌려 쓰며 해당 checkout의 소스는 수정하지 않는다.
- ROS 2 Jazzy, DSR `/home/rokey/ws_cobot_pjt/ws_dsr`, domain `30`, 기본 RMW `rmw_fastrtps_cpp`.
- 기본 controller prefix `/dsr01/dsr_controller2`, RG2 서비스 `/onrobot/sendCommand`.
- wrapper 기본 드라이버 정책은 `reuse`, 컨테이너 이름 `lockerbot_lab_driver`, 준비 대기 최대 150초.
  기존 드라이버를 자동 삭제·재시작하지 않는다. 새 기동에 필요한 실제 IP는 별도로 명시해야 한다.
- 이전 준비 중 로컬 컨테이너 실행 상태와 DDS 환경을 읽기 전용으로 확인했다. 현재 로봇 접속을 증명하는 자료는 아니다.

직전 무장비 import 검사에서 확인한 버전은 Python 3.12.3, NumPy 1.26.4, SciPy 1.11.4,
OpenCV 4.11.0, Torch 2.9.1+cpu, Ultralytics 8.4.220, pyrealsense2 2.59.2, YAML 6.0.1이다.
새 모듈을 위해 Open3D·새 신경망·패키지 설치·버전 변경을 추가하지 않았다.

## 5 현재 실행 흐름

```text
run_lockerbot_stage_test.sh --execute
  ├─ 모듈 파일/설정 점검 → ROS/DSR import 검사
  ├─ 기존 드라이버 준비 대기 → 읽기 전용 연결 확인
  └─ lab_stage_test.py --execute --store
       ├─ settings() → prepare_entry() → runtime.build()
       ├─ 물품 모델·카메라 생성 (얼굴/카드 로딩 없음)
       ├─ open_robot()의 기존 grip 선택·검증
       ├─ 기존 RG2 개방·waiting 준비
       ├─ model_teaching() 생성 + 실제 저장 teaching 우선 병합
       └─ entry.run_storage()
            └─ run_entry_tray_active() / 기존 store_tray()
                 ├─ ActiveObservationProvider → 새 Session
                 │    ├─ tray_scan 기준 정지 관측
                 │    ├─ Scene 갱신 / AutomaticCandidates 생성
                 │    ├─ 기하 순위 → 선택 후보 IK/FK → 기존 이동
                 │    └─ 정지 촬영 → 장면/다음 후보 갱신 → 종료
                 ├─ 유효한 단일 시점 원본 파지 자료 선택·인계
                 └─ 기존 일반 수납 또는 겹침 상부 파지·서랍 수납
```

기준 시점 하나로 성공 종료하지 않는다. 기본은 서로 다른 추가 시점 최소 2개다.
그리퍼 초기 개방과 대기 자세 이동도 실물 실행에 포함된다.
`--observe-only`는 명시할 때만 관측 전용이며 초기 준비 동작까지 없어지는 옵션은 아니다.

관측 완료 직후 같은 장면의 마지막 확인을 위해 추가로 8프레임을 찍는 단계는 제거했다.
상부 물품 수납·재배치로 장면이 달라진 뒤의 기존 다음 관측까지 없앤 것은 아니다.
한 번 관측한 자료로 여러 번의 장면 변화 이후까지 무조건 파지하도록 바꾸면 안 된다.

## 6 주요 파일과 책임

모든 경로는 프로젝트 루트 기준이다. 전체 목록과 내용 해시는 `files.json`에 있다.

| 파일 | 책임 |
|---|---|
| `scripts/run_lockerbot_stage_test.sh` | 모듈 전용 실행·환경·드라이버 대기·점검 |
| `scripts/lab_stage_test.py` | 모듈 객체 생성/종료, 초기 준비, 시험 기록, 기본 수납 실행 |
| `scripts/lab_stage_preflight.py` | 정적 설정·파일·의존성 및 명시적 연결 조회 |
| `scripts/lab_stage_import_check.py` | 장비 초기화를 차단한 import/서비스 타입 검사 |
| `scripts/lab_stage_observation/types.py` | Policy, Frame, View, Candidate, Feasibility, Stop 등 계약 |
| `scripts/lab_stage_observation/geometry.py` | 운영 영역 격자, 카메라/플랜지/TCP/Base 변환 |
| `scripts/lab_stage_observation/config.py` | 기존 teaching 로딩·기준 자세·명시적 후보 방식 |
| `scripts/lab_stage_observation/automatic.py` | 초기 실제 관측에서 후보 이동 범위·8방향 도출 |
| `scripts/lab_stage_observation/adaptive.py` | 장면의 미확인 영역·관심 물품·그리퍼 가림에 따른 조준 갱신 |
| `scripts/lab_stage_observation/planner.py` | 통합 Scene, 공간 연결, 대표 윗면, 후보 순위·완료 품질 |
| `scripts/lab_stage_observation/session.py` | 기준/추가 방문·재시도·예산·중단·관측 상태 기계 |
| `scripts/lab_stage_observation/perception.py` | 정지 깊이·마스크·Base 점·영역/표면 처리 |
| `scripts/lab_stage_observation/borrowed.py` | 기존 vision/robot을 빌려 동일 스캔·추론 자료 수집 |
| `scripts/lab_stage_observation/runtime.py` | 원본 IK/FK/MoveJ·상태·시각 계약을 연결하는 native runtime |
| `scripts/lab_stage_observation/entry.py` | 실행 선택·설정 검증·ActiveEntryRuntime·수납 연결 |
| `scripts/lab_stage_observation/handoff.py` | 여러 시점 장면에서 기존 단일 시점 파지 입력을 명시적으로 선택 |
| `scripts/lab_stage_observation/freshness.py` | 원촬영 시각과 native 배치 유효시간의 공통 판단 |
| `scripts/lab_stage_observation/occlusion.py` | 장착물 투영과 물품/영역의 예상 가림 |
| `scripts/lab_stage_observation/camera_metadata.py` | 정지 프레임/선택적 SDK 노출 시각·자세 대응 |
| `scripts/lab_stage_observation/eventlog.py` | 부가 이벤트 기록; 원예외를 가리지 않음 |
| `scripts/lab_stage_observation/recording.py`, `demo.py` | 오프라인 자료 재생·명시적 합성 장면 |
| `config/lab/stage-observation-test.json` | 현재 모듈 단독 시험 기본 자동 후보 설정 |
| `config/lab/stage-observation.json` | 이전 명시적 후보/전체 실행용 설정 |

`lab_stage_teach.py`는 선택적인 별도 교시 도구다. 자동 후보 실행의 필수 단계가 아니다.
`run_lockerbot_stage.sh`는 기존 전체 업무 연결 실행기다. 모듈 단독 시험 명령과 혼동하지 않는다.

## 7 기존 완성본에서 재사용한 부분

| 기존 코드 | 재사용 범위 |
|---|---|
| `lab_model_layout.py`, `lab_entry.model_teaching()` | 운영 영역·관측 중심·기준 관측 생성 |
| `lab_entry.py`의 `open_robot()`, `LabMotion` | 원본 객체·TCP·일반 수납·서랍 동작 |
| `lab_entry_vision.py`의 `scan_items()`, `_stable_grasp()` | 기존 추론·깊이·정지·파지 안정성 판단 |
| `lab_tray_vision.py`, `lab_tray_scan_contract.py` | 한 번의 원본 스캔에 frame observer 연결, TrayObservation 생성 |
| `lab_tray_integration.py`의 `run_entry_tray()`, `run_entry_tray_active()` | 기존 수납 API와 관측 공급자 연결 |
| `lab_tray_overlap.py`, `lab_tray_grasp.py` | 겹침/상하·형상·법선·파지 계획 |
| `lab_tray_flow.py`, `lab_tray_motion.py`, `lab_tray_original.py` | 일반/겹침 분기, 접근·상승·그리퍼·서랍 세션·오류 처리 |
| `card_tracker/track_card*.py` | hand-eye, 카메라 목표 관절 계산·기존 동기 이동·정지 처리 |

관측 변경 때문에 닫힘 방향·법선 기반 기존 A 방식·개방 폭·파지 깊이 보정·속도·힘·서랍 적치 방식을 다시 만들지 않았다.
`center_normal`이 기본이며 `reflection`은 명시 선택할 때만 사용한다.
사용자가 수납 실물 시험에서 정한 겹침 파지 +20 mm 보정은 원본 해당 동작에 남아 있다.
다른 모듈이나 놓기 높이에 일괄 복사하면 안 된다.

## 8 좌표와 보정 계약

좌표 우선순위는 실제 호출부의 teaching → 기존 로딩/생성 함수 → 출처를 표시한 모델 설정이다.
독립 실행에서는 `lab_stage_test.settings()`와 원본 `model_teaching()`을 사용한다.
생성 결과와 저장 교시는 `{**generated, **loaded_teaching}`로 합쳐 실제 저장 값이 우선한다.
CLI에 `--teaching`을 명시하면 기본은 비모델 경로이며 필요하면 `--model-layout`도 명시한다.

| 구분 | 현재 출처와 의미 |
|---|---|
| 지정 관측 중심 | `tray_pick_axis` teaching; 모델 값 `(325, 0, 0) mm` |
| 운영 영역 | `tray_corner_a/b` teaching; 모델 X 195~535, Y -125~125, 기준 Z=0 mm |
| 영역 기하학적 중심 | 위 경계에서 계산한 `(365, 0, 0) mm` |
| 실물 크기 | 사용자 제공 250×250 mm; Base 모서리 좌표는 미확정 |
| 조준점 | 후보별로 변경 가능; 항상 지정 중심을 같은 픽셀에 고정하지 않음 |
| 상판 평면 | 기본 teaching 평면; 명시 출처가 있는 `surface_reference`만 별도 사용 |
| hand-eye | `ws_cobot2/src/lockerbot_perception/config/handover_hand_eye.json` |
| 기본 대기/관측 참조 | 같은 폴더 `handover_poses_v5.json` |
| 서랍 바닥 | `config/lab/lab-drawer-space.json`; 현재 파일 보존 |

340×250 mm 운영 영역을 250×250 mm 실물 경계로 간주하거나 임의 축소하지 않는다.
`physical_boundary_confirmed=False`를 유지한다. 작업대 대비 +10 mm를 Base Z에 자동 적용하지 않는다.

변환은 mm, 실제 자세 표기는 XYZ/ZYZ 도, 내부 강체 변환은 4×4다.

```text
T_base_camera = T_base_flange @ T_flange_camera
T_base_flange_target = T_base_camera_target @ inverse(T_flange_camera)
T_base_tcp_target = T_base_flange_target @ T_flange_tcp
```

점에는 회전·이동을 적용하고 방향/법선에는 회전만 적용한다.
보정행렬의 회전을 생략하거나 TCP 길이 250 mm를 한 번 더 더하지 않는다.
`Frame.flange_pose`는 TCP가 아니라 실제 촬영 당시 플랜지 자세다.

## 9 추가 관측 자세 자동 계산

`AutomaticCandidates.initial_slots()`의 8개 항목은 첫 관측 전 슬롯 계약이다.
동일 baseline 복사본을 8개 유효 시점으로 세거나 실제 추가 이동 목표로 사용하지 않는다.

첫 기준 `View`가 들어오면 실제 마지막 `camera_pose`, 유효 실측 stage 점군의 카메라 광학 Z 중앙값,
정렬된 깊이 내부 파라미터와 teaching 운영 영역에서 다음 값을 도출한다.

```text
N = policy.candidate_count
각도 예산 = min(수평 화각, 수직 화각) / (2 × N)
이동 반경 = min(운영 영역 짧은 변 / N, 측정 거리 × tan(각도 예산))
```

직사각형 변·모서리 방향을 따라 후보를 배치하며 반드시 360도·45도 간격으로 방문하지 않는다.
이후 새 장면에 맞춰 `AdaptiveCandidates`가 조준점을 갱신한다.
기준 위치는 첫 실제 관측에서 유지하고 순위는 실제 현재 자세에서 다시 계산한다.
반경이 기존 중복 위치 기준 10 mm보다 작거나 실측 깊이가 없으면 임의 값으로 키우지 않고 오류를 반환한다.

현재 구현은 작은 변위·방향 변화의 기하 휴리스틱이다. 자동 계산값은 현장에서 승인한 안전 이동 범위가 아니다.
`last_metadata`에 입력 시점·프레임 ID·원시각·실제 자세·산식·거리·각도·보정 출처와
`physical_path_validated=False`를 남긴다.

## 10 다음 후보 선택과 이동 검사

후보 점수는 `예상 정보 이득 - movement_weight × 이동 비용 - 가림 페널티`다.
예상 이득은 미확인 격자, 부족한 표면, 불명확한 상하 관계, 기존 시점과의 방향 차이로 계산한다.
새 점 개수나 성공 확률이 아니며 촬영 뒤 실제 정보 증가와 별도로 기록한다.

native 모드는 전체 후보 IK를 수행하지 않는다. 관절값이 없는 후보의 순위에서는 카메라 변위·회전의 대용 비용을 쓴다.
그 뒤 상위 후보만 원본 카메라 목표 관절 계산으로 준비한다. 도달 불가 후보는 다음 순위로 넘긴다.
실제 이동은 기존 시작 자세·IK/FK·관절 범위·동기 MoveJ·도착/중단 처리를 따른다.

기존/현재/시도한 시점과 위치 10 mm 미만이면서 회전 3도 미만이면 중복으로 제외한다.
한 자세에서 8프레임을 수집해도 한 시점이다. 파지/수납 상태에서 자동 관측 이동을 시작하지 않는다.

그리퍼 마스크는 실제 관측 개방 폭 `lab_entry.RG2_IDLE_OPENING / 10`을 사용해 투영한다.
현재 `mounting_verified:false`이므로 native 경로는 미검증 형상 예측을 순위 참고로 사용하고
추가 하드 차단 조건으로 모든 후보를 막지 않는다. certified 경로의 별도 검증 계약과 구분한다.
그리퍼를 분석에서 제외한 뒤쪽은 빈 공간이 아니라 미관측 상태다.
IK 해가 있다는 것만으로 swept path·손목 특이점·복귀·브래킷·케이블 여유까지 검증됐다고 표시하지 않는다.

## 11 자료형과 여러 시점 자료 처리

| 자료형 | 주요 보존 정보 |
|---|---|
| `Frame` | frame ID, 원촬영 시각/구간, 플랜지 자세, intrinsics, RGB, 깊이, 검출/마스크, 정지·가림·보간 정보 |
| `View` | observation ID, 후보 ID, Frame들, 실제 카메라 자세, Base 점군, 유효 깊이, Surface, 격자/관계, 출처 |
| `Surface` | 원래 프레임/물품, 관측 중심·점·법선·평면 오차·깊이 비율·경계·안정성 |
| `Scene` | 개별 View 이력과 별도의 통합 격자·물품 Track·상하 관계·증가량·미확인 상태 |
| `Track` | 종류+공간 일관성으로 연결한 관측 목록, 대표 Surface와 선택 이유, 모호성/면 충돌 |
| `Candidate`, `Current`, `Feasibility` | 목표/현재 카메라·관절·상태, 검사 범위와 시작/목표 연결 증거 |
| `Result`, `TrayResult` | 관측 종료 상태와 수납 완료·보류·실패 및 관측 이력 |

동일 물품 연결은 종류만 사용하지 않고 격자 교차와 관측 중심 거리 30 mm 범위를 함께 본다.
서로 다른 면의 점을 합쳐 하나의 평면으로 맞추거나 법선을 평균하지 않는다.
대표는 안정 윗면 중 깊이 비율 우선, 평면 RMS 오차 우선, 동률이면 원촬영 시각 우선으로 한 자료를 고른다.
같은 면 일관성은 기본 법선 5도·평면 거리 3 mm·영역 교차로 판단한다.
다른 면/관계 충돌은 이력에 남기고 임의 확정하지 않는다.

격자는 `observed`, 바닥이 확인된 `empty`, 깊이 누락·가림의 `unknown`을 구분한다.
작은 배경 구멍이나 일부 물품의 정밀 표면 부족을 전체 정상 물품 차단과 동일시하지 않는다.
현재 수납은 동일 종류 복수 물품을 완전히 지원하지 않는다. 다중 Track이 확인되면 임의 병합하지 않고 인계를 보류한다.
다른 시점의 미검출만으로 이동·제거·수납됐다고 기록하지 않는다.

## 12 기존 수납으로 전달하는 API와 자원 소유권

`ActiveEntryRuntime`은 phase, scene_change, evaluate_route, move_checked, frame_metadata,
intrinsics, flange_tcp, wait_rearrangement 등의 context 콜백과 출처를 받는다.
`active_session_factory()`가 호출부 teaching/보정과 이미 열린 자원으로 새 Session을 만든다.
새 모듈이 관측만 재사용한다면 이 주입 경계를 우선 검토한다.

수납까지 연결할 때 현재 `entry.run_storage(args, motion, vision, calibration, teaching, floors, record, dialog)`가
`run_entry_tray_active()`를 통해 완성된 `store_tray()`에 관측 공급자를 전달한다. 실제 함수는 keyword 인자 계약이다.
호출 전 별도 `tray_scan` 이동·`scan_items()`를 중복 실행하지 않는다.

`ActiveObservationProvider`는 여러 View를 단일 TrayObservation으로 합치지 않는다.
유효시간 내 원본 `_stable_grasp()` 성공 증거와 마스크/깊이가 대응하는 **한 시점의 원래 검출 객체**를 선택한다.
최신 시점에서 안 보이면 유효한 이전 시점도 확인하며, 오래된 원시각을 최신으로 바꾸지 않는다.
동일 입력/정책/방식/높이에 대한 overlap 분석은 재사용한다.
합성 자료의 실물 수납 인계는 기본 거부하며 `allow_offline_handoff`는 Mock 시험 전용이다.

외부 호출자가 만든 robot/vision/model은 호출자가 소유한다. `BorrowedBackend`와 vision 어댑터는 새 카메라를 만들거나 빌린 자원을 종료하지 않는다.
단독 runner는 자기 robot/vision을 한 번 생성하고 finally에서 각각 한 번 닫는다.
원본 잠금 안에서 다시 같은 잠금을 잡거나 카메라 pipeline·YOLO를 중복 생성하지 않는다.

수납 완료 기록 `record(label, kind, location)`은 외부 콜백이다.
단독 runner는 작은 JSON 시험 이벤트만 남긴다. 운영 `record_store()`·SQLite·근태 기록을 호출하지 않는다.
새 모듈에 DB를 붙이는 것은 별도 요구사항으로 취급해야 한다.

## 13 종료 조건과 기본값

아래는 `Policy`의 오프라인 개발 초기값이다. 현장 성공률을 입증한 수치가 아니다.
현재 시험 config는 `retain_overview_history:true`를 적용하고 나머지는 기본값을 따른다.

| 설정 | 기본값과 적용 범위 |
|---|---|
| `candidate_count` | 추가 후보 8개; 기준 제외 |
| `frames_per_view`, `min_fraction` | 시점당 8프레임, 최소 0.6 → 5/8 안정 기준 |
| `min_additional_views` | 서로 다른 추가 유효 시점 최소 2 |
| `max_visits` | 기준·실패 방문 포함 9회 |
| `retries_per_view` | 최초 촬영 외 재시도 1회 |
| `max_seconds`, `capture_timeout_s` | 전체 관측 90초, 시점 촬영 15초 |
| `max_age_s` | 기존 파지 입력 최대 15초; 증가 금지 |
| `grid_mm`, `floor_tolerance_mm` | 운영 영역 격자 10 mm, 바닥 판정 허용 3 mm |
| `min_stage_coverage` | 운영 격자 중 unknown이 아닌 영역 0.9 이상 |
| `stable_updates`, `small_gain_fraction` | 연속 2회 안정 갱신, 전체 격자 대비 정보 증가 0.02 이하 |
| `min_item_coverage` | 개별 대표 표면 깊이 비율 진단 0.8; 개요 완료와 개별 파지 승인은 별도 |
| `movement_weight`, `unknown_gripper_penalty` | 이동 비용 가중치 0.25, 가림 미검증 페널티 0.3 |

개요 목표 충족은 기준+추가 최소 시점, 운영 영역 확인도, 물품 존재 또는 실제 빈 영역 확인,
전체 장면 차단 사유 없음, 정보/관계 안정성을 함께 요구한다.
모든 물품의 최종 파지 표면이 완성됐다는 뜻은 아니며 개별 파지는 기존 기준으로 판단한다.
낮은 정보 증가만 지속되고 충분히 확인되지 않으면 부분 관측이다.

| `Stop` 값 | 의미 |
|---|---|
| `observation_goal_fulfilled` | 개요 관측 목표 충족 |
| `partial_information` | 미확인 정보 잔존·정보 정체 또는 방문 후보 소진 |
| `time_or_visit_limit` | 시간/방문 예산 상한 |
| `no_feasible_candidate` | 현재 자세에서 새 이동 가능 후보 없음 |
| `sensor_transform_observation_error` | 센서·변환·관측 오류 |
| `scene_changed` | 실제 변화 근거로 장면 무효화 |
| `user_interrupted` | 사용자 중단 |

후보 소진·시간 상한을 성공으로 바꾸지 않으며 조용히 단일 시점 수납으로 되돌리지 않는다.
CLI는 완료 0, 부분/오류 2, 사용자 중단 130을 사용한다.
실물 장비 예외는 기존 소유자의 정지 처리로 전달한다. 자동 복귀·그리퍼 해제·서랍 닫기를 임의 추가하지 않는다.
동기 컨트롤러 이동 도중 Python 예산이 명령을 강제 취소하는 구조는 아니다. 반환 후 후속 작업을 막는다.

## 14 최신성과 계산 시간 정책

native의 촬영 자세 대응은 원본 `scan_items()`의 촬영 전후 실제 flange 정지 판정을 재사용한다.
이동 중 RGB-D를 정지 자료로 쓰지 않는다. `exposure_sync_verified=False`는 SDK 노출 동기까지 검증하지 않았다는 뜻이다.
엄격 SDK 동기 방식은 선택적인 별도 모드로 남아 있다.

native의 15초 파지 유효시간은 원본과 같이 **배치 마지막 실제 측정 시각** 기준이다.
모든 원본 프레임 시각은 그대로 유지한다. 배치 첫 프레임에도 독립 15초 제한을 추가하지 않는다.
개요 이력 유지는 오래된 자료의 파지 허가가 아니다. 최신성/장면 상태를 파지 직전에 확인하는 코드가 남아 있다.
원촬영 자체가 만료되면 인계가 보류될 수 있으며 사용자 요청만으로 유효시간을 늘려 숨기지 않았다.

불필요한 추가 시간 검사와 중복 계산은 줄였지만 실제 촬영·모델 추론·controller RPC 시간은 장비 환경에 달려 있다.
실물 단계별 소요시간은 아직 측정하지 않았다. 로그의 `planning_seconds`, `ranking_seconds`,
`preparation_seconds`, `processing_seconds`, `capture_diagnostics`로 구분해서 측정해야 한다.
직전 482개 시험 약 56초는 시험 묶음 실행 시간이며 로봇 사이클 시간이 아니다.

## 15 발생한 문제와 적용한 대응

| 문제 | 원인과 현재 대응 | 새 모듈에서 지킬 점 |
|---|---|---|
| 전체가 보이는데 영역 검사로 중단 | 추가 모서리 투영 하드 검사를 제거하고 기존 관측 사용 | 새 물리 경계 검사를 일반 경로에 강제하지 않음 |
| 일반 물품까지 uncertain | 겹침 전용 표면/형상 조건의 전역 적용; 일반 경로 원본 유지 | 개요 품질·개별 파지·겹침 판단을 구분 |
| 하부 물품 때문에 상부 파지 차단 | 추가 그리퍼 점군 간섭 검사를 사용하지 않는 방향 | 이 제거를 서랍 벽/케이블까지 검증했다는 뜻으로 해석하지 않음 |
| 기울기는 맞는데 물체 위에서 닫힘 | 수납 실물 시험에서 파지 이동에만 +20 mm 보정 | TCP·깊이·놓기 높이 보정과 분리, 새 용도에 자동 복사 금지 |
| 실측 크기 비교로 정상 물품 차단 | 추가 표면 크기 허용 검사 대신 원본 A 방식 유지 | 실측 치수와 가려진 관측 면 크기를 동일시하지 않음 |
| 8프레임 시간 초과를 재배치 문제로 안내 | 당시 로그에서 추론이 지배적; 처리 오류·정지 탈락 구분 | 센서/추론 시간 초과를 사용자 배치 문제로 오안내하지 않음 |
| 물품마다 서랍을 닫고 다시 엶 | 기존 물품 단위 완결 호출; 같은 층 세션으로 보완 | 기존 서랍 세션 관리 재사용 |
| 과거 대화 객체 API와 최신 코드 충돌 | 옛 Dialog를 복사하지 않고 재배치 응답 콜백 사용 | context API/제한시간 계약을 실제 최신 코드와 대조 |
| 모든 후보 IK와 최종 촬영으로 지연 | 기하 순위 후 선택 후보만 IK, 저장된 원본 스캔/분석 재사용 | 측정된 병목 없이 조건을 임의 완화하지 않음 |
| 배치 첫 시각 때문에 기존보다 빨리 만료 | native 배치 시각 기준을 공통 freshness 함수로 통일 | 원촬영 시각 유지, 만료값 증가 금지 |
| 배경 깊이 구멍·미등록 잡음이 전체 차단 | 원본 처리 수준의 잡음 처리와 위치 근거로 이력 해소 | 실제 미등록 물체·unknown을 빈 공간으로 처리하지 않음 |
| 최신 한 시점 미검출로 기존 물품 소실 | 유효한 이전 원본 시점도 찾고 알려진 물품 이력 보존 | 미검출 ≠ 제거/수납 |
| 오래된 성공 결과가 오류를 가림 | 최근 Session 결과와 stop 상태를 명시 전달 | 실패 후 과거 성공으로 fallback 금지 |
| 부가 로그 오류가 원장비 오류를 가림 | 부가 IO 실패와 원예외 분리, 깊은 Scene 복사 제거 | DB 콜백 실패와 부가 로그 실패도 구분 |
| 드라이버 준비 중 즉시 실패 | 기존 실행 중 드라이버 준비 대기 추가 | 자동 컨테이너 교체/재시작 금지 |
| 초기 TCP가 grip이 아니면 접속 선차단 | 읽기 성공 후 원본 open_robot의 선택·검증으로 연결 | 사전 점검에서 TCP를 쓰지 않음 |
| 원본 LabVision에 없는 load_card 인자 | 단독 runner에서 기존 TrayVision 사용 | 실제 생성자 서명과 자원 소유권 확인 |
| 수납 기록 event 인자 이름 충돌 | 첫 인자 event_type으로 분리 | 정상 수납 뒤 로그 때문에 실패하지 않도록 회귀 시험 유지 |

사용자가 제공한 과거 A 방식의 캔디 캔→립밤 수납 실물 성공은 기존 모듈에 대한 기록이다.
자동 후보와 현재 단독 runner까지 포함한 실물 통합 성공으로 확대해 보고하지 않는다.

## 16 현재 남은 미검증과 지원 범위

- 실제 카메라·로봇·RG2·서랍을 연결한 현재 자동 관측→수납 전체 시험.
- 계산된 추가 자세의 실물 가시성, 장착물·케이블·자기 간섭, 중간 경로·복귀 여유.
- 그리퍼 투영 형상 정확도와 관심 물품 가림 감소 효과.
- hand-eye와 실제 grip 축/TCP·깊이 정합, teaching 평면과 실물 상판의 높이 관계.
- 실물 250×250 mm 스테이지 Base 경계. 이것이 없다는 이유로 운영 좌표까지 미설정으로 만들지 않음.
- 밝은 햇빛·반사에서 깊이/추론 안정성. 반사를 모든 실패의 확정 원인으로 취급하지 않음.
- 보이지 않는 물품 재배치 감지는 완전하지 않다. callback/높이·영역 변화 근거 없이 사람의 모든 이동을 감지한다고 주장하지 않음.
- 동일 종류 여러 물품, 옆면으로 세운 물품, 가려진 실제 중심 복원, 완전한 3D 복원은 지원 완료 범위가 아님.
- 원본 파지 완료 메시지만으로 실제 들림을 보장하지 않음. 단독 시험 로그도 실제 파지 센서 검증과 구분함.

## 17 검증 증거와 재현

직전 코드 변경 후 오프라인 482개 통과: 관측·트레이 436, 최신 공통 연결 Mock 31, 중단 처리 15.
실패·오류·건너뜀 0, 고정 Git 기준 원본 검사와 시험 중 소스 변경 0 확인.
원기록은 `/tmp/lockerbot-full-conflict-swxs4k59/module-only-final-confirmed/`에 있으며
`run.json` 사본은 이 폴더 `verification.json`에 보존한다. 이 문서 작성 작업에서 시험을 다시 실행한 것은 아니다.

서브 에이전트 교차 검토에서 수동 후보 값 null인 현재 설정으로 합성 기준+추가 2시점 완료와
깊이 전부 누락 시 첫 촬영 후 이동 0회·명시적 오류를 확인했다. 독립 다중 모델 평가를 했다는 의미는 아니다.
제공 Python의 실제 import/ABI 검사도 통과했으며 카메라·로봇·모델·DB·네트워크 초기화는 차단했다.
별도의 실제 물품 가중치 로드와 검은 합성 CPU 영상 추론도 통과했다. 인식 정확도·실물 처리 시간 시험은 아니다.

새 모듈 변경 후 우선 확인할 관련 시험은 `test_lab_stage_automatic.py`, `test_lab_stage_module_auto_flow.py`,
`test_lab_stage_module_runner.py`, `test_lab_stage_module_launcher.py`, `test_lab_stage_module_preflight.py`,
`test_lab_stage_handoff.py`, `test_lab_stage_native_efficiency.py`, `test_lab_stage_failure_regressions.py`다.
직전 전체 보호 runner는 `/tmp/lockerbot-full-conflict-swxs4k59/run_resolution_verification.py`에 있다.
`/tmp` 자료는 삭제될 수 있으므로 이 경로가 다른 장비에서도 존재한다고 가정하지 않는다.

무장비 점검은 다음 명령이다.

```bash
bash scripts/run_lockerbot_stage_test.sh --check --json
bash scripts/run_lockerbot_stage_test.sh --import-check --json
```

`--check`의 `runtime_pending` 두 항목은 후보/조준 범위를 첫 실제 RGB-D 뒤 계산한다는 뜻이다.
`blocked: []`와 구분한다. `--help`·기본 실행·import는 장비 초기화나 준비 동작을 발생시키면 안 된다.

## 18 사용자가 현장에서 실행할 명령과 로그

아래 명령은 **실제 이동·그리퍼·서랍 동작**을 한다. 문서 확인이나 개발 시험 목적으로 실행하지 않는다.

```bash
cd "/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_main"
bash scripts/run_lockerbot_stage_test.sh --execute
```

수동 8개 자세 입력이나 전체 얼굴·카드 업무 실행은 필요하지 않다.
현장 추가 설정은 `--config`, `LOCKERBOT_STAGE_TEST_CONFIG`, `LOCKERBOT_STAGE_CONFIG`,
`config/local/stage-observation-test.json`, 번들 시험 설정 순으로 선택된다.
teaching·보정·poses·서랍 바닥·가중치·파지 방식은 해당 CLI 옵션으로 재정의할 수 있다.

단독 요약/수납 시험 이벤트는 `runs/stage-module-test/session-*/`에 있다.
Session 관측 이벤트는 설정의 `observation_logging.directory`와 EventWriter 하위 세션 폴더도 확인한다.
`summary.json`에는 완료·보류·실패 또는 `failed_phase`, `error_type`, 원인과 시험 수납 이벤트가 기록된다.
실패 단계는 물품 모델/카메라, controller/grip, runtime, 초기 준비, 모델 teaching, 능동 관측/수납으로 구분한다.
이벤트에는 후보 산출 근거·예상 이득·실제 증가·시점/프레임·후보 준비/계산 시간이 남는다.
기본 이벤트 기록은 원 RGB-D 전체를 자동 영구 저장하는 기능과 다르다. 메모리의 원자료/재생 저장 API와 구분한다.

## 19 충돌 해결 상태와 다시 통합할 때의 주의

직전 작업은 확보한 Git `166c26b` 완성본의 동작을 우선하며 관측 어댑터·호출 계약을 맞췄다.
현재 482개 회귀 시험과 고정 원본 검사는 그 작업 트리 기준으로 통과했다.
이는 실제 브랜치를 merge/commit/push했다는 뜻이나 미래 원격에도 충돌이 없다는 뜻이 아니다.

과거 분리 통합 패치 `active-observation-on-166c.patch`는 현재 자동 후보/모듈 단독 실행기 추가 이전 산출물이다.
그 패치를 현재 완성 패키지라고 전달하면 신규 변경이 누락된다. 현재 `files.json`과 실제 작업 트리를 기준으로 전달한다.
별도 사용자 작업 `lab_drawer_overlap_*`를 능동 스테이지 모듈 변경으로 묶어 덮어쓰지 않는다.

과거 보존 자료는 프로젝트 상위 `lockerbot_backups/active-repair-20261206-m7olbqxt`에 있다.
백업 또는 해시 목록이 원본 코드 전체의 재설치/배포를 대신하지는 않는다.

## 20 새 모듈에서 이어서 할 일

1. [다음 작업 지침](NEXT_AGENT_PROMPT.md)과 실제 소스를 읽고 Git 상태·파일 해시를 대조한다.
2. 새 모듈의 목적, 관측만 재사용할지 수납까지 포함할지, 기존 동작을 바꿀 범위를 정한다.
   새 목적은 아직 정해지지 않았으므로 기존 수납을 반환 로직으로 확대하지 않는다.
3. 별도 파일/하위 폴더에서 시작하고 기존 teaching·runtime·BorrowedBackend·관측 공급자 계약을 재사용한다.
4. 카메라/TCP 변환, 중복 시점, 가림, 원시각·장면 변화, 면 분리, 종료/실패 전파를 관련 오프라인 시험으로 확인한다.
5. 실물 연결·이동·그리퍼·서랍·DB 실행은 별도 승인 범위를 확인한다. 현재 개발 전달 요청은 실물 구동 지시가 아니다.

연구 참고 맥락은 불확실성 기반 다음 시점 선택·정보와 이동 비용 균형·반복 관측·부분 관측 한계다.
전체 스테이지 평가와 이 코드의 임계값/산식은 프로젝트 적용 설계이며 논문에서 그대로 검증된 장비 구성이나 수치가 아니다.
참고 URL: https://arxiv.org/abs/1809.08564,
https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2021.696587/full,
https://arxiv.org/abs/2207.10543, https://arxiv.org/abs/1706.09911.
새 파지 신경망·GG-CNN·법선 접촉면 파지로 기존 완성 파지를 교체할 근거로 사용하지 않는다.
