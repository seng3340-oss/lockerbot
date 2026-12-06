# 최신 완성본과 능동 관측 main 연결

후속 추가한 기본 현장 runtime·단일 실행기·실제 import/모델 점검과 아직 필요한 현장 설정은
[케이블 연결 전 준비 안내](stage_observation_runbook.md)를 우선 참고한다.

기준은 원격 main `166c26b6313c958541a0696f897e37aecd90a8d7`이다.
최신 전체 코드의 변경 129개 경로를 현재 작업 트리에 반영했고 브랜치/HEAD/커밋은 변경하지 않았다.
기존 사용자 수정과 추가 파일은 프로젝트 밖 `../lockerbot_backups/active-main-20261206-wohknndb/`에
원본·해시 명세·Git diff와 함께 백업했다. 관련 없는 서랍 반환 모듈 작업은 수정하지 않는다.

## 해결 범위

- 충돌한 native Python 세 파일은 최신 구현을 기준으로 삼았다. 문서는 최신 운영 안내와 관측 문서를 연결한다.
- 과거 `d4dada` 전체 바이트를 요구하던 시험은 고정된 최신 커밋/트리/blob/해시 명세로 대체한다.
  동적으로 현재 HEAD를 정답으로 삼거나 불일치를 skip하지 않는다.
- main에서 명시적으로 선택한 출근/복귀 **수납**의 관측 블록을 능동 관측 API로 교체한다.
  파지 계산·실험 방식·+20 mm 실행 보정·속도·힘·서랍 배치·기록 콜백은 기존 것을 사용한다.
- 원래 카메라·모델·로봇을 빌려 사용한다. 새 관측 모듈이 이 자원을 중복 생성하거나 닫지 않는다.

## 실행 흐름

```text
장비 준비 전 설정/runtime 사전 검사
  → 기존 얼굴·출입증·배치 확인
  → 명시 선택한 수납 경로에서 run_storage 한 번 호출
      → 실제 호출 teaching으로 기준 관측
      → 장면 갱신 → 후보 재평가 → 정지 추가 촬영 반복
      → 새 정지 프레임으로 파지 전 재확인
      → 기존 겹침 판단·파지·수납 본체
  → 실패/보류 목록과 중단 상태 전달
  → 정상 종료 또는 기존 정지 처리 후 자동 복구 차단
```

능동 관측 앞에 기존 `taught('tray_scan')`/`scan_with_retries()`를 추가 실행하지 않는다.
원래 수납 본체가 쓰는 파지 접근용 경유 동작은 유지한다. 일반 경로는 기존 스캔·수납을 사용한다.
지원하는 능동 연결은 현재 `--drawer-plan` 계획 수납이다. 고정 슬롯 경로로 조용히 대체하지 않는다.

## 결과와 오류

`TrayResult`는 기존 물품 결과에 `stop_status`, `auto_recovery_allowed`를 추가한다.
`item_failures()`로 최신 main의 실패 목록에 전달한다. 수납 결과를 보고 성공 DB 기록을 재생성하지 않는다.
물품별 성공은 기존 `record_store` 콜백이 한 번만 기록하며, 사용자별 물품 ID와 근태 정책을 유지한다.
`observation_result`/`observation_history`와 `motion.tray_observation_result`/
`tray_observation_history`/`tray_observation_sessions`에서 원 관측 자료에 접근할 수 있다.
동일 객체를 참조하며 여러 시점 점군을 단일 파지 평면으로 합치거나 원 촬영 시각을 갱신하지 않는다.

| 상황 | 처리 |
|---|---|
| 관측/수납 정상 완료 | 기존 종료 처리 |
| 오류 없는 공간 부족·부분 수납 | 실패/보류 안내와 기존 종료 정책 |
| 관측 상한·후보 부족·장면 변경·사용자 중단 | 원인 보존, 단일 시점 수납으로 전환하지 않고 자동 복구 차단 |
| 파지 중이거나 실행 오류 | 원예외/파지 상태 보존, 기존 정지 처리 유지, 추가 개방·닫기·자동 복귀 차단 |

이 제한은 새 능동 경로에만 적용한다. 기본 경로의 복구를 전체 비활성화하지 않는다.
차단 상태에서는 main 바깥 루프도 다음 사이클의 준비/그리퍼 개방을 시작하지 않는다.
원 촬영 시각과 기존 15초 유효시간은 유지한다. 정지 프레임과 노출/자세 대응 증거도 요구한다.
중단 원인/이유는 콘솔·UI에 표시하고 원 결과를 반환한다. CLI에서 불완전 결과는 종료 코드 2,
사용자 중단은 130이며 기본 경로의 정상 반환은 0이다.

## 설정과 runtime 주입

선택 옵션은 `--active-stage-observation`, `--stage-observation-config PATH`,
`--stage-observation-runtime MODULE:FACTORY`이다. 프로그램에서는 `ActiveEntryRuntime` 객체도 주입할 수 있다.
`scripts/lab_stage_observation/entry.py`가 공개 연결 API이다.
`--tray-grasp-method center_normal|reflection`은 사용자가 선택한 실험 방식을 그대로 전달한다.
기본값은 기존 A 방식 `center_normal`이며 관측 결과에 따라 자동 변경하지 않는다.

runtime factory는 장비 생성 전에 설정을 받고, 이미 열린 객체를 나중에 context로 받는 콜백을 제공한다.
필수 자료는 실제 카메라 내부 파라미터, 전체 플랜지–TCP 변환, 보정 출처, 소유자의 상태/장면 변경,
중간 구간·장착물·탈출까지 포함한 경로 검사, 검사한 경로의 이동, 노출 시각/자세 대응,
기존 대화의 제한시간 있는 재배치 응답이다. 콜백이 존재한다는 이유만으로 현장 검증을 통과시키지 않는다.
`Feasibility`와 프레임 대응은 기존 Session/Backend에서도 검증한다.

runtime 콜백의 정확한 인자는 다음과 같다. `context`에는 실제 `vision`, `robot`, `calibration`,
`teaching`, 선택 정책/방식과 원 소유자의 `motion`, `dialog`가 들어간다.

| 콜백 | 서명 |
|---|---|
| 소유자 상태 | `phase(context)` |
| 확인된 장면 변경 | `scene_change(context)` |
| 경로 평가 | `evaluate_route(candidate, current, now, *, context)` |
| 검사된 이동 | `move_checked(candidate, evidence, deadline, *, context)` |
| 노출·자세 대응 | `frame_metadata(frame, *, context)` |
| 실제 내부 파라미터 | `intrinsics(context)` |
| 전체 플랜지–TCP 변환 | `flange_tcp(context)` |
| 기존 대화 재배치 응답 | `wait_rearrangement(reason, *, timeout, dialog)` |

기존 `active_session_factory`는 실제 TCP/카메라 변환과 IK/FK 준비를 재사용한다.
runtime callback은 새 카메라/로봇을 생성하지 않는다. 파지 중/실행 오류 상태는
콜백이 observing을 반환하더라도 관측 이동 상태로 허용하지 않는다.

저장소의 기본 `config/lab/stage-observation.json`에는 현장 관측 각도·이동량·적응 한계가 null이다.
**현재 이 파일은 실물 실행용 완성 설정이 아니다.** 기본 runtime 콜백 구현은 추가했으며,
관측 경로/장착물의 현장 검증 자료와 실제 SDK 지원 확인이 필요하다.
이를 가짜 값이나 무조건 통과하는 검사로 채우지 않으며, 미설정이면 카메라/로봇 준비 전에 거부한다.
기존 teaching/보정/모델 좌표는 재사용하고, 340×250 mm 운영 영역을 250×250 mm 실측 경계로 바꾸지 않는다.

장비 없이 확인하는 명령(프로젝트 루트):

```bash
export LOCKERBOT_LAB_PYTHON="/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_checkout/runtime/app/.venv/bin/python"
"$LOCKERBOT_LAB_PYTHON" scripts/lab_entry.py --help
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --check-config --model-layout
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --demo objects --model-layout
PYTHONDONTWRITEBYTECODE=1 "$LOCKERBOT_LAB_PYTHON" -m unittest discover -s return_selection_dev/tests -p 'test_lab_stage_*.py'
PYTHONDONTWRITEBYTECODE=1 "$LOCKERBOT_LAB_PYTHON" -m unittest discover -s return_selection_dev/tests -p 'test_lab_tray_stop_status.py'
PYTHONDONTWRITEBYTECODE=1 "$LOCKERBOT_LAB_PYTHON" -m unittest discover -s return_selection_dev/tests -p 'test_lab_tray_native_baseline.py'
```

현장 runtime을 준비한 뒤 선택하는 **실물용 명령 형식**(이번에 실행하지 않음):

```text
bash scripts/run_lockerbot_lab.sh --execute --model-layout --drawer-io controller \
  --drawer-plan --typed-input --no-voice --no-wall-push \
  --active-stage-observation --stage-observation-config <현장_설정.json> \
  --stage-observation-runtime <현장_runtime_모듈>:<factory>
```

예전 `--tray-overlap` 옵션을 최신 main의 지원 옵션으로 안내하지 않는다.

## 최종 오프라인 확인 — 2026-12-06

서브 에이전트 3개가 main 연결, 상태/중단 계약, 원본 검증을 분담했고 총괄과 교차 확인했다.
독립적인 모델 3종 평가를 의미하지 않는다. 최종 소스가 고정된 상태에서 장비/DB 생성 금지
guard를 켜고 다음 시험을 실행했다.

| 범위 | 통과 | 실패/오류/건너뜀 |
|---|---:|---|
| 기존 관측·트레이 240개 + main 연결 13개 | 253 | 0/0/0 |
| 최신 공통 대화/기록 등 Mock 및 고정 원본 검증 | 31 | 0/0/0 |
| 중단 원인·재관측·원관측 참조 보존 | 15 | 0/0/0 |
| 합계 | **299** | **0/0/0** |

최종 실행은 약 78.4초였고, 실행 전후 대상 소스/시험/명세 57파일의 SHA256 변경은 없었다.
기존에 실패한 구형 원본 비교 검사도 고정 최신 원본 명세로 승격하여 통과했다.
고정 명세의 기대값은 별도 원격 Git 객체에서 재추출하여 대조했다.
추가 시험은 바이트 변조/옛 명세 거부, Git 메타데이터 없는 사본에서의 검증도 확인한다.

main 경로 교체·기본 경로 유지·중복 스캔 없음·성공 기록 중복 없음·오류 후 복귀 차단·필수 정지·원예외
객체 보존·CLI 종료 코드·직접 스크립트와 어댑터의 본체/DIALOG 공유·명시 A/B 전달을 확인했다.
재관측은 해당 반복에서 승인한 파지 전 `TrayPlanExpired` 동일 객체만 정리하며, 실제 runtime/factory/
Session/Backend를 합성 자료와 Mock으로 묶어 재개를 확인했다. 다른 실행 오류와 파지 상태는 해제하지 않는다.

최신 원격 전체 13,357파일 중 의도적으로 달라진 기존 파일은 main과 실행 안내서 두 개다.
`LabMotion` 클래스 전체 AST는 최신 원본과 같고, 기존 겹침/파지/+20 mm 어댑터와 teaching/보정/
미설정 stage 설정은 수정 전 백업과 같다. 프로젝트 Python 322파일의 문법 오류는 없다.
최신 model 설정과 서랍 작업영역 설정도 그대로 유지했다.

결과 로그와 명세는 `/tmp/lockerbot-full-conflict-swxs4k59/resolution-final/`에 있다.
복구 백업의 `latest-main-to-active.patch`는 최신 main에 대한 독립 관측 연결 패치이며,
별도 원격 사본에서 `git apply --check`를 통과했다. 원본 Git 인덱스/브랜치/HEAD를 변경하거나
merge/commit/push하지 않았다. 현재 작업 트리에 소스 변경을 저장한 상태다.
범위 밖 서랍 반환 파일들의 별도 변경도 감지했다. 이 파일들은 본 작업에서 수정/복원하지 않았으며,
최종 299개 시험의 코드 변경·통과 범위에 포함하지 않는다.

**실제 센서·로봇·그리퍼·서랍·운영 DB는 실행하지 않았다.** 이 결과는 합성/Mock 오프라인 검증이며,
실물 관측 품질·노출 동기화·중간 이동 경로·파지 성공 검증은 남아 있다.
