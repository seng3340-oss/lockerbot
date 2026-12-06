# 능동 다시점 관측으로 기존 관측 과정 교체

최신 본체 `166c26b`에 맞춘 2026-12-06 보완과 최종 시험 결과는
[최신 수납 연결 계약](stage_observation_latest_contract.md)을 우선 참고한다.

아래는 선택적 API의 동작 설명이다. 2026-12-06 후속 승인으로 최신 main에 명시 선택 경로를 추가했다.
설정/runtime 주입과 바깥 복구 경계는 [main 연결 안내](stage_observation_main.md)를 참고한다.
실물 관측 자세·경로·센서 검증은 아직 수행하지 않았다.

사용자 확인 범위: **관측 과정 교체, 완성된 파지·수납 유지**.
코드 연결과 오프라인 시험을 수행했다. 실제 로봇·RG2·서랍·운영 DB는 실행하지 않았다.
기존 실행 명령의 기본 동작을 자동 변경하지 않고 명시적 교체 API를 추가했다.

## 연결된 흐름

```text
run_entry_tray_active() 또는 run_entry_tray(observation_provider=...)
  → 기존 store_tray()
  → 능동 관측 공급자
      → teaching의 스테이지 기준 관측
      → 전체 운영 영역/물품/가림 상태 갱신
      → 8개 후보의 조준 자세 갱신 + 현재 자세에서 재평가
      → 선택·정지 촬영 반복
      → 충분한 다시점 정보 확인
      → 현재 관측 자세에서 새 정지 프레임으로 파지 전 확인
      → 같은 프레임의 원본 파지용 검출 객체 + 기존 observe_tray 계산 재사용
  → 기존 analyze_overlap() / make_grasp_plan()
  → 기존 파지·상승·정렬·서랍 수납·기록
```

관측 훅이 있으면 `store_tray.observe()`의 기존 관측용 `taught('tray_scan')`과
`vision.observe_tray()`를 추가 실행하지 않는다. 관측 공급자가 이동·촬영·관측 종료를 소유한다.
원래 수납 본체가 수행하는 파지 접근용 `tray_scan` 경유 동작은 그대로 유지한다.
모든 `tray_scan` 동작을 제거한 것은 아니다.

관측 공급자가 없으면 기존 동작을 유지한다. `method` 기본값도 기존 `center_normal`이며
`reflection`을 명시한 호출은 그대로 전달한다. 방식 자동 변경 없음.

## 후보가 관측 도중 갱신되는 방식

`AdaptiveCandidates`는 운영자가 정한 스테이지 중심 기준 seed 위치 8개를 유지한다.
물품을 찾기 전에도 미확인 운영 격자로 조준점을 정할 수 있다.
새 관측 후 미확인 영역, 현재 관측된 물품 표면, 불명확한 관계로 가중치를 갱신하고
각 후보의 카메라 방향/조준점을 다시 계산한다. 따라서 같은 고정 자세의 순위만 갱신하지 않는다.

물품이 없거나 아직 인식되지 않아도 초기 스캔을 진행한다.
지정 경로 기준점은 `teaching['tray_pick_axis']['tcp'][:3]` 그대로 유지하며,
조준점이 달라져도 운영 영역이나 기준점을 덮어쓰지 않는다.
후보 위치를 임의로 물품 더미 중심으로 이동시키지 않는다.

적응형 변경의 한계는 `adaptive.max_aim_shift_mm`(기준점 대비 조준 이동 mm),
`adaptive.max_rotation_deg`(seed 대비 회전 도),
`adaptive.min_stage_fov_fraction`(전체 운영 격자의 영상 내 투영 비율)이다.
이동/각도 한계의 실물 기본값은 제공하지 않는다. 설정 파일의 null을 자동으로 시험값으로 대체하지 않는다.
구도가 부족하면 기존 스테이지 후보를 보존한다. 실제 광축 교점을 저장하므로 회전 제한 때문에
요청점에 도달하지 못했는데도 정확히 조준했다고 표시하지 않는다.

자세가 바뀌면 이전 IK 관절과 경유점을 무효화하고 새로 준비한다.
`factory.prepare_existing_ik()`는 기존 `camera_target_joints()`의 IK/FK를 재사용한다.
이것은 관절 해 준비이며 중간 경로/탈출/장착물 안전 판정을 대신하지 않는다.
다음 후보 순위와 이동 직전에는 여전히 전체 경로 검사 증거가 필요하다.

## 여러 시점과 기존 단일 시점 입력의 경계

다시점 자료는 `Result.scene`에 따로 남는다. 이를 하나의 `TrayObservation`에 합치지 않는다.

관측 목표 충족 뒤 현재 자세에서 **파지 전 확인용 새 8프레임**을 수집한다.
이 확인은 새 자료를 얻는 명시적인 단계이며 시점 수를 늘리는 추가 이동은 하지 않는다.
예를 들어 기준+추가 2시점이면 관측용 24프레임과 확인용 8프레임, 총 32프레임이다.
실패·추가 관측이 있으면 더 늘 수 있다.

`capture_shared(..., scan_record=...)`는 기존 `LabVision.scan_items()`가 반환한
원래 `ItemDetection` 리스트/객체와 그 호출의 프레임을 함께 보존한다.
`SingleViewCapture`가 둘의 대응을 유지한다.
`legacy_observation()`은 같은 프레임과 같은 검출 반환 객체를 원래
`TrayVision.observe_tray()` 계산에 공급한다. 이 단계의 카메라 읽기·추론·로봇 조회는 0회다.
기존 대표점, 폭, 닫힘 방향, 법선·형상·겹침 계산을 새로 재설계하지 않는다.
원본 스캔 오류도 보존한다.

파지 입력에는 원래 촬영 시각을 사용한다. 인계 계산 뒤와 실제 기존 수납 함수 호출 직전에
`validate_for_execution()`이 관측 나이, 확인된 장면 변화, 현재 자세/상태를 확인한다.
전체 관측 시간 제한과 기존 파지 유효시간도 늘리지 않는다.
접근 중의 실행·정지 처리는 기존 수납 모듈이 계속 소유한다.

현재 연결의 한계: 기존 수납 API는 종류당 하나/단일 시점 입력이다.
전체 개요 스캔 뒤 기존 정상/겹침 분석이 허용한 현재 후보를 인계하며,
알려진 물품이 모두 마지막 사진에 함께 보여야 한다는 조건은 제거했다.
가려진 물품은 별도 인계 메타데이터의 known/unobserved/deferred 목록에 남긴다.
소비자는 이 목록과 재관측 요구를 처리한다. main의 명시 선택 경로도 이 계약을 사용한다.
같은 종류 여러 인스턴스도 합치지 않고 보류한다.
파지 마스크에 그리퍼/보간 픽셀이 섞이면 원본 입력을 임의로 고쳐 넘기는 대신 보류한다.

## 종료·실패·자원 소유권

- `FULFILLED`인 다시점 결과만 파지 전 확인으로 넘어간다.
- 부분 관측, 시간/횟수 상한, 후보 없음, 장면 변화는 `ObservationStopped`로 기존 흐름에 전달한다.
- 기존 `TrayResult.complete=False`와 원인 코드가 포함된 `reason`으로 반환한다.
  알려진 미수납 종류도 `deferred`에 남긴다.
- 이 중단 경로는 단일 시점 fallback, 재배치 요청, `park`, 자동 서랍 닫기, 파지, 기록을 추가하지 않는다.
  이전 사이클이 서랍을 열어 둔 경우에도 이 경로가 자동으로 닫지 않는다. 원래 소유자가 후속 처리한다.
- 장비 오류와 사용자 중단은 원래 소유자에게 전달한다. 자동 복귀/그리퍼 해제 없음.
- 파지 상태에서는 공급자를 호출하지 않는다.
- 수납 한 사이클 뒤 다음 관측에는 새 `Session`을 사용한다. 이전 장면의 시각/물품 이력을 재사용하지 않는다.
- 카메라/모델/로봇/DB를 새로 생성하거나 빌린 객체를 닫지 않는다.
- 합성/재생 결과는 기본적으로 실제 수납에 인계하지 않는다.
  `allow_offline_handoff=True`는 Mock 시험 전용이다.

## 사용할 API

기존 호출을 유지하면서 관측만 지정할 수 있다.

```python
from lab_tray_integration import run_entry_tray
from lab_stage_observation.handoff import ActiveObservationProvider

observer = ActiveObservationProvider(
    session_factory,                   # context를 받아 새 Session 반환
    allow_observation_motion=False,    # 기본값: 실물 이동 미허용
    trace=trace,
)
result = run_entry_tray(
    motion=motion, vision=vision, calibration=calibration, teaching=teaching,
    floors=floors, level_order=level_order, correction=contact_z,
    record=record, wait_rearrangement=wait_rearrangement,
    observation_provider=observer,
    method=selected_method,            # 현재 선택을 그대로 전달
)
# observer.last_result: 다시점 관측 결과
# observer.last_stop: 인계 중단 원인
# observer.handoffs: 단일 시점 출처와 다시점 결과의 연결 기록
```

또는 명시적 교체 진입점을 사용한다. 이 함수는 위 공급자를 내부에서 만든다.

```python
from lab_tray_integration import run_entry_tray_active

result = run_entry_tray_active(
    session_factory=session_factory,
    allow_observation_motion=False,
    motion=motion, vision=vision, calibration=calibration, teaching=teaching,
    floors=floors, level_order=level_order, correction=contact_z,
    record=record, wait_rearrangement=wait_rearrangement,
    method=selected_method,
)
```

구체적인 factory는 다음 함수로 만들 수 있다.

```python
from lab_stage_observation.factory import active_session_factory
from lab_stage_observation.borrowed import BorrowedBackend

# config: stage-observation.json의 후보/적응 한계를 현장 설정한 사본
# intrinsics: 현재 컬러 정렬 영상의 width/height/fx/fy/cx/cy
# flange_tcp: 현재 grip의 실제 전체 4×4 변환. 250 mm를 다시 더하지 않음.

def backend_factory(context, policy):
    return BorrowedBackend(
        context['vision'], context['robot'], context['calibration'], policy,
        phase=current_phase, scene_change=confirmed_scene_change,
        evaluate_route=check_full_observation_route,
        move_checked=move_checked_observation_route,
        gripper_mask=validated_gripper_mask, gripper_source=mask_source,
        frame_metadata=verified_exposure_metadata,
    )

session_factory = active_session_factory(
    config, backend_factory=backend_factory,
    intrinsics=intrinsics, flange_tcp=flange_tcp,
    calibration_source=calibration_source, teaching_source=teaching_source,
)
```

`frame_metadata`는 검증된 센서 노출 시각 대응을 전달하는 선택적 콜백이다.
없으면 기존 어댑터는 노출 동기화 미검증을 유지하므로 현장 완료/인계를 허용하지 않는다.
콜백은 RGB-D·검출·내부 파라미터·플랜지 자세를 바꿀 수 없다.
메타데이터의 출처 문자열만 입력했다고 실제 센서 검증이 수행되는 것은 아니다.

위 코드는 연결 예이며 이번에 실행하지 않았다. 실제 이동을 허용하려면 별도 현장 승인과
검증된 전체 경로 콜백/관측 설정/시각 대응이 필요하다.
기존 `lab_entry.py`의 기본 실물 명령은 자동으로 능동 관측으로 바뀌지 않았다.

## 오프라인 확인 명령

`lockerbot_main`에서 사용자가 알려준 Python을 사용한다.

```bash
export LOCKERBOT_LAB_PYTHON="/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_checkout/runtime/app/.venv/bin/python"
export PYTHONDONTWRITEBYTECODE=1

"$LOCKERBOT_LAB_PYTHON" -m unittest discover -s return_selection_dev/tests -p test_lab_stage_handoff.py -v
"$LOCKERBOT_LAB_PYTHON" -m unittest discover -s return_selection_dev/tests -p test_lab_stage_observation.py -v
"$LOCKERBOT_LAB_PYTHON" scripts/lab_stage_scan.py --check-config --model-layout
```

수납 연결 시험도 모든 로봇·그리퍼·서랍·기록 입출력이 Mock이다.
겹침 상부 파지→하부 수납의 원래 실행 위치/상승/정렬, 선택 방식,
원 검출 객체, 관측 실패 차단, 신선도, 적응형 갱신을 확인한다.
실제 운영 DB를 시험용으로 실행하지 않는다.

## 변경 범위와 복원 자료

기존 완성본 중 `scripts/lab_tray_flow.py`, `scripts/lab_tray_integration.py`에
선택적 관측 훅과 교체 API만 추가했다. 파지/운반/서랍/기록 본체는 수정하지 않았다.

추가: `lab_stage_observation/adaptive.py`, `factory.py`, `handoff.py`,
`return_selection_dev/tests/test_lab_stage_handoff.py`, 이 설명서.
수정: 독립 관측의 `session.py`, `perception.py`, `borrowed.py`, 설정과 기존 설명서.

교체 전 파일의 사본과 SHA-256 목록:
`/tmp/lockerbot-observation-integration-before-dr1al4bh/manifest.json`.
사용자 변경을 삭제/원격 교체하지 않았고 Git 브랜치 변경/커밋/Push도 하지 않았다.

## 이번 연결의 시험 결과

사용자가 알려준 Python 3.12.3 환경에서 관측 교체 시험 20개와 기존 독립 관측 시험 36개가 통과했다.
관련 기존 수납 모의 시험 84개도 통과했다. 총 140개이며 실제 센서·로봇·운영 DB 시험은 아니다.
기본/도움말과 모델 설정 확인 경로도 장비 없이 확인했다.
설정 출력 인자를 추가하던 중 발견한 괄호 오류는 수정했으며, 최종 56개 관측·연결 시험과 설정 확인을 다시 통과했다.
