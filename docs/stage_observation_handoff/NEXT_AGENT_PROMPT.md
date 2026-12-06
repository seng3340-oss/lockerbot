# LockerBot 새 모듈 작업 시작 지침

아래 내용을 새 개발 대화에 전달하세요. 새 모듈의 구체적인 목적은 별도로 덧붙여 주세요.

```text
LockerBot의 현재 능동 다시점 관측 모듈을 기반으로 새 모듈을 개발하려고 합니다.
먼저 프로젝트의 docs/stage_observation_handoff/README.md 전체와 files.json,
git-status.txt, verification.json을 읽고 실제 파일·Git 상태를 확인하세요.
새 모듈의 구체적인 목적과 변경 범위는 이어지는 사용자 지시를 기준으로 정하세요.

작업 소스:
/home/rokey/Documents/ChatGPT/ROKEY 협동로봇 2 2/lockerbot_main

중요한 현재 상태:
- 완성된 일반/겹침 물품 파지·서랍 수납을 재사용하고 관측 앞단을 능동 다시점으로 확장한 코드입니다.
- 로컬 HEAD는 73ec3d87a7aff236ac61c671e97ab3f3956fb183이고 비교한 Git 완성본은
  166c26b6313c958541a0696f897e37aecd90a8d7입니다. 작업 트리에는 이후 코드와 미추적 모듈이 있습니다.
- 현재 최신 원격과 같다고 가정하거나 HEAD 파일로 작업 트리를 덮어쓰지 마세요.
- 미커밋/미추적 파일 모두 사용자 작업물입니다. 임의 pull/reset/checkout/clean/stash,
  commit/push/merge/rebase/cherry-pick을 하지 마세요.
- 별도 lab_drawer_overlap_* 개발과 다른 checkout/장비 workspace는 수정하지 마세요.

현재 확정된 동작:
기존 준비 → tray_scan 초기 정지 RGB-D 관측 → 실제 촬영 자세·깊이·화각·운영 영역에서
추가 후보 8개 자동 계산 → 새 자료로 조준점/순위 갱신 → 선택 후보만 원본 IK/FK·이동
→ 정지 추가 촬영 → 전체 개요 종료 판단 → 한 시점 원본 파지 자료 인계 → 기존 파지·서랍 수납.
기준 관측은 후보 8개에 포함하지 않으며 서로 다른 추가 유효 시점 최소 2개가 필요합니다.
추가 자세를 미리 수동 설정하는 것을 필수 조건으로 만들지 마세요.
첫 관측에 겹침이 없거나 물품 하나를 잡을 수 있어도 다시점 관측을 생략하지 마세요.

중요 파일:
- scripts/run_lockerbot_stage_test.sh, scripts/lab_stage_test.py
- config/lab/stage-observation-test.json
- scripts/lab_stage_observation/{automatic,adaptive,factory,session,planner,perception,
  geometry,types,runtime,borrowed,entry,handoff,freshness,occlusion,eventlog}.py
- scripts/lab_tray_integration.py, lab_tray_vision.py, lab_tray_flow.py,
  lab_tray_scan_contract.py 및 기존 lab_tray_* 파지/수납 모듈
- scripts/lab_model_layout.py, lab_entry.py, lab_entry_vision.py

좌표/자료 계약:
- 실제 호출부 teaching이 최우선입니다. 독립 실행도 기존 로딩/model_teaching을 재사용합니다.
- 모델 관측 중심 (325,0,0), 운영 영역 X195~535/Y-125~125/Z0 mm,
  영역의 기하학적 중심 (365,0,0)을 구분합니다.
- 위 운영 영역340×250과 실물250×250을 혼동하지 말고 임의 축소하지 마세요.
- 작업대 대비+10mm는 Base Z=10mm가 아닙니다. 실물 Base 경계는 미확정입니다.
- mm/ZYZ도, camera optical/flange/grip TCP/Base를 구분하고 전체 hand-eye 회전을 적용하세요.
- 여러 시점 점/법선을 하나의 평면·단일 시점 자료형으로 합치지 마세요.
- 다른 시점에서 미검출된 물품은 제거/수납 완료가 아닙니다.
- 같은 종류 여러 물품은 기존 수납 인계가 완전히 지원하지 않으므로 임의 병합하지 마세요.

기존 동작 보호와 성능:
- A(center_normal) 기본, 기존 위치·닫힘 방향·법선·오프셋·속도·힘·서랍 처리를 유지하세요.
- 겹침 전용 추가 검사로 일반 정상 수납까지 차단하지 마세요.
- 기존 카메라/모델/로봇을 빌린 어댑터가 중복 생성·종료하지 않도록 하세요.
- 모든 후보 IK, 같은 프레임 중복 추론, 관측 완료 직후 별도 최종 8프레임 재촬영은 추가하지 마세요.
- 원촬영 시각은 유지하고 native는 배치 마지막 실측 시각 기준 기존15초를 적용합니다.
  전체 개요 이력 보존이 오래된 파지 자료 승인이라는 뜻은 아닙니다.
- 관측 실패/상한/후보 소진을 성공으로 바꾸거나 단일 시점 수납으로 fallback하지 마세요.
- 실제 장면 변경 뒤 필요한 기존 다음 관측까지 무조건 없애지 마세요.

검증 수준:
- 마지막 오프라인 회귀482개, 실제 무장비 import/ABI, 합성 장면 자동 후보→수납 Mock 연결을 통과했습니다.
- 현재 자동 후보와 단독 실행기를 포함한 실제 센서/로봇/그리퍼/서랍 통합 시험은 아직 하지 않았습니다.
- 자동 계산 경로의 swept path/장착물/케이블/복귀 및 가림 해소는 실물 검증되지 않았습니다.
- 소프트웨어 시험 통과를 실물 성공/충돌 안전 증명으로 표현하지 마세요.

명령 구분:
무장비: bash scripts/run_lockerbot_stage_test.sh --check --json
무장비 import: bash scripts/run_lockerbot_stage_test.sh --import-check --json
실물(개발 중 실행 금지): bash scripts/run_lockerbot_stage_test.sh --execute
실물 기본 범위는 능동 관측→파지→서랍 수납이며 얼굴·카드·음성·근태·운영 DB는 제외됩니다.
run_lockerbot_stage.sh는 전체 업무 실행기이므로 모듈 시험과 혼동하지 마세요.

이번 인수인계만으로 실제 로봇 이동·그리퍼·서랍·운영 DB 변경을 실행하지 마세요.
새 기능은 별도 파일로 구현하고 요청 범위의 오프라인 확인을 진행하세요.
이미 제공된 좌표·추가 자세 자동계산 의도를 반복 질문하지 말고,
새 모듈 목적에 필요한 부족한 정보만 실제 코드를 확인한 뒤 질문하세요.
```
