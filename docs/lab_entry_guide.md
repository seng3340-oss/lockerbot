# 출근 시연(lab entry) 실행 안내

`scripts/lab_entry.py`는 실물 M0609 + RG2 + D435i로 **출근**을 처음부터 끝까지 진행하는 터미널 시연입니다.
화면(UI) 없이 터미널에서 말하고 듣습니다.

## 흐름

```text
"Hello ROKEY" → 고개를 듦(인사 자세) → 얼굴 확인(InsightFace, 팀원 4명)
  → 로봇이 이름을 불러 인사(TTS) → 마이크로 용건 말하기(STT → GPT‑4o 의도 해석)
  → 출근: 본인 출입증 확인 → 가져가도 되는지 묻고(음성 예/아니요) → 카드 파지 → 본인 카드 꽂이에 꽂기(교시 펜던트 좌표)
  → 테이블 중앙 스캔 → 물품이 있으면 서랍을 열어(1·2층 중 빈 자리 검증) 넣고 닫기 → 마무리 인사
```

- 사용자 확인은 얼굴 DB(`face_db_insightface.npz`)의 이름(`jihwan`, `seungmuk`, `hojin`, `soeun`)을 그대로 사용자 ID로 씁니다.
  출입증은 `<이름>_card` 클래스이며 얼굴 주인과 다르면 진행하지 않습니다.
- 외출·퇴근·물품 반환 요청은 의도 해석까지는 되지만 아직 이 시연에 연결되어 있지 않습니다.
  **연결 지점은 `lab_entry.run()`의 `UNSUPPORTED_TASK_TEXT` 분기**입니다. 이 지점에서 `intent`
  (`GO_OUT`, `CHECK_OUT`, `RETURN`, `NEED`)와 인식된 `user`를 받아 외출·퇴근 담당 로직을 호출하면 됩니다.
- 음성 도구는 `WakeupWord_STT_LLM`의 가상환경에서 `scripts/lab_voice_worker.py`로 실행합니다(로봇 환경에 패키지를 더 깔지 않음).
  말하기: edge‑tts(한국어 신경망 음성) → OpenAI TTS → spd‑say 순서로 시도합니다. 마이크가 없거나 네트워크가 끊기면 키보드 입력 +
  키워드 해석으로 자동 전환합니다.

## 준비

| 항목 | 위치 / 명령 |
| --- | --- |
| 얼굴 DB | `training/face_recognition_test/face_db_insightface.npz` (개인 얼굴 특징이라 `.gitignore`로 Git 제외. 팀 공유본을 복사) |
| 얼굴 모델 | `pip install insightface` (처음 실행 때 buffalo_l 자동 다운로드) |
| 음성 | `WakeupWord_STT_LLM/.venv` (sherpa‑onnx, openai, edge‑tts)와 같은 폴더의 `.env`의 `OPENAI_API_KEY` |
| 로봇 드라이버 | `bash scripts/start_lockerbot_lab_driver.sh --robot-host 192.168.1.100` (터미널 1) |
| 서랍 바닥 교시 | 아래 "서랍 자리 계획" |
| 저장소 밖 폴더 | `~/card_tcp_tracking_test` 하나(카드 파지·hand‑eye의 `track_card*.py`, `poses_v5.json`, `hand_eye.json`). 카메라·카드 3D 계산은 저장소의 `scripts/lab_card_geometry.py`가 맡고, 팀 색 검출 시험 폴더(color_card_test)는 더 이상 필요 없습니다 |

## 실행 — 명령 하나

```bash
cd ~/ws_cobot_pjt2
bash scripts/lockerbot.sh                 # 드라이버 켜기 → 준비 대기 → 얼굴·음성 대화로 출근 → 끝나면 드라이버 정리
bash scripts/lockerbot.sh observe         # 로봇 없이 얼굴·음성·카드 확인만
bash scripts/lockerbot.sh teach-floor     # 1층→2층 서랍 바닥 네 모서리 교시
bash scripts/lockerbot.sh check           # 점검만(장비 접속·이동 없음)
bash scripts/lockerbot.sh --dry-run       # 실행할 명령만 출력
```

- 로봇 IP 기본값은 `192.168.1.100`(`--robot-host IP` 또는 `LOCKERBOT_ROBOT_HOST`로 변경). 드라이버가 이미 떠 있으면 재사용하고,
  이 스크립트가 켠 드라이버만 종료 때(Ctrl+C 포함) 끕니다(`--keep-driver`로 유지, `--no-driver`로 켜지 않음).
- 서랍 바닥 교시가 1·2층 모두 있으면 자동으로 서랍 자리 계획을 쓰고, 없으면 중앙 슬롯을 씁니다(`--drawer-plan` / `--no-drawer-plan`으로 강제).
- 다른 옵션은 그대로 전달됩니다: `--typed-input`, `--no-voice`, `--no-preview`, `--level 1`, `--test-unknown-face`, `--accept-any-card` 등.
- D435i가 USB에 없으면 아무것도 켜지 않고 멈춥니다.

### 화면
RealSense 창(`Lockerbot RealSense (live)`)이 시작부터 끝까지 계속 떠 있습니다. 팔이 이동하는 동안은 영상만 보이고, 얼굴 확인·출입증 확인·카드 집기점·
물품 스캔·서랍 관측 중에는 인식 박스, 분할 윤곽, 이름·신뢰도·폭 같은 정보가 겹쳐 보입니다. 인식 단계가 끝나면 1.5초 뒤 다시 영상만 보입니다.
(`q`로 닫히지 않습니다. 끄려면 `--no-preview`.)

개별 명령으로 직접 실행하려면:

```bash
bash scripts/start_lockerbot_lab_driver.sh --robot-host 192.168.1.100          # 터미널 1
bash scripts/run_lockerbot_lab.sh --execute --model-layout --drawer-io controller   # 터미널 2
```

시험용 옵션(기본은 모두 꺼짐): `--test-unknown-face [--test-user jihwan]` 등록 안 된 얼굴을 지정 사용자로 처리,
`--accept-any-card` 카드 종류와 무관하게 본인 카드로 처리, `--typed-input` 마이크 대신 키보드, `--no-voice` 음성 안내 끄기.

## 서랍 자리 계획 (`--drawer-plan`)

```bash
bash scripts/run_lockerbot_lab.sh --drawer-cycle open --level 1 --drawer-io controller   # 서랍 열기
bash scripts/run_lockerbot_lab.sh --teach drawer_view_1                                  # 직접교시로 안쪽이 보이는 자세 저장
bash scripts/run_lockerbot_lab.sh --drawer-cycle close --level 1 --drawer-io controller
# 2층도 --level 2 / drawer_view_2 로 반복
bash scripts/run_lockerbot_lab.sh --teach-floor --drawer-io controller                   # 1층→2층 바닥 네 모서리를 영상에서 클릭
```

클릭은 좌표 기록만 하고 팔은 움직이지 않습니다(`u` 되돌리기, `r` 처음부터, Enter 저장, `q` 취소). 물품 윤곽·기존 물품·RG2 손가락 여유를
검사해 들어갈 자리가 있을 때만 집습니다. 판단 근거는 `~/.local/state/lockerbot/drawer_<층>F_observed.png`로 저장됩니다.

## 코드 통합 기준 (PR #8 · #9 · #12 이후)

- **기준 흐름은 이 시연(`scripts/lab_entry.py`)** 입니다. 얼굴 → 대화 → 카드 → 서랍 개폐 → 물품 수납이 실물에서 끝까지 검증된 유일한 경로입니다.
- PR #12의 `depth_grasp_sequence.py`는 단독 시험 스크립트입니다(홈 관측 → 대상 XY 상공 → 근접 재촬영 → 파지). 상황 실행기에 아직 연결되어 있지 않다고
  PR 문서에도 적혀 있습니다. 이 시연의 `scan_items`(실루엣 투영 폭·짧은 변 방향·파지 깊이)와 목적이 같으므로 **파지 계산은 시연 쪽을 쓰고,
  PR #12의 "대상 상공 근접 재촬영"과 안전 예외·정지·감시 계층은 다음 단계에서 이 시연의 물품 파지 앞뒤에 끼워 넣는 후속 작업**으로 둡니다.
- PR #8의 Modbus/DO 전송과 PR #12의 안전 정지·이동 감시는 `ros_driver_transport.py`에서 함께 동작하도록 합쳤습니다.

## 물품 파지력과 놓기

- **파지력:** RG2 드라이버는 시작할 때 최대 40 N이라 물품에는 세게 쥡니다. 이제 물품마다 낮은 접촉 힘으로 닫고, 잡혔다고 보는 시점(닫은 뒤 0.8초)에
  힘을 조금만 더 올립니다. 기본은 12.5 N → 20 N, 차키는 무거워 20 N → 30 N입니다(`lab_entry.py`의 `GRIP_FORCE_N`).
  카드는 검증된 최대 힘을 그대로 씁니다. 예전처럼 최대 힘으로 닫으려면 `--no-soft-grip`.
- **살포시 놓기:** 서랍 안에서는 놓을 높이 12 mm 위까지 보통 속도로 가고, 마지막은 8 mm/s로 천천히 내려 물품 바닥이 서랍 바닥 위 2 mm가 되는 높이에서 놓습니다.
- **공간 활용:** 물품은 서랍 안쪽(뒤쪽) 벽부터 차례로 붙여 놓아 남는 공간이 한 덩어리로 유지되게 합니다.
- **벽 밀기(`--wall-push`, 실험 기능, 기본 꺼짐):** 새 물품이 그냥은 안 들어가는데 남는 면적은 충분하고, 밀 수 있는 물품을 벽 쪽으로 밀면 자리가
  생길 때만 동작합니다(들어가면 아무것도 건드리지 않습니다).
  - 닫은 그리퍼를 미는 방향으로 20° 기울여 물품 높이의 40%(8~25 mm) 높이에서, 8 mm/s로 15 mm씩 끊어 밀고 저항이 있으면 멈춥니다. 한 층에서 최대 3번.
  - 밀 때마다 서랍을 다시 관측해 실제 위치로 다시 계획한 뒤에야 물품을 놓습니다.
  - 납작한 물품(`car_key`, `ear_phone_case`)만 밉니다. 캔·립밤은 굴러가거나 쓰러질 수 있어 제외(`--push-all`로 해제).
  - 그리퍼 뒤쪽 몸통이 놓일 공간이 벽·다른 물품에 막히면 그 밀기는 계획하지 않습니다.

## 카드 꽂이 (교시 펜던트 좌표)

팀원이 교시 펜던트로 측정한 좌표는 `return_selection_dev/config/card_holder_poses.yaml`에 **수치 그대로** 있습니다(관측 1 + 4명 × 놓기 전/놓기/잡기 전/잡기 = 17개 자세).
출근에서는 카드를 집은 뒤 얼굴로 확인한 사용자 본인의 꽂이로 갑니다.

1. `card_pre_place`(상공, 그리퍼 닫힘)로 교시한 관절각 그대로 이동
2. `card_place`까지 15 mm/s로 **곧게 내려 꽂기**(약 36~40 mm)
3. 그리퍼를 45 mm까지만 열어 카드를 놓기(옆 꽂이에 닿지 않게 전체 개방 안 함)
4. `card_pre_place`로 곧게 올라가기

- 사람 이름 ↔ 사용자: 유지환=jihwan, 소호진=hojin, 이소은=soeun, 강승묵=seungmuk. DB에는 `badge-slot:<사용자>`로 기록합니다.
- 파일이 잘못되면(값 누락, 놓기 전 자세가 놓기 자세 바로 위가 아님 등) 로봇이 움직이기 전에 멈춥니다. 교시 자세가 없는 사용자는 진행하지 않습니다.
- 카드 잡기 전/잡기 자세(`card_pre_pick`, `card_pick`)는 퇴근·외출의 카드 반환용으로 로더(`scripts/lab_card_holder.py`)가 이미 읽어 둡니다.
- 예전처럼 수납함 상판에 놓으려면 `--card-drop-top`, 꽂은 뒤 꽂이 관측 자세를 화면에 보이려면 `--card-holder-view`.
- 제공된 값은 관절각을 FK로 다시 계산한 TCP와 posx가 4~5 mm 안에서 모두 일치함을 확인했습니다(옮겨 적은 숫자 오류 점검). 홈 자세(1번)는 받은 목록에 없어 포함하지 않았습니다.

