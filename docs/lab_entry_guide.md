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

- **얼굴 판정:** 프레임마다 따로 판단하고, 최근 2.5초 안에 한 얼굴이 같은 이름으로 3프레임 나오면 확정합니다(중간에 한두 프레임 놓치거나 깜빡여도 처음부터 세지 않음). 서로 다른 등록자 이름이 번갈아 나오면 확정하지 않습니다. 실패하면 프레임 수, 프레임당 시간, 거부 사유(얼굴 없음/작거나 점수 낮음/여러 명)와 최고 검출 점수를 한 줄로 출력합니다. 얼굴을 확인하는 동안에는 마이크 프로세스를 올리지 않습니다(CPU를 나눠 쓰면 얼굴 인식이 프레임당 0.4초에서 0.8초로 느려짐).
- **얼굴을 확인하지 못하거나 등록되지 않은 얼굴이면 멈추지 않습니다.** "얼굴을 확인하지 못했어요"라고 알리고 고개를 숙인 대기 자세로 돌아가 호출어를 다시 기다립니다. 고개를 들 때와 숙일 때의 안내 말은 고개가 움직이는 동안 함께 말하고, 둘 다 끝난 뒤에 얼굴 인식을 시작합니다. 호출어가 120초 동안 없으면 종료합니다.
- 사용자 확인은 얼굴 DB(`face_db_insightface.npz`)의 이름(`jihwan`, `seungmuk`, `hojin`, `soeun`)을 그대로 사용자 ID로 씁니다.
  출입증은 `<이름>_card` 클래스이며 얼굴 주인과 다르면 진행하지 않습니다.
- 외출·퇴근·물품 반환 요청은 의도 해석까지는 되지만 아직 이 시연에 연결되어 있지 않습니다.
  **연결 지점은 `lab_entry.run()`의 `UNSUPPORTED_TASK_TEXT` 분기**입니다. 이 지점에서 `intent`
  (`GO_OUT`, `CHECK_OUT`, `RETURN`, `NEED`)와 인식된 `user`를 받아 외출·퇴근 담당 로직을 호출하면 됩니다.
- 음성 도구는 `scripts/voice/`(호출어·한국어 인식·GPT 해석)와 `scripts/lab_voice_worker.py`를 쓰며, 오류가 나도 로봇 프로세스가 죽지 않게 별도 프로세스로 실행합니다.
  말하기: edge‑tts(한국어 신경망 음성) → OpenAI TTS → spd‑say 순서로 시도합니다. 마이크가 없거나 네트워크가 끊기면 키보드 입력 +
  키워드 해석으로 자동 전환합니다.

## 처음 한 번 (clone 후)

이 저장소만 있으면 됩니다. 저장소 밖 폴더나 개인 PC의 파일을 쓰지 않습니다.

```bash
git clone https://github.com/seng3340-oss/lockerbot.git
cd lockerbot
bash scripts/lockerbot.sh        # 처음이면 필요한 것을 자동으로 준비한 뒤 실행(또는 준비만: bash scripts/lockerbot.sh setup)
```

자동으로 준비하는 것(이미 된 것은 건너뜀): ① 파이썬 환경 `.venv`(`scripts/requirements-lab.txt`) ② 한국어 음성 인식 모델을 `models/`로 내려받기(약 420 MB)
③ `ws_dsr` colcon 빌드(`m0609_rg2_bringup`, `onrobot_rg_control`까지, 처음 한 번 수 분~20분) ④ 로봇 드라이버 Docker 이미지 pull ⑤ `.env` 생성.

**자동으로 안 되는 것(없으면 안내 후 멈춤):**

| 항목 | 방법 |
| --- | --- |
| 시스템 패키지 | `sudo apt install python3-venv python3-colcon-common-extensions libpoco-dev libportaudio2 ffmpeg usbutils curl bzip2` |
| ROS 2 Jazzy, Docker | 각 공식 설치 문서. Docker는 `sudo usermod -aG docker $USER` 후 다시 로그인 |
| 얼굴 DB | `face_db_insightface.npz` 를 `training/face_recognition_test/` 에 복사. 개인 얼굴 특징이라 공개 저장소에 올리지 않고 팀이 따로 공유합니다(시험만 할 때는 `--test-unknown-face`) |
| `OPENAI_API_KEY` (선택) | `.env` 에 입력. 없으면 키워드 해석 + edge‑tts 음성으로 동작하고, 있으면 GPT‑4o가 용건을 해석합니다 |

저장소에 들어 있는 것: 카드 파지 코드 `scripts/card_tracker/`, 호출어 모델·음성 코드 `scripts/voice/`, 카드·물품 YOLO 가중치, 손‑눈 보정과 교시 자세(`ws_cobot2/.../config/handover_*.json`),
실험실 서랍 교시값 `config/lab/`(교시를 다시 하면 이 파일이 갱신됩니다).

## 실행 — 명령 하나

```bash
cd lockerbot   # clone 한 폴더
bash scripts/lockerbot.sh                 # 드라이버 켜기 → 준비 대기 → 얼굴·음성 대화로 출근 → 끝나면 드라이버 정리
bash scripts/lockerbot.sh observe         # 로봇 없이 얼굴·음성·카드 확인만
bash scripts/lockerbot.sh teach-floor     # 1층→2층 서랍 바닥 네 모서리 교시
bash scripts/lockerbot.sh setup           # 처음 준비만 하고 끝냄
bash scripts/lockerbot.sh check           # 준비 상태 점검만(장비 접속·이동 없음)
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

### 카드 집기점이 안 잡힐 때
카드 윤곽과 꼭짓점이 잘 보여도 집기점이 안 나올 수 있습니다. 순서대로 이 조건을 통과해야 합니다: ① 같은 카드가 한 장만 보임 ② 카드 위 깊이가 있고(유효 35% 이상, 평면 오차 8 mm 이하, 카메라에서 160 mm 이상) ③ 집을 변이 **테이블 위 20 mm 이상**(`CARD_MIN_HEIGHT_ABOVE_TABLE_MM`) ④ 연속 2프레임에서 위치 15 mm·방향 15° 안으로 같음. 터미널에 `[카드 확인] <원인>`이 원인별로 한 번씩 나오고, 너무 낮으면 `CARD TOO LOW (grasp edge N mm …)`로 현재 높이를 알려 줍니다.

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
- **손가락 치수(실측):** 두께 13 mm, 지문(패드) 너비 21 mm. 놓을 자리와 밀기 경로 계산에 이 값을 씁니다(`lab_drawer_space.py`의 `FINGER_THICKNESS_MM`, `FINGER_LENGTH_MM`).
- **살포시 놓기:** 서랍 안에서는 놓을 높이 12 mm 위까지 보통 속도로 가고, 마지막은 8 mm/s로 천천히 내려 물품 바닥이 서랍 바닥 위 −3 mm(바닥 위 2 mm였던 이전 값보다 5 mm 낮음)까지 내려가 보고, **수직 외력이 5 N 변하면(바닥에 닿으면) 그 자리에서 놓습니다**. 외력을 읽을 수 없으면 바닥 위 0 mm까지만 내려갑니다. 값은 `PLACE_GAP_MM`. 놓기 직전 로그에 목표 높이를 출력합니다.
- **서랍 사이 이동:** 한 서랍을 닫고 다른 층 서랍을 열 때(2층→1층, 1층→2층)는 Safe Point를 거치지 않고 손잡이에서 손잡이로 바로 이동합니다. 처음 서랍을 열 때와 마지막 서랍을 닫은 뒤에는 그대로 Safe Point를 거칩니다. 서랍 관측 자세에서 밀기를 시작할 때도 Safe Point를 거치지 않습니다.
- **공간 활용:** 물품은 서랍 안쪽(뒤쪽) 벽부터 차례로 붙여 놓아 남는 공간이 한 덩어리로 유지되게 합니다.
- **벽 밀기(기본 켜짐, 끄려면 `--no-wall-push`):** 새 물품이 그냥은 안 들어가는데 남는 면적은 충분하고, 밀 수 있는 물품을 벽 쪽으로 밀면 자리가
  생길 때만 동작합니다(들어가면 아무것도 건드리지 않습니다).
  - 닫은 그리퍼를 미는 방향으로 20° 기울여 물품 높이의 30%(5~18 mm) 높이에서, 8 mm/s로 15 mm씩 끊어 밀고 저항이 있으면 멈춥니다. 한 층에서 최대 3번.
  - **외력 감시:** 밀기 시작 전 손끝이 정지한 상태의 외력(툴 무게 등)을 기준으로 잡고, 하강과 모든 밀기 이동 중 컨트롤러의 `get_tool_force`를 계속 읽습니다. 기준에서 수평 10 N(수직은 7 N) 넘게 변하면 연속 2번 읽은 즉시 이동을 정지하고 위로 빠집니다(`PUSH_FORCE_LIMIT_N`). 외력을 읽을 수 없거나 정지 상태 값이 불안정하면 밀지 않고 벽 밀기를 끈 채 다시 계획합니다. 끝나면 최대 외력을 출력하며, 2 N 미만이면 "접촉이 감지되지 않았습니다"라고 알립니다.
  - **미는 방향은 항상 서랍 중앙에서 벽 쪽입니다.** 중앙 쪽으로 미는 후보는 계획하지 않습니다(축마다 물품이 중앙 어느 쪽에 있는지로 정함).
  - 밀 때마다 서랍을 다시 관측해 실제 위치로 다시 계획한 뒤에야 물품을 놓습니다.
  - `car_key`, `ear_phone_case`, `lip_balm`을 밉니다. 캔은 굴러가거나 쓰러질 수 있어 제외합니다.
  - **옆으로만 밉니다.** 서랍은 BASE X 방향으로 열리므로 서랍 열림 축(±X)으로 밀면 그리퍼가 서랍에 닿습니다. 밀기는 열림 축에 수직인 ±Y(서랍 옆벽 쪽)만 계획합니다(`lab_entry.PUSH_SIDE_DIRECTIONS`).
  - 그리퍼는 물품에 닿지 않는 옆(뒤쪽 5 mm)에서 내려간 뒤 옆으로 움직여 닿습니다. 물품 위를 스치지 않습니다.
  - **밀기 선은 물품의 실제 바닥 윤곽 중심을 지납니다**(깊이 점의 면적 중심). 중심에서 벗어나 밀면 차키처럼 길쭉한 물품이 돌아갑니다.
  - **깊이 기반 윤곽:** 카메라 윤곽(세그멘테이션)은 비스듬히 볼 때 옆면까지 포함해 한쪽이 높이×tan(시야각)만큼 커 보입니다. 밀기는 윤곽 옆의 높이 12 mm 이상 깊이 점으로 만든 실제 바닥 윤곽(`[서랍 계획] … 윤곽을 깊이 기준으로 보정`)을 기준으로 뒷면 접촉점과 벽까지 거리를 잡습니다. 깊이가 없으면 카메라 윤곽을 그대로 씁니다.
  - **깊이 잡음 처리:** 150 mm² 미만의 작은 높은 조각·빈 점(날아가는 픽셀)은 물체가 아니라 잡음으로 보고 무시합니다(`잡티 N개 무시`). 남겨 두면 그리퍼가 들어갈 길을 막습니다.
  - **깊이가 없는 곳(형광등 반사)은 빈 곳입니다.** 서랍에는 학습된 물품만 들어가므로, 막힌 곳은 ① 측정된 높이(바닥 위 12 mm 이상 깊이 점)와 ② 탐지된 물품의 윤곽뿐입니다. 깊이 구멍은 `깊이 구멍 N mm²(빈 곳으로 봄)`으로 출력만 합니다.
  - 카메라가 거의 아무것도 못 본 층(깊이 신뢰 면적 60% 미만)은 여전히 쓰지 않습니다(팔이 가린 경우 등).
  - 민 뒤 다시 관측하면 `[밀기 확인] 계획 N mm → 실제 M mm, 벽 쪽으로 아직 K mm 남음`을 출력합니다.
  - 그리퍼 뒤쪽 몸통이 놓일 공간이 벽·다른 물품에 막히면 그 밀기는 계획하지 않습니다.

## 카드 꽂이 (교시 펜던트 좌표)

팀원이 교시 펜던트로 측정한 좌표는 `return_selection_dev/config/card_holder_poses.yaml`에 **수치 그대로** 있습니다(관측 1 + 4명 × 놓기 전/놓기/잡기 전/잡기 = 17개 자세).
출근에서는 카드를 집은 뒤 얼굴로 확인한 사용자 본인의 꽂이로 갑니다.

0. 꽂이 옆을 스치지 않도록 `card_pre_place` 바로 위 50 mm 지점(`CARD_APPROACH_CLEARANCE_MM`)까지 먼저 가서 곧게 내려옵니다.
1. `card_pre_place`(상공, 그리퍼 닫힘) 자세에 도달
2. `card_place`까지 15 mm/s로 **곧게 내려 꽂기**(약 36~40 mm)
3. 그리퍼를 45 mm까지만 열어 카드를 놓기(옆 꽂이에 닿지 않게 전체 개방 안 함)
4. `card_pre_place`로 곧게 올라가기

- 사람 이름 ↔ 사용자: 유지환=jihwan, 소호진=hojin, 이소은=soeun, 강승묵=seungmuk. DB에는 `badge-slot:<사용자>`로 기록합니다.
- 파일이 잘못되면(값 누락, 놓기 전 자세가 놓기 자세 바로 위가 아님 등) 로봇이 움직이기 전에 멈춥니다. 교시 자세가 없는 사용자는 진행하지 않습니다.
- 카드 잡기 전/잡기 자세(`card_pre_pick`, `card_pick`)는 퇴근·외출의 카드 반환용으로 로더(`scripts/lab_card_holder.py`)가 이미 읽어 둡니다.
- 예전처럼 수납함 상판에 놓으려면 `--card-drop-top`, 꽂은 뒤 꽂이 관측 자세를 화면에 보이려면 `--card-holder-view`.
- 제공된 값은 관절각을 FK로 다시 계산한 TCP와 posx가 4~5 mm 안에서 모두 일치함을 확인했습니다(옮겨 적은 숫자 오류 점검). 홈 자세(1번)는 받은 목록에 없어 포함하지 않았습니다.

