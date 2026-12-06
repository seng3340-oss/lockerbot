# 🤖 LockerBot — 스마트 개인 물품 보관·반환 협동로봇 (ROKEY 협동2)

두산 협동로봇 **M0609**, **OnRobot RG2** 그리퍼, **Intel RealSense D435i**와 음성·비전 AI를 결합해 출근·외출·복귀·퇴근 시 개인 출입증과 소지품을 자동으로 수납·반환하고, 미등록 물체까지 3D 스캔·관리하는 협동로봇 시스템입니다.

---

## 📌 주요 기능 (Key Features)

1. **멀티모달 사용자 인증 및 음성 대화**
   - 호출어(`Hello ROKEY`) 감지 → **InsightFace** 얼굴 인식 → **Whisper / Sherpa-ONNX** 한국어 STT + **RDF/SPARQL 온톨로지(`lab_world.py`)** 및 **SQLite** 출입 상태 조회로 의도(`출근`, `외출`, `복귀`, `퇴근`, `단독 물품 반환`, `보관 현황 조회`)를 자동 판단합니다.
   - OpenAI API 키가 없거나 한도가 소진된 경우에도 로컬 한국어 `sherpa-onnx` STT와 규칙 기반 NLU로 자동 폴백해 중단 없이 동작합니다.

2. **실시간 출입증 추적·파지 및 슬롯 보관**
   - **YOLO26n-seg (`EXP03_YOLO26n.pt`)** + D435i 3D 점군으로 사람이 들고 있는 출입증의 3D 자세를 추정하고 `servol_stream`으로 실시간 추적해 파지한 뒤 개인 카드 꽂이에 보관합니다.
   - 추적 중 손목 특이점(`NEAR_SINGULAR`)과 실시간 관절 한계(`JOINT_LIMIT`, 여유 `10°`)를 감시해 보호정지 전에 안전하게 관측 자세로 복귀·재시도합니다.

3. **2층 서랍 지능형 수납·반환 (공간 확보 & 벽면 분리)**
   - **YOLO11n-seg (`dummy_object_v2`)**로 소지품(`car_key`, `ear_phone_case`, `candy_can`, `lip_balm`)을 분할하고, 교시된 서랍 바닥 영역(`lab-drawer-space.json`) 위에 충돌 없는 빈 자리를 계획해 배치합니다.
   - 공간이 부족하면 기존 물품을 벽 쪽으로 밀어 자리를 확보(`--wall-push`)하고, 반환 시 벽에 붙어 파지가 어려운 물품은 상단을 눌러 안쪽으로 당겨 분리한 뒤 안전하게 꺼냅니다.

4. **미인증(미등록) 물체 3D 스캔·별도 보관 및 원격 살펴보기**
   - 등록 모델에 없는 미확인 물체가 트레이에 있으면 다각도 **TSDF 3D 복원(`open3d`)**으로 형상·파지 폭을 계산해 별도 타공판 보관함(`unknown-object-bin.json`)에 적재합니다.
   - 관리자 HMI(`/admin`)에서 3D 포인트 클라우드를 확인하고, **MediaPipe 손 관절 핀치 제스처(`lab_hand_teleop.py`)**로 로봇을 원격 회전시켜 바닥 검사 카메라로 물체를 살펴볼 수 있습니다.

5. **공용 태블릿 UI 및 관리자 HMI**
   - 공용 태블릿(`http://<노트북IP>:8765/`)에서 실시간 카메라 안내, 출입 현황, 작업 진행 단계와 TTS 음성을 제공합니다.
   - 관리자 HMI(`http://localhost:8765/admin`)에서 1·2층 서랍 상태 점검, 보관 목록 조회, 미인증 물체 3D 뷰어 및 원격 살펴보기를 제어합니다.

---

## 🛠️ 시스템 설계 (System Architecture)

### 전체 구조

시스템은 크게 **Perception(인식)**, **Decision & State(대화·판단·기록)**, **Control(로봇 제어)**, **HMI(태블릿·관리자 UI)** 4개 계층으로 구성됩니다.

1. **Perception**: RealSense D435i(Hand-Eye 보정)로 얼굴(InsightFace), 출입증(YOLO26n-seg), 소지품(YOLO11n-seg), 미인증 물체 3D TSDF 복원을 수행합니다.
2. **Decision & State**: `openwakeword` → `Whisper / Sherpa-ONNX` → `lab_dialog.py` + `lab_world.py`(RDF 온톨로지)가 사용자의 작업 의도를 결정하고, `lockerbot_storage`(SQLite)에 출입 및 물품 이력을 기록합니다.
3. **Control**: `scripts/lab_entry.py` · `lab_departure.py` · `card_follow.py` · `lab_unknown_scan.py`가 ROS 2 서비스/토픽(`/dsr01/dsr_controller2/*`, `/onrobot/*`)으로 M0609과 RG2를 제어합니다.
4. **HMI**: `scripts/lab_web.py`가 공용 태블릿(`/`)과 관리자 화면(`/admin`)을 호스팅하고 C270 / 노트북 / 태블릿 마이크 오디오를 통합 처리합니다.

### 알고리즘 플로우 차트 (Logic Flow)

```mermaid
flowchart TD
    A["대기 상태 (waiting 자세)<br/>호출어 'Hello ROKEY' 대기"] --> B["얼굴 인식 (InsightFace)<br/>사용자 신원 확인"]
    B --> C["음성 대화 (STT + 온톨로지 + SQLite)<br/>용건 파악"]
    C --> D{"작업 유형"}

    D -->|출근 / 복귀| E["출입증 실시간 추적·파지<br/>(servol + 관절한계/특이점 감시)<br/>→ 카드 꽂이 보관"]
    E --> F["트레이 스캔 (YOLO-seg)"]
    F --> G{"등록 소지품 / 미인증 물체"}
    G -->|등록 소지품| H["서랍 열기 → 빈 공간 계획<br/>(필요 시 벽면 밀기) → 수납 → 닫기"]
    G -->|미인증 물체| I["다각도 3D TSDF 스캔<br/>→ 파지 폭 계산 → 타공판 보관함 적재<br/>→ 관리자 HMI 기록"]
    H --> J["DB 기록 및 대기 자세 복귀"]
    I --> J

    D -->|외출 / 퇴근 / 물품 반환| K["반환 대상 선정 (SQLite)"]
    K --> L["서랍 열기 → 대상 탐색<br/>(벽면 밀착 시 눌러 당겨 분리)<br/>→ 트레이 반환 → 서랍 닫기"]
    L --> M{"퇴근 여부"}
    M -->|퇴근| N["카드 꽂이에서 출입증 꺼내 트레이 전달"]
    M -->|외출 / 단독 반환| J
    N --> J

    D -->|보관 현황 조회| O["SQLite 조회 결과 음성·화면 안내"] --> J
```

---

## 💻 개발 환경 (Environment)

- **OS**: Ubuntu 24.04 LTS (Noble Numbat)
- **Middleware**: ROS 2 Jazzy Jalisco
- **Language**: Python 3.12 (`.venv` 가상환경, `numpy==1.26.4` 고정)
- **Key Libraries**: `rclpy`, `ultralytics`, `insightface`, `onnxruntime`, `pyrealsense2`, `opencv-python`, `open3d`, `mediapipe`, `sherpa-onnx`, `openwakeword`, `openai`, `edge-tts`, `rdflib`, `sounddevice`

---

## ⚙️ 사용 장비 (Hardware Setup)

| 구성 요소 | 모델 / 사양 | 역할 및 연동 방식 |
| :--- | :--- | :--- |
| **협동로봇** | Doosan Robotics M0609 (6-DOF) | `m0609_rg2_bringup` (`/dsr01/dsr_controller2/*`, 기본 IP `192.168.1.100`) |
| **그리퍼** | OnRobot RG2 | 폭·힘 제어 및 서랍 개폐 (`/onrobot/sendCommand`, 제어박스 DO 연동) |
| **깊이 카메라** | Intel RealSense D435i | 로봇 손목 장착(Hand-Eye 캘리브레이션), 얼굴·카드·물품·3D 스캔 |
| **외장 웹캠 마이크** | Logitech C270 USB Webcam | 시연 기준 기본 음성 입력 마이크 (`--ui-mic C270`, ALSA 감도 `12/16`) |
| **보조 카메라** | 바닥 검사 USB 카메라 + 노트북 웹캠 | 미인증 물체 살펴보기 영상 및 관리자 손 관절(MediaPipe) 추적 |
| **태블릿** | 공용 Android 태블릿 | 실행 노트북과 동일 Wi-Fi에서 웹 UI(`http://<노트북IP>:8765/`) 접속 |

---

## 📦 의존성 설치 (Installation)

의존성 목록은 루트 [requirements.txt](requirements.txt) (`scripts/requirements-lab.txt`)에 정의되어 있습니다.

### 1. 원클릭 환경 구성 (권장)

저장소 최상위에서 아래 명령을 한 번 실행하면 Python `.venv`, 한국어 음성 모델(`sherpa-onnx`), `ws_dsr` ROS 2 메시지 빌드, 드라이버 이미지까지 자동 준비됩니다.

```bash
bash scripts/lockerbot.sh setup
```

### 2. 수동 Python 패키지 설치 (참고)

```bash
pip install -r requirements.txt
pip install --no-deps mediapipe==1.3.0
```

### 3. 선택 환경 변수 (`.env`)

OpenAI Whisper / GPT 의도 해석을 사용하려면 `.env.example`을 복사해 API 키를 입력합니다. 키가 없거나 잔액이 소진되면 자동으로 로컬 `sherpa-onnx` STT + 규칙 기반 NLU로 동작합니다.

```bash
cp .env.example .env
# .env 파일에 OPENAI_API_KEY=... 입력
```

---

## 🚀 실행 순서 (How to Run)

### 1. 시연 기준 실행 (기본값)

로봇 전원과 D435i · 로지텍 C270 웹캠 연결, 태블릿 준비가 끝난 상태에서 아래 명령 하나로 드라이버 확인/기동부터 전체 시스템까지 한 번에 시작합니다.

```bash
# 기본 시연 모드: 태블릿 UI + 로지텍 C270 웹캠 마이크 + 서랍 공간 계획 자동 적용
bash scripts/lockerbot.sh
```

- 호스트에 `m0609_rg2_bringup` 드라이버가 이미 실행 중이면 자동으로 재사용하고, 꺼져 있으면 Docker 드라이버를 자동 기동한 뒤 종료 시 정리합니다.
- 실행되면 터미널에 표시되는 주소로 접속합니다.
  - **공용 태블릿 UI**: `http://<노트북IP>:8765/`
  - **관리자 HMI (실행 노트북 전용)**: `http://localhost:8765/admin`

### 2. 마이크 및 UI 실행 옵션

```bash
# 1) 로지텍 웹캠 대신 노트북 내장(기본) 마이크 사용 (태블릿 UI 유지)
bash scripts/lockerbot.sh --laptop-mic

# 2) 태블릿 없이 터미널 모드로만 실행 (로지텍 C270 마이크 자동 선택)
bash scripts/lockerbot.sh --terminal

# 3) 태블릿 없이 터미널 모드 + 노트북 내장 마이크 사용
bash scripts/lockerbot.sh --terminal --laptop-mic

# 4) 태블릿 브라우저 마이크 사용 (HTTPS 인증서 자동 탐색 또는 --ui-cert/--ui-key 지정)
bash scripts/lockerbot.sh --tablet-mic

# 5) 키보드 입력으로 음성 대신 테스트
bash scripts/lockerbot.sh --terminal --typed-input
```

### 3. 점검 · 교시 · 보조 명령

```bash
bash scripts/lockerbot.sh check         # 환경·장비 연결 점검 (로봇 이동 없음)
bash scripts/lockerbot.sh observe       # 로봇 없이 얼굴·음성·출입증 인식만 테스트
bash scripts/lockerbot.sh teach-floor   # 1·2층 서랍 바닥 4모서리 클릭 교시
bash scripts/lockerbot.sh --dry-run     # 실제 실행될 명령만 출력
```

---

## 📂 프로젝트 구조 및 AI 모델 파일

```text
lockerbot/
├── README.md
├── requirements.txt                           # scripts/requirements-lab.txt 참조
├── scripts/
│   ├── lockerbot.sh                           # 시연 기준 통합 실행 진입점
│   ├── setup_lab.sh                           # 환경·음성 모델·ROS 메시지 자동 설치
│   ├── run_lockerbot_lab.sh                   # ROS 2 환경 로드 및 메인/단독 시연 실행
│   ├── start_lockerbot_lab_driver.sh          # M0609 + RG2 Docker 드라이버 실행
│   ├── lab_entry.py                           # 전체 출입·수납·반환 메인 제어 루프
│   ├── lab_departure.py                       # 외출·퇴근·단독 물품 반환 및 벽면 분리
│   ├── lab_drawer_space.py                    # 서랍 빈 공간 계획 및 벽면 밀기
│   ├── lab_entry_vision.py                    # D435i 얼굴·출입증·소지품 통합 인식
│   ├── lab_unknown_scan.py                    # 미인증 물체 3D TSDF 스캔·파지·적재
│   ├── lab_unknown_inspect.py                 # 미인증 물체 바닥 카메라 살펴보기
│   ├── lab_hand_teleop.py                     # MediaPipe 손 핀치 원격 회전 제어
│   ├── lab_web.py / lab_web/                  # 공용 태블릿 UI & 관리자 HMI 서버
│   ├── lab_dialog.py / lab_world.py / voice/  # 호출어·STT·NLU·RDF 온톨로지·TTS
│   └── card_tracker/                          # 실시간 출입증 추적(servol) 및 안전 감시
├── config/lab/                                # 교시 좌표, 서랍 바닥, 보관함, 카메라 설정
│   └── models/hand_landmarker.task            # MediaPipe 손 관절 모델
├── training/
│   ├── card_model_release/models/EXP03_YOLO26n.pt                 # 출입증 분할 최종 모델
│   ├── object_train/runs/segment/dummy_object_v2/weights/best.pt  # 소지품 분할 최종 모델
│   └── face_recognition_test/                                     # InsightFace 얼굴 인식 모듈
├── ws_cobot2/src/                             # ROS 2 패키지 (interfaces, perception, storage, voice, world)
├── return_selection_dev/                      # 반환 대상 선정, 카드 꽂이 YAML, 3D 시뮬레이션 및 단위 테스트
├── docs/                                      # 인터페이스·DB·UI 상세 문서
└── ws_dsr/src/                                # 두산 M0609 & OnRobot RG2 장비 워크스페이스
```
