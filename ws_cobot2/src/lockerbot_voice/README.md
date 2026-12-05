# lockerbot_voice (dialogue_node)

호출어 "헬로 로키" → 한국어 STT → 의도 해석(Laya / GPT‑4o) → `ExecuteTask` 까지 이어 주는 ROS 2 Jazzy 패키지입니다.
`WakeupWord_STT_LLM_v1`(zip)의 음성 코드를 옮기고, [docs/ros_interfaces.md](../../../docs/ros_interfaces.md)의 `dialogue_node` 역할을 구현했습니다.

```text
마이크 ─▶ 호출어(openWakeWord, ONNX) ─▶ /lockerbot/start_session
       └▶ 첫 발화 STT(sherpa‑onnx) ─▶ 의도 해석 ─▶ /lockerbot/execute_task (Goal)
/lockerbot/dialogue_context(질문) ─▶ 마이크로 답 듣기 ─▶ 예/아니요 판단 ─▶ /lockerbot/submit_answer
/lockerbot/tablet_state(speak=true) ─▶ TTS (event_id 로 중복 제거)
```

| 노드 | 하는 일 |
| --- | --- |
| `dialogue_node` | 위 흐름 전체. `~/text_input`(String)으로 문장을 넣으면 들은 것처럼 처리, `~/status`(String, JSON)로 상태를 알림 |
| `mock_task_manager` | 로봇 없이 시험하기 위한 가짜 작업 관리자. StartSession/SubmitAnswer/ExecuteTask 서버, 작업마다 예/아니요 질문 1개. **로봇은 움직이지 않음** |

마이크는 우선 **PC 로컬 입력**만 씁니다(`/lockerbot/audio` 태블릿 오디오 구독은 아직 없음).

## 설치

음성 패키지는 pip 전용이라 저장소 루트에 가상환경을 따로 둡니다. ROS 패키지(rclpy 등)는 그대로 보이게 `--system-site-packages`로 만듭니다.

```bash
cd ~/lockerbot
python3 -m venv --system-site-packages .venv
export PYTHONNOUSERSITE=1            # ~/.local 의 numpy 2.x 등이 섞이지 않게
.venv/bin/pip install -r ws_cobot2/src/lockerbot_voice/requirements.txt \
    --extra-index-url https://download.pytorch.org/whl/cpu
.venv/bin/pip install --no-deps openwakeword==0.6.0
```

- 고정 버전: `numpy<2`, `scipy<1.14`, `scikit-learn<1.6`. Ubuntu 24.04의 apt numpy 1.26 / scipy 1.11이 그대로 쓰입니다.
- openwakeword 0.6.0은 Linux에서 `tflite-runtime`을 필수로 요구하지만 Python 3.12용 배포본이 없어서 `--no-deps`로 따로 설치합니다. ONNX만 쓰므로 문제없습니다.
- `PYTHONNOUSERSITE=1`이 없으면 venv가 `~/.local`의 패키지를 먼저 읽습니다(이 PC에서는 numpy 2.5.5). launch 파일은 이 값을 자동으로 넣습니다.

### 모델 파일 (`models/voice/`, Git 제외)

약 140MB(+ Laya 캐시 약 650MB)라 Git에 올리지 않습니다(`/models/*`가 `.gitignore`에 있음). 팀 공유본을 아래 구조로 복사하세요.

```text
models/voice/
├── wakeword/
│   ├── hello_rokey_8332_32.onnx      # tflite 에서 변환 (아래 참고)
│   ├── melspectrogram.onnx           # openwakeword 0.6.0 패키지 resources/models 와 같은 파일
│   └── embedding_model.onnx
├── sherpa-onnx-streaming-zipformer-korean-2024-06-16/   # zip 그대로
└── hf/                                # Laya(convaiinnovations/laya) Hugging Face 캐시. 없으면 첫 실행 때 다운로드
```

`hello_rokey_8332_32`는 zip에 tflite만 있어서 ONNX로 변환했습니다. `tflite2onnx`는 이 그래프를 변환하지 못해서 [tools/convert_wakeword_tflite_to_onnx.py](../../../tools/convert_wakeword_tflite_to_onnx.py)로 가중치를 꺼내 같은 구조(전결합 3층 + LayerNorm 2개 + ReLU + sigmoid)로 다시 만들었습니다.
- **모델만 비교:** 무작위 입력 200개에서 tflite와의 최대 차이가 2.5e‑6입니다.
- **전체 파이프라인 비교:** 실제 음성 8개 파일로 원본 tflite 파이프라인과 비교했을 때 호출어 점수가 소수 넷째 자리까지 같았습니다.

저장소 루트에서 설치 스크립트로 한국어 STT 모델과 호출어 가중치를 준비할 수도 있습니다.

```bash
.venv/bin/python -m pip install onnx ai-edge-litert
bash scripts/setup_voice_models.sh
```

스크립트는 다운로드의 SHA-256을 확인하고, 팀 호출어의 TFLite 모델을 ONNX로 변환해 검증합니다. 이미 준비된 파일은 재사용합니다. 다른 경로에 설치하려면 설치와 실행 전에 `LOCKERBOT_VOICE_MODELS`를 설정하세요. 실행 시에는 `model_dir` 파라미터로도 모델 경로를 지정할 수 있습니다.

### STT 운영 후보와 검증 결과

실물 시험 후보는 기존 Korean Zipformer의 **H02 프로필**입니다. 기존 학습 가중치를 유지하고 CPU 2스레드, 발화 종료 무음 2.0초, modified beam search 최대 경로 4, Hotwords 점수 0.5를 적용했습니다.

같은 가상 음성 500개에서 1.0초 무음 조건은 중간 종료 60건을 기록했고, 2.0초로 늘리면 1건으로 줄었습니다. 이어서 beam search와 Hotwords를 적용한 H02에서 중간 종료가 0건으로 줄었습니다. 더 높은 Hotwords 점수에서는 일부 ‘주세요’가 ‘주지 마세요’로 바뀌어, 반환 범위와 부정 표현을 보존하는 쪽을 우선했습니다.

| 같은 음성 500개 | CER | WER | 물품 단서 | 부정·제외 단서 | 중간 종료 |
|---|---:|---:|---:|---:|---:|
| V1 (Baseline), greedy·0.6초 | 29.56% | 48.27% | 55.61% | 52.31% | 124/500 |
| Main, greedy·1.0초 | 20.88% | 42.33% | 63.66% | 66.15% | 60/500 |
| H02 (Optimized), beam·2.0초·Hotwords 0.5 | 10.86% | 34.14% | 79.02% | 81.54% | 0/500 |

V1은 기존 평가 자료의 설정을 재현해 새로 측정했으며 Main과 H02는 기존 실측을 재사용했습니다.

H02는 가상 음성 평가에 근거한 후보입니다. 실제 Wake Word와 로봇 반환은 실물 시험에서 확인해야 합니다. 모델 가중치와 원본 음성·결과 파일은 회귀시험 작업 공간에 보관합니다.

## 빌드·테스트

```bash
source /opt/ros/jazzy/setup.bash
cd ~/lockerbot/ws_cobot2
colcon build --packages-select lockerbot_interfaces lockerbot_voice
source install/setup.bash
colcon test --packages-select lockerbot_voice && colcon test-result --verbose
```

`ExecuteTask.action`에 `RETRIEVE_ITEMS`를 추가했으므로 **`lockerbot_interfaces`도 다시 빌드**해야 합니다.

## 실행

```bash
source /opt/ros/jazzy/setup.bash && source ~/lockerbot/ws_cobot2/install/setup.bash

# 로봇 없이 전체 흐름 확인: 가짜 작업 관리자 + 마이크 + Laya
ros2 launch lockerbot_voice voice.launch.py mock_task_manager:=true

# 실제 작업 관리자(task_manager_node)와 연결
ros2 launch lockerbot_voice voice.launch.py

# 다른 해석기 / 입력
ros2 launch lockerbot_voice voice.launch.py interpreter:=openai      # .env 의 OPENAI_API_KEY 필요 (openai_env_file)
ros2 launch lockerbot_voice voice.launch.py interpreter:=keyword     # 모델 없이 키워드로 빠르게 확인
ros2 launch lockerbot_voice voice.launch.py audio_source:=file audio_file:=test.wav   # 16 kHz mono WAV
ros2 launch lockerbot_voice voice.launch.py audio_source:=none       # 텍스트 입력만

# 말하지 않고 문장 넣기 (세션이 없으면 새로 시작)
ros2 topic pub --once /dialogue_node/text_input std_msgs/msg/String "{data: '퇴근할게 립밤은 빼 줘'}"
ros2 topic echo /dialogue_node/status
```

- launch는 `dialogue_node`를 저장소의 `.venv/bin/python`으로 실행합니다. 다른 python을 쓰려면 `python:=/path/to/python`을 주거나 `LOCKERBOT_VOICE_PYTHON`을 설정하세요.
- `ros2 run`으로 직접 실행할 때는 venv를 활성화하고 `PYTHONNOUSERSITE=1`을 설정하세요. 스크립트 shebang이 `/usr/bin/env python3`입니다.
- 파라미터는 [config/voice.yaml](config/voice.yaml)에 있습니다. 호출어 임계값, 대기 시간, TTS 엔진 순서, 물품 ID 매핑 등을 바꿀 수 있어요.
- TTS는 edge‑tts(인터넷) → OpenAI TTS(키 필요) → spd‑say 순서로 시도합니다. 말하는 동안에는 마이크 입력을 버려서 로봇이 자기 목소리를 듣지 않게 했습니다.

## 의도 → ExecuteTask 매핑

`decision.py`의 판단(근무 상태·보관 목록 적용)은 DB 상태가 필요하고, 사용자도 `ExecuteTask` 안에서야 인증됩니다. 그래서 `dialogue_node`는 **발화에서 알 수 있는 것만** [task_mapping.py](lockerbot_voice/task_mapping.py)로 Goal에 담습니다. 재고 확인, 소유권 확인, DB가 필요한 출입증 규칙은 `task_manager_node`가 맡습니다.

| 음성 의도 | ExecuteTask | include / exclude, 출입증 |
| --- | --- | --- |
| `CHECK_IN` | `CHECK_IN` | 비움 |
| `RESUME` (외출 후 복귀) | `RETURN` | 비움 |
| `GO_OUT` | `GO_OUT` | 말한 물품만 include. 출입증을 말하면 `return_access_card=true`. 말한 물품이 없으면 모든 물품 exclude(아래 결정 2) |
| `CHECK_OUT` | `CHECK_OUT` | 기본은 전부 반환하고 "빼 줘"는 exclude. 출입증은 목록에 넣지 않음(항상 반환) |
| `RETURN` (물품만 요청) | **`RETRIEVE_ITEMS`** (신규) | 말한 물품 include. 출입증은 빼고 "퇴근할 때 돌려드릴게요"라고 안내 |
| `NEED` → 제안 → `YES` | **`RETRIEVE_ITEMS`** | 온톨로지에서 용도에 맞는 물품 1개 |
| `ARRIVAL`, `UNKNOWN`, 모순 요청 | 보내지 않음 | 다시 묻기(최대 `max_tries`회) |

### 목표 조건 (ONTOPLAN, `interpreter: rules+formalizer`)

해석 결과는 의도 라벨과 함께 **목표 조건**([goals.py](lockerbot_voice/goals.py))으로도 나오고, `ExecuteTask.goal_json`으로 보냅니다. 작업 관리자는 위 필드 대신 목표 조건으로 계획합니다(자세한 뜻은 `lockerbot_world/README.md`).

```text
규칙(확실한 문장, 0 토큰) ─▶ 매크로 → 목표
   └ 불확실 ─▶ Explorer(world_state_node "explore": 이 사용자의 물품 ID + 힌트) ─▶ GPT Formalizer
                {"route","macro","at_end":[{"pred":"onTray|stored","item":ID}],"always":[...],"question"}
계획 실패 ─▶ Result.diagnosis_json ─▶ Formalizer 1회 수정(max_repairs) ─▶ 그래도 안 되면 이유를 말하고 되묻기
```

- GPT 물품 enum은 Explorer가 찾은 이 사용자의 물품 ID만(보통 1~3개) 넣습니다. world가 없으면 종류 키 5개.
- 업무 규칙(출입증 등)은 프롬프트에 넣지 않습니다. TTL과 계획기가 검사합니다.
- 평가: `ros2 run lockerbot_voice evaluate_nlu --pipelines rules+formalizer,rules+gpt,gpt-v1 --plan`
  (목표 일치율 `goal_accuracy`, 제외 물품을 돌려주는 오류 `keep_violations`, 계획 성공률 `plan_success`, 단계별 토큰).

`DialogueContext` 질문 처리:
- **`YES_NO`:** 짧은 답("네", "아니요", "네 진행해 주세요" 등)은 정규식으로 판단하고, 애매하면 Laya에 실제 질문 문장과 함께 물어봅니다.
- **`ITEM_SELECTION`:** 물품 이름·별칭으로 후보 중에서 고릅니다.
- **`FREE_TEXT`:** 들은 문장을 그대로 보냅니다.

## zip 대비 바꾼 점

| 파일 | 변경 |
| --- | --- |
| `decision.py` | 온톨로지 경로를 `config/ontology.json`으로 변경(`resources.config_path`). 판단 로직은 그대로 |
| `laya_intent.py`, `openai_intent.py` | `from decision` → `from .decision` (패키지 상대 import). 나머지는 그대로 |
| `voice_input.py` | tflite → **ONNX**(`inference_framework="onnx"`). 모델 폴더·호출어 임계값을 인자로 받음. `tflite_runtime` 우회 코드 삭제 |
| `server.py`, `text.html`, `text.js`, `pcm.js`, `test_text_server.py` | [tools/web_demo/](../../../tools/web_demo/)로 이동(colcon 설치 대상 아님). 패키지 코드를 import하도록 경로만 수정 |
| `ontology.json` | `config/`로 이동 |
| requirements | `ai-edge-litert` 제거, openwakeword는 `--no-deps`, `numpy<2`·`scipy<1.14`·`scikit-learn<1.6` 고정 |
| 새 파일 | `dialogue_node.py`, `task_mapping.py`, `answers.py`(예/아니요·물품 선택), `keyword_intent.py`(오프라인 대체), `tts.py`, `mock_task_manager.py`, `resources.py` |

## PR #13(`scripts/lab_voice_worker.py`)과 겹치는 부분

| 기능 | PR #13 (`lab_voice_worker.py` + `lab_dialog.py`) | 이 패키지 |
| --- | --- | --- |
| 마이크 + STT | `VoiceSession`을 subprocess로 매번 새로 불러옴 | 같은 `VoiceSession`을 노드가 한 번만 로드 |
| 의도 해석 | 저장소 밖 `~/협동2_단위_테스트/WakeupWord_STT_LLM`의 GPT‑4o(`server_hybrid` 버전) | Laya(기본, 오프라인) / GPT‑4o / 키워드 중 선택 |
| TTS | edge‑tts → OpenAI → spd‑say | 같은 엔진을 `tts.py`로 옮김 |
| 키워드 대체 | `lab_dialog.keyword_intent` | `keyword_intent.py`(물품 이름 추가) |
| 실행 환경 | 저장소 밖 폴더 + 그 폴더의 `.venv` + `.env` | 저장소 `.venv` + `models/voice/` |
| 로봇 연결 | `lab_entry.py`가 직접 호출(ROS 인터페이스 없음) | `StartSession` / `ExecuteTask` / `SubmitAnswer` |

**제안: 이 패키지를 음성 기능의 유일한 구현으로 남기세요.**
- `lab_voice_worker.py`는 저장소 밖 폴더와 별도 venv가 있어야 동작합니다. 그래서 다른 노트북에서 재현하기 어렵고, 의도 해석 코드도 저장소에 없는 `server_hybrid` 버전을 씁니다.
- 출근 시연(`lab_entry.py`)을 당장 바꿀 수 없다면, 이렇게 하는 걸 권합니다.
  1. `lab_voice_worker.py`의 `listen`, `intent`, `speak`를 `lockerbot_voice.voice_input`, `openai_intent`, `tts`를 import하는 얇은 래퍼로 바꿉니다. 그러면 `LOCKERBOT_VOICE_DIR`이 저장소의 `ws_cobot2/src/lockerbot_voice`를 가리키게 할 수 있어요.
  2. `task_manager_node`가 생기면 `lab_dialog.py`와 `lab_voice_worker.py`를 지웁니다.
- 이번 PR에서는 시연 스크립트를 건드리지 않았습니다.

## 팀 결정이 필요한 부분

1. **`RETRIEVE_ITEMS` 처리:** 새 업무 종류라서 `task_manager_node`가 구현해야 합니다. 출입 기록을 남기지 않고, 출입증은 반환하지 않으며, include 물품만 반환합니다. 다른 이름이 좋으면 `.action` 상수와 `task_mapping.TASK_TYPE`만 바꾸면 돼요.
2. **"물품 없이 외출"을 어떻게 표현할지:** `ExecuteTask` 규약에서 빈 include는 "모든 물품 반환"입니다. 그래서 "잠깐 나갔다 올게"는 **모든 물품을 exclude**해서 보냅니다. 외출할 때 기본으로 전부 돌려주는 게 맞다면 이 분기를 빼면 되고, 아니면 "반환 없음" 필드를 추가하는 게 더 명확합니다.
3. **물품 ID:** 음성은 `lip`, `earphone`, `candy_can`, `car_key` 같은 **종류 키**만 압니다. 반면 `include_item_ids`는 DB의 개별 물품 ID예요. 지금은 `item_id_map`이 비어 있어서 종류 키를 그대로 보냅니다. `task_manager_node`가 종류 키를 사용자 물품 ID로 바꾸는 방식을 권합니다. 음성은 인증 전이라 사용자를 모르기 때문이에요.
4. **Laya 정확도:** v1 Laya는 "이어폰 주고 립밤은 주지 마"를 "모든 물품 + 미등록 물품까지 요청"으로 해석합니다. zip 원본 코드와 원본 venv에서도 결과가 같았습니다. 그래서 이런 답은 다시 묻도록 막아 두었어요. 또 "출근했어"를 `ARRIVAL`로 분류해서 한 번 더 묻게 됩니다. 기본 해석기를 GPT‑4o(`interpreter:=openai`)로 할지, Laya 질문을 고칠지 정해야 합니다.
5. **호출어 인식률:** 시험용 TTS 음성 중 여성 음성은 점수 0.96으로 감지됐지만, 남성 음성은 0.03~0.06으로 감지되지 않았습니다. 팀원 실제 목소리로 확인하고 `wake_threshold`를 조정해야 합니다.
6. **질문을 누가 말할지:** `dialogue_node`는 `TabletState(speak=true)`만 읽어 줍니다. `DialogueContext.prompt`도 읽게 하려면 `speak_questions: true`로 바꾸세요. 둘 다 켜면 같은 질문을 두 번 말합니다.
7. **세션 종료:** 취소·무응답으로 대화가 끝나도 이를 알리는 서비스가 없습니다. `dialogue_node`는 호출어 대기로 돌아가고, 세션은 `task_manager_node`의 만료 시간에 맡깁니다.
8. **태블릿 마이크:** `/lockerbot/audio`(AudioChunk) 입력은 아직 구현하지 않았습니다. 지금은 PC 로컬 마이크만 씁니다.

## 최종 모델과 통합 확인

기본 선택은 Contextual Whisper-1 + `rules+j`입니다. 평가 결과, 격리된 ROS 환경에서의 실행 방법과 실기 인수 항목은 [FINAL-TEST-01](evaluation/FINAL_TEST_01.md)을 참고하세요.
