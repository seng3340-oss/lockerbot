# 최종 음성 모델 평가 및 통합 확인

기본 음성 경로는 Contextual Whisper-1 → `rules+j` → 기존 ROS Goal 인터페이스입니다. J는 신뢰할 수 있는 규칙 결과를 우선하고, 필요한 경우에만 GPT-4o 2024-08-06을 한 번 사용해 해석합니다. 원격 기준에는 PR #34의 Contextual Whisper 구현이 포함되어 있어 그대로 재사용했습니다.

## 실제 녹음 개발 평가

기존 PRE01 100건에서 KEY/GIVE 38건의 전사와 결과를 재사용했고 나머지 62건을 추가했습니다. 두 판단 알고리즘에 동일한 Whisper 전사와 World State, 라벨, 채점을 적용했습니다. 이전 개발에 사용한 녹음이므로 독립 검증 표본의 일반화 성능을 나타내지 않습니다.

| 지표 | Whisper + J | Whisper + PR #34 |
| --- | ---: | ---: |
| 최종 정답 | 93/100 | 80/100 |
| 확정 라벨 | 89/92 | 75/92 |
| 검토 중 라벨 | 4/8 | 5/8 |
| 기존 38건 / 추가 62건 | 34/38 · 59/62 | 33/38 · 47/62 |
| Intent / Goal / Return | 92 / 85 / 96 | 92 / 77 / 85 |
| 오승인 / 불필요한 재질문 | 2 / 3 | 6 / 9 |
| GPT 입력 / 출력 토큰 | 76,109 / 2,202 | 157,936 / 11,263 |
| GPT 요청 / 재추론 | 81 / 0 | 76 / 2 |
| STT+GPT 평균 / 중앙값 / P95 | 2.72 / 2.81 / 4.30초 | 3.17 / 3.28 / 5.04초 |
| 운영 비용 추정 100건 / 1,000건 | $0.28229 / $2.82293 | $0.57747 / $5.77470 |

J는 최종 정답이 13건 많았고 오승인은 4건 적었습니다. 공통 Whisper 전사의 완전 일치는 80/100건, CER 3.75%, WER 16.40%였습니다. 비용은 보존된 응답 사용량의 단가 환산이며 처리시간은 API 지연 기준입니다. 평가 전사는 이미 분리된 WAV에 적용했습니다. 마이크, 웨이크워드, VAD 및 실제 태스크 실행 전체의 지연은 통합 환경에서 확인해야 합니다. 모델·데이터 해시와 세부 집계는 같은 폴더에 있습니다.

## 변경 범위

- `final_j_rules.py`, `final_j_goals.py`, `final_j.py`, `final_j_plan.py`는 평가한 J의 규칙, GPT 프롬프트, 반환 정규화 및 Plan 변환을 제공합니다.
- `nlu.py`, `dialogue_node.py`, `voice_input.py`는 `rules+j` 선택과 고정 STT 모델을 기존 인터페이스에 연결합니다.
- `config/voice.yaml` 및 `launch/voice.launch.py`에 기본값과 선택 옵션을 기록했습니다. 팀원 비교 경로는 `interpreter:=rules+neuro`로 선택할 수 있습니다.
- `test/test_final_j.py`는 규칙, GPT 장애, 반환 범위, OFFER 응답, 기존 인터페이스 및 Whisper 요청 계약을 가짜 응답으로 검증합니다.

## 로봇 없이 실행

ROS 2 Jazzy와 기존 음성 가상환경의 `requirements.txt`를 사용합니다. 모델 개인 설정과 API 키는 기존 `.env` 관리 방식으로 주입합니다. 음성 의존성 추가 설치 없이 빌드와 오프라인 단위 테스트를 먼저 실행할 수 있습니다.

```bash
source /opt/ros/jazzy/setup.bash
cd ws_cobot2
colcon build --packages-select lockerbot_interfaces lockerbot_voice
source install/setup.bash
colcon test --packages-select lockerbot_voice
colcon test-result --verbose
```

실제 제어 노드가 없는 격리된 ROS 도메인에서 가짜 작업 관리자를 실행합니다. 텍스트 입력은 세션과 가짜 작업 결과를 검증하는 용도입니다.

```bash
export ROS_DOMAIN_ID=174
export ROS_LOCALHOST_ONLY=1
ros2 launch lockerbot_voice voice.launch.py mock_task_manager:=true mock_ask_question:=false audio_source:=none interpreter:=rules+j
```

같은 도메인의 다른 터미널에서 다음 명령으로 규칙 경로를 검증합니다.

```bash
ros2 topic pub --once /dialogue_node/text_input std_msgs/msg/String "{data: '출근했어요'}"
```

마이크 검증 시 같은 가짜 작업 관리자에서 `audio_source:=mic`으로 바꿉니다. 기존 음성 모델 파일과 `OPENAI_API_KEY`가 있어야 합니다. 실제 Whisper가 열렸는지 확인합니다. 초기화 실패 시 기존 로컬 Sherpa나 텍스트 경로가 선택될 수 있으며 그 결과는 Whisper 실측에서 제외합니다. 발화 종료 감지, World State 조회와 사용자 식별, 출입증·반환 범위, 제안 수락 및 재질문을 먼저 확인합니다. 업무 요청은 기존 `StartSession`, `ExecuteTask`, `SubmitAnswer` 계약을 따릅니다.

실기 검증은 현장 담당자가 안전 절차와 장비 가용성을 확인한 뒤 진행합니다. 오프라인 검증에서 가짜 작업 관리자를 실제 제어 그래프에 연결하지 않습니다.
