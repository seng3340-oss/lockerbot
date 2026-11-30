# ROKEY 협동2

얼굴과 출입증을 확인하고, 개인 소지품을 보관하거나 음성 요청에 따라 돌려주는 협동로봇 프로젝트입니다.

- `ws_dsr/` — 두산 M0609 및 OnRobot RG2 장비 워크스페이스
- `ws_cobot2/` — 협동2 ROS 2 패키지를 개발할 워크스페이스
- `docs/` — 설계와 통신 규약
- `scripts/` — 장비 점검과 실행 스크립트
- `training/` — 데이터 수집, 학습, 평가 코드
- `models/` — 로컬 모델 가중치 배치 위치

## 빌드 순서

ROS 2 Jazzy 환경에서 `ws_dsr`을 먼저 빌드하고, 협동2 패키지가 추가되면 해당 환경을 불러온 뒤 `ws_cobot2`를 빌드합니다. 장비 워크스페이스의 구성은 [드라이버 README](ws_dsr/src/README.md)를 참고하세요.

## ROS 2 통신 인터페이스

`ws_cobot2/src/lockerbot_interfaces`에 메시지 타입 8종, 요청/응답 서비스 5종, Goal/Result/Feedback 액션 4종을 정의했습니다. 기본 토픽 연결은 표준 카메라 영상을 포함해 4개입니다. 태블릿·대화·작업관리·인식·로봇 실행·저장 연결을 위한 타입이며 실행 노드는 별도 구현 대상입니다.

이름과 주고받는 데이터는 [쉬운 인터페이스 요약](docs/ros_interfaces_summary.md), 엔드포인트, 필드 의미, 통신 방향, QoS, 저장 API 매핑과 단독 빌드 명령은 [ROS 2 인터페이스 상세 문서](docs/ros_interfaces.md)를 참고하세요. 이 타입 패키지는 장비 드라이버 없이 단독 빌드할 수 있습니다.

## 출입·물품 기록

`ws_cobot2/src/lockerbot_storage`는 ROS 없이 실행 가능한 Python 표준 `sqlite3` 저장 모듈입니다. 사용자·개별 물품 등록, 확정된 출입 이벤트, 물품별 보관·트레이 반환 결과 및 현재 상태·누적 이력을 관리합니다.

저장 API·상태 의미·팀 합의 사항·실행 명령은 [SQLite 기록 관리 문서](docs/sqlite_storage.md)를 참고하세요. 운영 DB는 명시적인 `Storage.initialize()` 호출로만 생성되며, 테스트와 예제는 임시 DB를 사용합니다.

## 외출·퇴근 소지품 반환과 수납 개발 코드

`return_selection_dev/`에 강승묵 담당의 외출·퇴근 반환 대상 선정, 서랍 수색, 소지품 파지·이동·복원 실행 기반을 추가했습니다. 기존 `ws_cobot2/`, `ws_dsr/`, 공용 ROS 타입과 저장 API는 그대로 사용합니다.

### 어떤 일을 하나요?

- **외출**: “차키 줘”처럼 요청한 본인 물품을 선정하며 출입증은 기본적으로 보관합니다.
- **퇴근**: 반환 대상 소지품과 출입증을 확인합니다. 출입증이 누락되면 성공으로 표시하지 않습니다.
- **서랍 수색**: 1·2층을 구분하고, 기본 영상 → 45도 → 60도 측면 관측을 먼저 확인합니다. 그래도 가려져 있으면 확인된 위쪽 물품을 임시 이동하고 대상을 찾은 뒤 원래 물품을 복원합니다.
- **반환·수납 실행 기반**: 최신 인식과 빈 적치 위치, 실제 좌표 변환·경로 검사를 확인한 뒤 파지 → 들어 올리기 → 이동 → 놓기 → 이탈 → 목적지 재인식 순서로 처리합니다.
- **실패 처리**: 이미 성공한 물품의 중복 반환을 막고, DB 저장 실패는 기록만 재시도합니다. 재시작 후 미확정 동작은 자동으로 다시 실행하지 않습니다.

### 로봇 없이 먼저 실행하기

저장소 최상위(`ws_cobot2/`, `ws_dsr/`, `return_selection_dev/`가 있는 위치)에서 실행합니다. Python 3.10 이상이 필요하며 아래 데모는 ROS 없이 동작합니다.

```bash
pwd -P
# 외출: 차키만 반환
python3 return_selection_dev/demo.py --config example_user_config.json --scenario key_only_out
# 퇴근: 차키와 출입증 반환
python3 return_selection_dev/demo.py --config example_user_config.json --scenario key_and_card_home
# 물품이 가려진 서랍 수색·임시 이동·복원
python3 return_selection_dev/drawer_demo.py --scenario occluded_key
# 일반 테스트
bash return_selection_dev/run_tests.sh
```

사용자·물품·실패 조건은 `demo_config.json`, `example_user_config.json`, `two_level_config.json`, `side_view_config.json`에서 바꿀 수 있습니다. 데모는 가짜 인식·가짜 실행부와 별도 테스트 DB를 사용합니다.

### 실제 로봇 연결 상태

M0609/RG2 서비스 호출 코드와 기존 `ExecuteRobotStep`/`ItemResult` 연결을 구현했지만 **기본 실행은 비활성이고 실제 티칭 좌표도 비어 있습니다.** 실제 장비는 이번 검증에서 움직이지 않았습니다. 좌표 입력 외에도 인증·최신 DB 상태·perception_node·TF/TCP 보정·빈 슬롯/적치 확인·직선 경로 충돌 검사·그리퍼 조건 연결과 실물 검증이 필요합니다. perception/STT/LLM 노드와 모델 학습 코드는 이 폴더에서 구현하거나 변경하지 않습니다.

| 문서 | 볼 내용 |
| --- | --- |
| [개발 코드 README](return_selection_dev/README.md) | 파일별 역할, 설정, 정상·누락·부분 실패 예시와 테스트 |
| [소지품 실행·인식 연결 안내](return_selection_dev/ITEM_TRANSFER_GUIDE.md) | 파지·이동·복원, perception 연결 함수, DB 기록과 재시작 복구 |
| [M0609/RG2 연결 안내](return_selection_dev/DOOSAN_DRIVER_GUIDE.md) | 실제 서비스 규격, 도달·파지 확인, 현장 장비 설정 |
| [고정 자세·서랍 연결 안내](return_selection_dev/ROBOT_CONNECTION_GUIDE.md) | 티칭 좌표와 서랍 개폐 실행 조건 |

ROS 2 Jazzy에서 `bash return_selection_dev/run_tests.sh --ros`를 실행하면 원본 인터페이스를 /tmp에 복사해 메시지 타입까지 검증합니다. 실제 로봇 드라이버는 시작하지 않습니다. 설정 검사 도구의 기본 `STATE_UNKNOWN`·종료 코드 1은 미입력·실행 비활성 상태를 정상 차단한 결과입니다.
