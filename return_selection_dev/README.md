# 소지품 CV 집기·수납·반환

두산 M0609·RG2 V2·D435i로 차 키 한 개를 시험하는 코드입니다. 물품 집기 위치와 빈 적치 위치는 **매번 카메라 인식·깊이로 계산**합니다. 기본 서랍 개폐는 작업자가 하며 최소 10초와 완료 입력을 받습니다. 원본 자동 개폐는 선택 설정으로 연결했고, 물품 좌표는 두 방식 모두 CV로 구합니다.

**서랍 동작 기준:** 사용자 원본의 열기 +155mm·닫기 −155mm와 관절값·재파지·UP·대기를 보존합니다. 추가 5mm 보정과 과거 160mm 계획은 사용하지 않습니다. 현재 준비할 일은 [원본 기준 다음 단계](ORIGINAL_DRAWER_NEXT_STEPS.md)를 보세요.

**조회·카메라·글자 깨짐 진단:** `bash sessions.sh diagnose`로 현재 환경을 확인하고, `bash sessions.sh camera --display-check`로 한글 창만 검사할 수 있습니다. 두 검사 모두 로봇을 시작하거나 움직이지 않습니다.

**다른 노트북에서는 [새 노트북 준비 안내](NEW_LAPTOP_GUIDE.md)부터 진행하세요.** 필요한 Git 폴더 받기 → 조원 Docker 이미지 받기 → 전체 실행 이미지 빌드 → 기존 교시값 가져오기 순서입니다. 노트북에 ROS·PyModbus·CV 패키지를 설치하지 않습니다.

## 현재 가능한 범위

| 구분 | 구현 내용 |
|---|---|
| 연결·인식 | 실제 TCP·플랜지 자세와 RG2 상태 조회, 별도 카메라 창, 최신 물체 영역·깊이로 집기 후보 계산 |
| 집기·수납 | 트레이에서 CV 집기 → 실제 파지 확인 → 들어 올리기 → 경유점 → 열린 서랍의 빈 위치에 놓기 → 재인식 |
| 반환 | 서랍에서 물품을 새로 인식 → 집기 → 트레이의 빈 위치에 놓기 → 재인식 |
| 종료·로그 | 대기 자세·빈 그리퍼 확인, 한국어 로그, 중단된 동작의 자동 재실행 차단 |
| 그리퍼 | 기존 DO1 닫기·DO2 열기, Modbus로 실제 폭·동작 중·파지 상태 읽기 |
| 원본 자동 서랍 | 선택 모드 recorded: 원본 ±155mm·관절각·DO·대기 보존, 별도 CV 연결 이동 검사·검토 |
| 현장 준비 | ready 누락 목록, 입력 양식, commission 읽기 전용 실제 TCP·FK·IK 검사 |

**실제 파지·수납·반환 성공은 아직 검증하지 않았습니다.** `watch`의 `get_current_tcp` 시간 초과 후 B/D 명령을 A와 같은 컨테이너에서 실행하도록 변경했으며 실장비 재확인이 필요합니다. 트레이·서랍 영역, 카메라 독립 기준점, 작업 범위·경로·파지 설정도 현장에서 완료해야 합니다. 이동 전 제어기의 FK·IK로 도달 가능성·관절 한계·해의 연속성을 검사합니다. 로봇 몸체·케이블·구조물의 전체 3차원 충돌 회피는 현장 경로 검토가 필요합니다.

## 처음 준비할 명령

Git에서 코드를 받은 뒤 `lockerbot/return_selection_dev` 폴더에서 실행합니다. 새 노트북의 Git 받기 명령은 [이관 안내 1번](NEW_LAPTOP_GUIDE.md#1-git에서-코드-받기)에 있습니다.

```bash
docker pull soeun0127/ros2-robot-dev:jazzy-rs
bash sessions.sh build
# 같은 로봇·TCP·카메라 장착·작업장 배치를 사용할 때
bash sessions.sh init --profile station_profiles/m0609_rg2_20261130.json
bash sessions.sh ready  # 누락 항목 전체 확인; 장비 없이 실행 가능
```

빌드는 프로젝트 → 두산 로봇 드라이버 → CPU CV → 독립 카메라 창 순서입니다. 처음에는 다운로드·컴파일 시간이 필요합니다. Docker Hub에 새 이미지를 게시한 것은 아니므로 새 노트북에서도 빌드합니다.

프로필에는 입력한 `park`, `transit`, `drawer_view`가 들어 있습니다. 가져와도 실행 허용은 꺼져 있고 새 시험으로 시작합니다. `ready`의 누락 목록을 보고 남은 설정을 채웁니다. [현장 입력 양식](station_profiles/workcell_inputs.example.json)으로 작업 범위·여유높이·개폐 축·실측 파지 높이를 가져올 수 있습니다. 파일만으로 실행 허용이 켜지지 않으며 configure에서 현장 확인을 받습니다. 다른 배치에서는 프로필 없이 `init`하고 새로 교시합니다. 기존 시험 폴더는 덮어쓰지 않습니다.

## 터미널별 역할과 순서

모든 명령은 **노트북의 호스트 터미널**에서 입력하며, 내부 프로그램은 조원 `soeun0127/ros2-robot-dev:jazzy-rs` 기반 Docker에서 실행됩니다. 각 터미널에서 같은 `return_selection_dev` 폴더로 이동하세요.

| 터미널 | 실행 명령 | 역할 |
|---|---|---|
| A | `bash sessions.sh driver` | 실제 로봇 연결과 제조사 제어기 시작 |
| B | `bash sessions.sh watch` | 실제 로봇 자세를 계속 수신 |
| C | `bash sessions.sh camera` | 브라우저가 아닌 별도 카메라 창 |
| D | 아래 단계 명령 | 설정·사전 확인·수납·반환 |
| E | `bash sessions.sh logs` | 단계별 한국어 로그 |

**펜던트 교시 중에는 A를 종료합니다.** A 시작에는 제어권·서보 초기화가 포함됩니다. 자세 기록·영역 지정·보정·재연결 순서는 [단계별 실행 안내](STAGED_ROBOT_TEST_GUIDE.md)를 따르세요.

현장 설정을 완료한 뒤 D에서 한 단계씩 실행합니다.

```bash
bash sessions.sh prepare  # 연결·최신 인식 확인, 이동 없음
bash sessions.sh store    # 수동 서랍 개방 → CV 집기·수납 → 수동 닫기
bash sessions.sh return   # 수동 서랍 개방 → CV 반환 → 수동 닫기
bash sessions.sh finish   # 종료 상태 확인
```

시험 상태는 `transfer_runs/staged-cv-trial/`, 터미널 로그는 `transfer_runs/staged-logs/`에 저장합니다. 미확정·실행 중 상태로 중단된 동작은 자동 반복하지 않습니다.

## 같이 올린 자료

| 자료 | 용도 |
|---|---|
| [새 노트북 안내](NEW_LAPTOP_GUIDE.md) | Git 받기·Docker 빌드·기존 교시값 이관 |
| [단계별 실행 안내](STAGED_ROBOT_TEST_GUIDE.md) | 터미널 A~E의 자세한 순서·작업 영역·카메라 검증 |
| [작업장 프로필](station_profiles/m0609_rg2_20261130.json) | BASE·grip 관측/경유 자세 3개, 실행 비활성 |
| [검증 요약](reviews/cv_session_validation.json) | 장치 없는 테스트 결과와 남은 작업 |
| [기존 DO 그리퍼 안내](EXISTING_GRIPPER_GUIDE.md) | DO 명령과 실제 파지 피드백 구분 |
| [전체 업무 실행부](MAIN_EXECUTOR_GUIDE.md) | 외출·퇴근·사용자별 물품·DB 연동 구조 |
| [기존 개발 상세 자료](DEVELOPMENT_REFERENCE.md) | 선정·수색·복구·ROS·예전 시험 방법의 상세 기록 |
| [CV 코드 검토 기록](CV_GRASP_REVIEW.md) | 단계별 연결을 추가하기 전의 결함과 수정 이력 |

이번 Docker 검증에서 프로젝트 테스트 **593개**가 통과했고 비동기 종료 예외는 0건입니다. 별도 CV 수치 검사는 42개입니다. 장치·외부 네트워크 없이 수행한 코드 검증이며 실물 성공 횟수가 아닙니다.

프로젝트·전체 로봇·CPU CV·카메라 창 이미지 빌드도 통과했습니다. 로봇 패키지 5개와 라이브러리·ROS 클라이언트 생성/종료를 호스트 ROS 설치본 없이 확인했으며 실제 장비 서비스 호출은 보내지 않았습니다. 최신 FK/IK null 응답 방어 코드를 포함한 로봇 이미지와 한국어 글꼴을 포함한 카메라 창 이미지를 빌드했습니다.

운영 DB·실행 이력·카메라 캡처·임시 로그는 Git에 넣지 않습니다. 모델은 고정 커밋·해시로 다시 받습니다. `feat/safety-exception`은 병합하지 않았습니다.
