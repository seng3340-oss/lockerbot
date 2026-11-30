# ROS 테스트 종료 객체 정리 경고 수정

## 확인한 원인

기존 경고는 unittest가 실패로 전달하지 못한 비동기 예외였습니다.
백그라운드 spin 스레드의 handler가 `gc.trigger()`를 호출할 때
`InvalidHandle: cannot use Destroyable because destruction was requested`가 발생했습니다.
같은 예외가 Future에 남으면 나중에 `The following exception was never retrieved`도 출력됐습니다.
정리 시점에 따라 출력 건수가 달라졌습니다.

이 환경에 설치된 Jazzy MultiThreadedExecutor.shutdown은 내부 guard condition을
worker join보다 먼저 파괴합니다. 아직 실행 중인 handler가 guard를 사용하면 경합합니다.
기본 wait_for_threads=True에서도 handler를 take 구간에 멈춘 가짜 타이머로 같은 오류를 재현했습니다.
설치된 ROS 라이브러리·제조사 드라이버 파일은 수정하지 않았습니다.

기존 테스트에는 spin 중인 보조 노드/액션 서버를 해제하는 경로도 있었고,
백그라운드 스레드 예외를 unittest 실패로 전달하지 않았습니다.

## 적용한 종료 순서

```text
새 목표 접수 차단
  → 테스트의 반복 관절 피드백 타이머 중지
  → 실행 중 콜백·액션·서비스 응답·완료 콜백 처리
  → spin 종료 확인
  → 마지막 선택된 콜백 완료 및 worker join
  → 내부 guard / wait set 해제
  → 액션 서버·클라이언트·노드 해제
  → ROS context 종료
```

`ros_executor_lifecycle.py`의 create_draining_executor가 콜백 배출과 worker 종료를
내부 객체 해제보다 먼저 수행합니다. Future의 완료 표시뿐 아니라 Task가 마지막
완료 콜백을 예약하는 구간까지 확인합니다. 끝난 task는 실행 중에도 추적 목록에서 제거합니다.

시간 내 종료가 안 되면 False를 반환하고 context/객체를 강제 해제하거나 동작을 취소하지 않습니다.
콜백 예외는 읽기만 하고 버리지 않으며 종료 호출자에게 실패로 전달합니다.
이 보완은 Jazzy의 task 생성/종료 지점을 사용하므로 ROS 배포판 변경 시 회귀 검증이 필요합니다.

## 실행 노드와 테스트 변경

- RobotExecutorServer.close_admission은 새 목표만 거절하며 실행 중 목표의 결과를 보존합니다.
- 실행 중 목표가 남은 상태의 destroy는 거절합니다. 실제 해제는 콜백 배출 후 수행합니다.
- CLI는 SIGINT/SIGTERM을 종료 요청으로 받아 context를 마지막에 닫습니다. 반복 신호도 중복 해제하지 않습니다.
- 기본 실행 비활성·실제 로봇 클라이언트 미생성은 그대로입니다.
- 반환·복원·DB 기록·중복 방지·재시작 복구 로직은 변경하지 않았습니다.

라이브러리 통합 시에도 새 요청과 소유한 반복 타이머를 먼저 멈추고, executor.shutdown 성공 후
노드/통신부/context를 해제해야 합니다. 종료 시간 초과를 물리 정지 완료나 결과 취소로 해석하면 안 됩니다.

`tests/run_ros_tests.py`는 stderr를 그대로 보여주면서 백그라운드 스레드 예외,
미회수 Future 예외, InvalidHandle과 unraisable 예외도 테스트 실패로 처리합니다.
마지막 fixture/Future의 GC 정리도 검사하며 경고를 필터링하거나 숨기지 않습니다.

```bash
cd "/path/to/lockerbot/return_selection_dev"
pwd -P
bash run_tests.sh --ros
```

새 회귀 검증은 guard 사용 직전의 경합, 시간 초과 시 자원 보존, 완료 콜백 체인,
콜백 예외 전달, 실행 중 목표 보존과 조기 해제 거절, 반복 SIGINT/SIGTERM 종료를 포함합니다.
스레드/Future 예외가 생기면 실행기가 실제로 실패하는지도 별도 프로세스로 확인합니다.

검증은 임의 이름의 localhost 가짜 서비스·타이머와 /tmp의 전용 DB만 사용합니다.
이번 종료 수정은 return_selection_dev 안에만 적용했고, Git 작업과 실제 로봇·그리퍼 구동은 하지 않았습니다.

## 검증 결과

- 수정 전 기본 shutdown 재현: 콜백 완료 전에 guard 해제, InvalidHandle 발생 확인.
- 종료 경합·시간 초과·완료 콜백·실패 검출 회귀 테스트 7개 통과.
- ROS 실행 노드 테스트 29개를 5회 반복한 145개 검증 통과, 종료 예외 0건.
- 새 빌드의 전체 실행은 438개 중 416개 통과, 실패 0건. 별도 작업으로 추가된
  Docker 전용 Modbus 검증 22개는 해당 의존성 미설치로 건너뛰었습니다.
- 종료 관련 ROS 검증은 모두 실행했으며, InvalidHandle·미회수 Future 예외·
  백그라운드 스레드 예외는 0건입니다. 반복 SIGINT/SIGTERM과 기존 중복 방지·복구도 통과했습니다.

이번 수정은 로컬 코드에만 적용했습니다. Git 작업이나 PR 갱신은 하지 않았습니다.
