# 카드 홀더와 소지품 서랍의 구분

**출입증은 2층 사물함 상단의 카드 홀더, 소지품은 1·2층 서랍 내부에 보관합니다.** 카드가 2층 서랍 내부에 있는 것으로 처리하던 메인 executor의 예제와 반환 경로를 수정했습니다.

| 대상 | 보관 위치 예시 | 실행 경로 |
| --- | --- | --- |
| 차키·이어폰 등 `BELONGING` | `drawer:main:level:1` / `:2` | 해당 서랍 열기 → 탐색·필요 시 가림 해소 → 트레이 반환 → 원복·서랍 닫기 |
| 출입증 `ACCESS_CARD` | `badge-slot:001` | 상단 카드 홀더 관측 → 카드 확인 → 전용 카드 반환 어댑터 → 트레이 확인 |

`badge-slot:001`의 숫자는 카드 슬롯 ID입니다. 서랍 층 번호가 아닙니다. 실제 상단 위치는 티칭 자세로 지정합니다. 다른 직원의 홀더는 별도 슬롯 ID를 사용합니다.

## 담당과 메인 executor

- 소지품 수납은 기존 `STORE` 흐름에서 `BELONGING`만 처리합니다. 출입증을 소지품 서랍에 수납하지 않습니다.
- 카드 보관은 출근 쪽 별도 담당 흐름입니다. 이번 변경으로 새 카드 수납 업무를 만들지 않았습니다.
- 퇴근은 카드 반환도 필수이므로 메인이 카드·소지품의 개별 결과를 통합합니다. 카드 실패를 전체 성공으로 처리하지 않습니다.
- `CardHolderReturnAdapter`가 카드 반환 전용 경계입니다. `MainExecutor(..., card_return_handler=...)`, `LiveWorkflowRuntime`, `ManualWorkflowRuntime`에서 조원의 어댑터로 교체할 수 있습니다. 계약은 `validate_item(item, teaching)`, `return_card(executor, run, item)`입니다. 다른 어댑터도 확정 결과·UNKNOWN·journal 계약을 보존해야 합니다.
- 기본 어댑터는 별도 드라이버를 생성하지 않고 메인과 같은 `ItemTransferExecutor`·journal·결과 기록을 사용합니다. 기존 집기·놓기, 인증·소유자·유효 자세·파지·목적지 검사와 중복 방지·복구를 재사용합니다.

카드만 반환하면 **어느 서랍도 열거나 닫지 않습니다.** 차키가 1층에 있고 카드가 홀더에 있으면 1층만 개폐합니다. 카드에는 서랍 측면 수색이나 가림 물품 임시 이동을 적용하지 않습니다. 잘못된 카드 서랍 기록은 첫 로봇 명령 전에 거절합니다.

## 홀더 티칭 설정

`card_holder_station.example.json`의 `stations.badge-slot:001` 항목을 `robot_teaching.json`의 기존 `stations`에 추가합니다. 기존 tray·buffer·서랍 설정은 유지합니다.

```json
"badge-slot:001": {
  "approach": null,
  "place": null,
  "retreat": null
}
```

모든 자세는 같은 실제 BASE/TCP 기준의 m·quaternion_xyzw입니다. null을 실측 자세와 `taught=true`로 바꾸기 전 동작할 수 없습니다. `approach`는 카드 확인을 위한 접근 자세이며 실제 집기 자세는 유효한 카드 인식·작업자 확인 결과로 받습니다. 홀더의 삽입·회수 방향, 파지 조건과 여유높이는 카드 담당자와 실물 검증해야 합니다. 이 변경이 실물 시험 완료를 뜻하지 않습니다.

출하 기본 `robot_teaching.json`에는 실제 홀더 좌표를 임의로 채우지 않았습니다. 홀더가 미설정된 퇴근·카드 반환은 소지품 서랍을 열기 전에 차단합니다. 현재는 설정한 전체 티칭을 검증하므로 홀더 항목을 추가하면 해당 자세도 완성해야 합니다.

기존 DB의 카드 위치가 `drawer:main:level:2`라면 **기록을 자동으로 변환하지 않습니다.** 실물 카드가 홀더에 있다는 것을 확인한 뒤 기존 저장 API와 event_id·expected_updated_at 규칙으로 위치를 정정해야 합니다. JSON만 고쳐도 기존 DB/journal은 자동 초기화되지 않습니다.

## 가짜 시험

`return_selection_dev`에서 실행합니다. 아래 데모는 실제 ROS·장비를 연결하지 않습니다.

```bash
python3 main_executor_demo.py --scenario card_only --replay
python3 main_executor_demo.py --scenario check_out
python3 main_executor_demo.py --scenario missing_card
bash docker_project.sh build
bash docker_project.sh test
```

- `card_only`: 카드만 홀더에서 반환, 서랍 개폐 없음, 재접수·재시작 후 추가 이동 없음
- `check_out`: 홀더의 출입증 + 1층 차키, 2층 서랍 개폐 없음
- `missing_card`: 필수 출입증 미확인 시 전체 실패·미완료 보존
- `tests/test_card_holder.py`: 잘못된 카드 서랍 기록, 미설정·미티칭 홀더, 저수준 우회, 기록 복구도 검증
- `tests/test_live_workflow.py`: 가짜 ROS 서비스로 카드 홀더·소지품 전체 흐름 검증

Docker 이미지 빌드·코드 복사만으로 기존 실행 프로세스가 새 코드를 사용하지는 않습니다. `/project` 공유 소스와 설치 overlay의 실제 import 경로를 확인하세요. 업데이트는 기존 좌표·DB·실행 설정을 보존한 별도 설치 경로로 제공합니다. 모든 기본 실행 설정은 비활성이며 실제 로봇을 움직이지 않고 검증합니다.
