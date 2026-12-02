# lockerbot_world — 온톨로지 · world 상태 · 최적 행동 계획 · Behavior Tree

음성으로 들은 요청을 **"지금 world에서 가능한, 가장 짧은 로봇 행동 목록"**으로 바꿔 실행합니다.

```text
음성 ─▶ dialogue_node (규칙 → [Laya] → GPT, lockerbot_voice/nlu.py)
          │  ExecuteTask(task_type, include/exclude = 물품 종류 키)
          ▼
   sim_task_manager / task_manager_node
          │ 1. world 질의 (SPARQL): 사용자 상태, 보관 물품·위치, 가림, 업무 규칙, 행동 비용
          │ 2. 규칙 검사 (온톨로지 lb:TaskType): 가능한 상태인지, 출입증 정책, 반환 대상
          │ 3. 계획: A*(최소 시간) / BFS(최소 단계)  ← 고정 순서 대비 절약량 로그
          │ 4. 사용자에게 계획 확인 (예/아니요)
          │ 5. Behavior Tree 실행 (단계별 재시도, 실패 시 world 다시 읽고 재계획, 끝나면 대기 자세)
          ▼
   lockerbot_storage(SQLite) 기록 ─▶ world_state_node 가 다시 읽음
```

| 파일 | 내용 |
| --- | --- |
| `config/lockerbot.ttl` | 온톨로지: 직원·물품·종류(별칭·용도)·위치(용량·층)·근무 상태·**업무 규칙**·**로봇 행동과 소요 시간** |
| `world.py` | 온톨로지 + SQLite(사용자·물품·출입 이력) + 실시간 사실(서랍 열림, 가림)을 한 RDF 그래프로 |
| `queries.py` | 이름 붙은 SPARQL 질의 13종 (임의 SPARQL은 받지 않음) |
| `world_state_node.py` | `/lockerbot/world/query`(QueryWorld.srv), `/lockerbot/world/fact`, `/lockerbot/world/snapshot` |
| `tasks.py` | ExecuteTask 요청 → 규칙 검사 → 계획 문제 (종류 키 → 사용자 물품 ID) |
| `planner.py` | BFS / A\* / 고정 순서(비교용) |
| `bt.py` | py_trees Behavior Tree 실행, 가짜 로봇(MockExecutor), DB 기록 |
| `sim_task_manager.py` | 위 전체를 ROS로 묶은 시뮬레이션 작업 관리자 (로봇은 움직이지 않음) |

## 최적화가 하는 일

- **가림 처리:** 이어폰이 립밤을 가리고 있으면 어떻게 하나요?
  - 둘 다 반환할 때는 **이어폰부터 반환**해서 임시 이동과 원위치를 없애요.
  - 립밤만 반환할 때는 이어폰을 임시로 옮겼다가 되돌려요.
- **서랍은 한 번씩만:** 물품이 1·2층에 흩어져 있어도 서랍마다 한 번만 열고 닫아요.
- **트레이 용량(3칸):** 넘치면 "가져가실 때까지 대기"를 필요한 곳에만 넣어요.
- **수납할 서랍 선택:** 출근할 때는 빈자리가 있는 서랍을 골라, 열고 닫는 횟수가 적게 수납해요.
- **알고리즘:**
  - **BFS:** 단계 수가 가장 적은 계획을 찾아요.
  - **A\*:** 온톨로지의 `lb:durationSec`를 비용으로 써서, 총 시간이 가장 짧은 계획을 찾아요. 휴리스틱은 "남은 물품마다 최소 한 동작, 일이 남은 서랍마다 열기·닫기 한 번"이라는 하한값이라 최적성을 보장해요.
  - 소요 시간은 `lockerbot.ttl`만 고치면 바뀌어요.

## 설치

```bash
cd ~/lockerbot
export PYTHONNOUSERSITE=1
.venv/bin/pip install -r ws_cobot2/src/lockerbot_world/requirements.txt   # rdflib, py-trees
```

## 남은 일 / 팀 결정

1. **실제 로봇 실행부:** `MockExecutor` 자리에 `ExecuteRobotStep` 액션을 보내는 실행부를 넣어야 해요. `start`/`poll` 두 함수만 구현하면 됩니다. `return_selection_dev`의 `item_transfer.py`, `robot_connection.py`가 후보예요.
2. **가림·서랍 상태 입력:** 지금은 `/lockerbot/world/fact`로 직접 넣어요. 인식 노드(`DetectItems`)가 이 토픽으로 보내도록 CV 담당과 형식을 정해야 해요.
3. **재계획의 한계:** 실패 후 재계획은 DB를 다시 읽어서 해요. 그런데 임시로 옮긴 물품처럼 DB에 기록되지 않는 위치는 실제 로봇에서 다시 인식해야 알 수 있어요.
4. **행동 소요 시간:** `lb:durationSec`는 추정값이에요. 실측해서 바꿔 주세요.
