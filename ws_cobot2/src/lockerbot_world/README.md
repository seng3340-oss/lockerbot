# lockerbot_world — 온톨로지 · world 상태 · 최적 행동 계획 · Behavior Tree

음성으로 들은 요청을 **"지금 world에서 가능한, 가장 짧은 로봇 행동 목록"**으로 바꿔 실행합니다.
구조는 ONTOPLAN 논문을 따릅니다: **LLM은 "끝에 무엇이 참이어야 하는지"(목표 조건)만 쓰고, 어떻게 할지는
온톨로지를 공유하는 기호 도구(SPARQL 검색, 규칙, A\*, BT)가 정합니다.** LLM이 로봇 행동을 직접 내는 일은 없습니다.

```text
발화 ─▶ [Orchestrator] 규칙(0 토큰) ── 확실 ──▶ 업무 매크로 → 목표 조건 ─────────┐
            │ 불확실                                                         │
            ▼                                                                │
        [Explorer] SPARQL ground_mentions (0 토큰): 이 사용자의 물품 ID·위치 + 힌트   │
            ▼                                                                │
        [Formalizer] GPT 1회: route / macro / at_end / always (물품 ID enum)       │
            ▼                                                                ▼
   ExecuteTask(goal_json) ─▶ sim_task_manager / task_manager_node
          │ 1. 매크로 펼치기 + 규칙 검사 (TTL: task_rule, task_goals — 규칙은 TTL 한 곳에만)
          │ 2. 계획: A*(최소 시간) / BFS(최소 단계), always 조건은 금지 동작으로
          │    실패 ─▶ Result.diagnosis_json ─▶ dialogue_node 가 Formalizer 1회 수정 ─▶ 그래도 안 되면 되묻기
          │ 3. 사용자에게 계획 확인 (예/아니요)
          │ 4. Behavior Tree 실행 (단계별 재시도, 실패 시 재계획, 끝나면 대기 자세)
          │    단계가 성공할 때마다 그 효과를 world에 tell (임시 이동처럼 DB에 없는 위치 포함)
          ▼
   lockerbot_storage(SQLite) 기록 ─▶ world_state_node 가 다시 읽음
```

### 목표 조건

```json
{"route": "TASK", "macro": "CHECK_OUT", "at_end": [{"pred": "stored", "item": "lip"}], "always": []}
```

| 조건 | 뜻 | 계획기 |
| --- | --- | --- |
| `at_end onTray x` | x를 돌려준다 | `Problem.to_tray` |
| `at_end stored x` | x는 돌려주지 않는다 ("빼 줘", "말고") — 잠깐 옮겼다 되돌리는 건 허용 | `to_tray`에서 뺌 |
| `always stored x` | 작업 중에도 x를 건드리지 않는다 ("건드리지 마") | `Problem.keep`: x를 옮기는 동작 자체를 만들지 않음 |

물품은 종류 키(`lip`), DB 물품 ID(`soeun-lip`, Explorer가 찾은 것), `*`(출입증을 뺀 보관 물품 전부)로 씁니다.
업무 매크로(`CHECK_OUT` 등)는 TTL의 `lb:requiresGoal`(사용자가 못 바꾸는 규칙, 예: 퇴근 시 출입증 반환)과
`lb:defaultGoal`(사용자가 따로 말하지 않을 때, 예: 퇴근 시 전부 반환)로 펼쳐집니다.

### 실패 진단 (`TaskRejected.diagnosis`, `NoPlan.diagnosis`)

`NOT_STORED`(보관 중이 아님), `WRONG_STATE`(지금 근무 상태로는 못 함), `CONFLICT`(같은 물품을 주고 빼라고 함),
`NOTHING_TO_DO`, `ARRIVAL_AMBIGUOUS`, `BLOCKED_BY_KEPT`(건드리지 말라는 물품이 꺼낼 물품을 가림), `NO_SPACE`.
Formalizer는 진단을 받아 하위 목표만 고칩니다(사용자가 말한 조건 삭제 금지). 못 고치면 되묻습니다.

| 파일 | 내용 |
| --- | --- |
| `config/lockerbot.ttl` | 온톨로지: 직원·물품·종류(별칭·용도·용도 단서)·위치·근무 상태·**목표 술어**·**업무 매크로(목표 규칙)**·**추론 공리**·**로봇 행동과 소요 시간** |
| `world.py` | 3층 world: 온톨로지 + SQLite(사용자·물품·출입 이력) + 실시간 사실(서랍, 가림, 로봇이 옮긴 물품). OWL 2 RL 추론, ask/tell, Explorer(`ground`) |
| `queries.py` | 이름 붙은 SPARQL 질의 18종 (임의 SPARQL은 받지 않음) |
| `world_state_node.py` | `/lockerbot/world/query`(QueryWorld.srv, `explore` 포함), `/lockerbot/world/fact`, `/lockerbot/world/snapshot` |
| `tasks.py` | 목표 조건 → 매크로 펼치기·규칙 검사 → 계획 문제 (`build_problem_from_goals`), 구조화된 진단 |
| `planner.py` | BFS / A\* / 고정 순서(비교용), always 제약, 실패 진단 |
| `bt.py` | py_trees Behavior Tree 실행, 단계 효과 tell, 가짜 로봇(MockExecutor), DB 기록 |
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

## 추론 (OWL 2 RL)

`lockerbot.ttl`의 공리에서 저장하지 않은 사실을 만들어요.

- `lb:servesPurpose` = `lb:hasKind` ∘ `lb:hasPurpose` (속성 체인): "입술이 건조해" → 용도 → 이 사용자의 립밤을 SPARQL 한 번으로 찾아요(`items_for_purpose`, `ground_mentions`).
- `lb:owns` = `lb:ownedBy`의 역, `lb:StoredItem` / `lb:TrayItem` = 상태값으로 정의한 클래스.

추론기는 `LOCKERBOT_REASONER`로 골라요: `owlrl`(owlrl 패키지의 전체 OWL-RL 폐포, 설치돼 있으면 기본) 또는
`rules`(위 공리 종류만 직접 적용, 약 60배 빠름, 결과는 같음 — `test_goals.py`에서 비교). 사실이 바뀔 때마다(tell)
그래프를 다시 만들기 때문에 빈번한 tell에는 `rules`가 유리해요.

## 설치

```bash
cd ~/lockerbot
export PYTHONNOUSERSITE=1
.venv/bin/pip install -r ws_cobot2/src/lockerbot_world/requirements.txt   # rdflib, owlrl, py-trees
```

## 남은 일 / 팀 결정

1. **실제 로봇 실행부:** `MockExecutor` 자리에 `ExecuteRobotStep` 액션을 보내는 실행부를 넣어야 해요. `start`/`poll` 두 함수만 구현하면 됩니다. `return_selection_dev`의 `item_transfer.py`, `robot_connection.py`가 후보예요.
2. **가림·서랍 상태 입력:** 지금은 `/lockerbot/world/fact`로 직접 넣어요. 인식 노드(`DetectItems`)가 이 토픽으로 보내도록 CV 담당과 형식을 정해야 해요.
3. **재계획의 한계:** 성공한 단계의 효과는 world에 tell 되므로 임시로 옮긴 물품도 재계획에 반영돼요. 다만 world는 로봇이 "성공"이라고 보고한 대로 믿어요. 실제로 떨어뜨렸는지 같은 것은 인식이 `/lockerbot/world/fact`로 알려 줘야 해요.
5. **eval 기준선:** `ros2 run lockerbot_voice evaluate_nlu --pipelines rules+formalizer,rules+gpt,gpt-v1 --plan` 으로 목표 일치율·계획 성공률·토큰을 비교해요.
4. **행동 소요 시간:** `lb:durationSec`는 추정값이에요. 실측해서 바꿔 주세요.
