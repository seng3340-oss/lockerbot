"""Named SPARQL queries (competency questions) over the LockerBot world graph.

Only these named queries are exposed (world_state_node, planner, NLU); callers never send raw
SPARQL. Parameters are bound with initBindings, never string-formatted into the query.
"""

PREFIX = "PREFIX lb: <https://github.com/seng3340-oss/lockerbot/ontology#>\n" \
         "PREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>\n"

QUERIES = {
    # 등록된 직원과 근무 상태
    "users": ("", """
SELECT ?user ?name ?state WHERE {
  ?u a lb:Employee ; lb:userId ?user ; rdfs:label ?name . OPTIONAL { ?u lb:attendance ?s . ?s lb:key ?state }
} ORDER BY ?user"""),

    # 이 직원의 현재 근무 상태는?
    "attendance": ("user", """
SELECT ?state WHERE { ?u lb:userId ?user ; lb:attendance ?s . ?s lb:key ?state . }"""),

    # 이 직원이 지금 보관 중인 물품은? (종류·위치·층)
    "stored_items": ("user", """
SELECT ?item ?kind ?name ?location ?level WHERE {
  ?u lb:userId ?user . ?i lb:ownedBy ?u ; lb:itemId ?item ; lb:status "STORED" ;
     lb:hasKind ?k ; rdfs:label ?name . ?k lb:key ?kind .
  OPTIONAL { ?i lb:storedAt ?l . ?l lb:locationId ?location . OPTIONAL { ?l lb:level ?level } }
} ORDER BY ?item"""),

    # 이 직원의 보관 물품 중 용도가 ?purpose 인 것은? ("입술이 건조해" -> 립밤)
    # lb:servesPurpose 는 저장하지 않고 OWL-RL 추론(hasKind o hasPurpose)으로 생기는 사실이다.
    "items_for_purpose": ("user purpose", """
SELECT ?item ?kind ?location WHERE {
  ?u lb:userId ?user . ?p lb:key ?purpose .
  ?i lb:ownedBy ?u ; lb:servesPurpose ?p ; lb:hasKind ?k ; lb:status "STORED" ; lb:itemId ?item . ?k lb:key ?kind .
  OPTIONAL { ?i lb:storedAt ?l . ?l lb:locationId ?location }
} ORDER BY ?item"""),

    # Explorer(ONTOPLAN Scene Explorer, LLM 없음): 문장이 가리키는 이 직원의 물품.
    # 별칭(lb:alias)·용도 예문(lb:exampleNeed)·용도 단서(lb:cue, 추론된 servesPurpose 경유)로 찾고,
    # 정확한 물품 ID·이름·위치·상태만 돌려준다. 띄어쓰기는 무시한다.
    "ground_mentions": ("user text", """
SELECT DISTINCT ?item ?kind ?name ?status ?location ?match WHERE {
  ?u lb:userId ?user . ?i lb:ownedBy ?u ; lb:itemId ?item ; lb:status ?status ; lb:hasKind ?k ; rdfs:label ?name .
  ?k lb:key ?kind .
  { ?k lb:alias ?w . BIND("alias" AS ?match) }
  UNION { ?k lb:exampleNeed ?w . BIND("need" AS ?match) }
  UNION { ?i lb:servesPurpose ?p . ?p lb:cue ?w . BIND("purpose" AS ?match) }
  FILTER(CONTAINS(REPLACE(?text, " ", ""), REPLACE(?w, " ", "")))
  OPTIONAL { ?i lb:storedAt ?l . ?l lb:locationId ?location }
} ORDER BY ?item ?match"""),

    # 문장에 나온 물품 종류 (사용자와 무관). Explorer 가 "맡긴 적 없는 물품" 힌트를 만들 때 쓴다.
    "mentioned_kinds": ("text", """
SELECT DISTINCT ?kind ?name WHERE {
  ?k a lb:ItemKind ; lb:key ?kind ; rdfs:label ?name ; lb:alias ?w .
  FILTER(CONTAINS(REPLACE(?text, " ", ""), REPLACE(?w, " ", "")))
} ORDER BY ?kind"""),

    # Formalizer 에 줄 목표 술어 어휘 (온톨로지 = 계획 어휘)
    "goal_predicates": ("", """
SELECT ?pred ?description WHERE { ?p a lb:GoalPredicate ; lb:key ?pred ; rdfs:comment ?description . } ORDER BY ?pred"""),

    # 종류 키(lip, car_key …) -> 이 직원의 보관 중인 개별 물품 ID
    "items_of_kind": ("user kind", """
SELECT ?item ?location WHERE {
  ?u lb:userId ?user . ?k lb:key ?kind .
  ?i lb:ownedBy ?u ; lb:hasKind ?k ; lb:status "STORED" ; lb:itemId ?item .
  OPTIONAL { ?i lb:storedAt ?l . ?l lb:locationId ?location }
} ORDER BY ?item"""),

    # 지금 트레이에 있는 물품 (WAIT_PICKUP 효과)
    "items_on_tray": ("", """
SELECT ?item WHERE { ?i lb:itemId ?item ; lb:status "ON_TRAY" . } ORDER BY ?item"""),

    # 이 물품을 가리고 있는 물품은?
    "blockers": ("item", """
SELECT ?blocker WHERE { ?t lb:itemId ?item . ?b lb:occludes ?t ; lb:itemId ?blocker . } ORDER BY ?blocker"""),

    # 업무 규칙: 어떤 상태에서 가능하고, 결과 상태는? 제시한 물품을 보관하는가?
    "task_rule": ("task", """
SELECT ?allowed ?result ?stores WHERE {
  ?t a lb:TaskType ; lb:key ?task ; lb:storesItems ?stores .
  OPTIONAL { ?t lb:allowedFrom ?a . ?a lb:key ?allowed }
  OPTIONAL { ?t lb:resultsIn ?r . ?r lb:key ?result }
}"""),

    # 업무 매크로 -> 목표 조건. strength: require(사용자 말로 못 바꿈) | default(사용자가 말하면 사용자 목표 우선)
    "task_goals": ("task", """
SELECT ?strength ?goal ?note ?missing WHERE {
  ?t a lb:TaskType ; lb:key ?task .
  { ?t lb:requiresGoal ?r . ?r lb:goal ?goal . OPTIONAL { ?r lb:note ?note } OPTIONAL { ?r lb:missingNote ?missing }
    BIND("require" AS ?strength) }
  UNION { ?t lb:defaultGoal ?goal . BIND("default" AS ?strength) }
} ORDER BY ?strength ?goal"""),

    # "나 왔어"(ARRIVAL) -> 근무 상태에 따라 출근/복귀
    "arrival_task": ("user", """
SELECT ?task WHERE { ?u lb:userId ?user ; lb:attendance ?s . ?t lb:arrivalFrom ?s ; lb:key ?task . }"""),

    # 음성 인식용 어휘: 종류·이름·별칭·용도
    "kind_lexicon": ("", """
SELECT ?kind ?name ?alias ?purpose WHERE {
  ?k a lb:ItemKind ; lb:key ?kind ; rdfs:label ?name .
  OPTIONAL { ?k lb:alias ?alias } OPTIONAL { ?k lb:hasPurpose ?p . ?p lb:key ?purpose }
} ORDER BY ?kind ?alias"""),

    "purposes": ("", """
SELECT ?purpose ?description WHERE { ?p a lb:Purpose ; lb:key ?purpose ; rdfs:comment ?description . }
ORDER BY ?purpose"""),

    # 행동 카탈로그: 플래너 비용과 ExecuteRobotStep 연산
    "action_catalog": ("", """
SELECT ?action ?operation ?duration WHERE {
  ?a a lb:RobotAction ; lb:key ?action ; lb:operation ?operation ; lb:durationSec ?duration .
} ORDER BY ?action"""),

    # 위치: 종류·용량·층·열림·현재 물품 수
    "locations": ("", """
SELECT ?location ?type ?label ?capacity ?level ?open (COUNT(?i) AS ?count) WHERE {
  ?l lb:locationId ?location ; a ?c ; lb:capacity ?capacity ; rdfs:label ?label . ?c rdfs:subClassOf lb:Location .
  BIND(STRAFTER(STR(?c), "#") AS ?type)
  OPTIONAL { ?l lb:level ?level } OPTIONAL { ?l lb:isOpen ?open }
  OPTIONAL { ?i lb:storedAt ?l ; lb:status ?st . FILTER(?st IN ("STORED", "ON_TRAY")) }
} GROUP BY ?location ?type ?label ?capacity ?level ?open ORDER BY ?location"""),
}


def params_of(name):
    return QUERIES[name][0].split()
