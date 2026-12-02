"""Interpret voice commands with Laya choices before applying custody policy."""
from .decision import ITEMS, ONTOLOGY

SERVICE = (
    "회사 출입구에 있는 개인 물품 보관 로봇이다. "
    "직원의 출근, 복귀, 외출, 퇴근과 물품 반환 요청을 처리한다."
)
INTENTS = {
    "CHECK_IN": "출근했다고 알리거나 출근하려 한다.",
    "RESUME": "외출을 마치고 다시 돌아왔다.",
    "ARRIVAL": "도착했지만 출근인지 복귀인지 말하지 않았다.",
    "GO_OUT": "잠시 자리를 비우고 다시 돌아올 예정이다. 예: 차에 갔다 올게.",
    "CHECK_OUT": "오늘 근무를 마치고 퇴근하려 한다.",
    "RETURN": "물품을 돌려달라고 직접 요청한다.",
    "UNKNOWN": "요청이 불명확하거나 관련이 없다.",
    **ONTOLOGY["purposes"],
}
CONFIRMATION = {
    "YES": "직전에 제안한 물품을 받겠다고 명확히 동의한다.",
    "NO": "직전에 제안한 물품을 받지 않겠다고 명확히 거절한다.",
    "NEW_REQUEST": "다른 물품이나 행동을 새로 요청한다.",
    "UNCLEAR": "동의나 거절 여부를 확인하기 어렵다.",
}
SCOPES = {
    "DEFAULT": "반환 범위를 지정하지 않았다.",
    "ONLY": "지정한 물품만 요청한다.",
    "ALL": "모두 또는 제외한 나머지를 요청한다.",
    "NONE": "개인 물품을 전부 남겨달라고 요청한다.",
}
ITEM_CHOICES = {
    "TAKE": "이 물품을 달라고 명시적으로 요청했다.",
    "LEAVE": "이 물품을 빼거나 남겨 달라고 했다.",
    "UNMENTIONED": "이 물품을 언급하지 않았거나 반환 대상으로 지정하지 않았다.",
}
NON_CATALOG = {
    "우산": ("우산",),
    "지갑": ("지갑",),
    "가방": ("가방",),
    "물병": ("물병", "텀블러"),
}


ITEM_ALIASES = {
    "badge": ("출입증", "사원증", "신분증"),
    **{item: tuple(data["aliases"]) for item, data in ONTOLOGY["items"].items()},
    **NON_CATALOG,
}


def question(instructions, criteria):
    return {"type": "choice", "instructions": instructions, "criteria": criteria}


def selected(answers, key, criteria):
    answer = answers.get(key, {})
    choice = answer.get("choice")
    if answer.get("abstain") or choice not in criteria:
        return None
    return choice


def make_interpreter(router):
    def interpret(context):
        transcript = context["transcript"]
        pending_offer = context.get("pending_offer")
        if pending_offer:
            state = {"서비스": SERVICE, "직전 질문": f"{pending_offer} 꺼내 드릴까요?",
                     "직원 응답": transcript}
            questions = {"answer": question("직전 질문에 대한 직원의 답을 고르세요.", CONFIRMATION)}
            answers = router.predict(state, questions, model="multilingual")["answers"]
            response = selected(answers, "answer", CONFIRMATION)
            if response != "NEW_REQUEST":
                return {"intent": response if response in {"YES", "NO"} else "UNKNOWN"}

        binary = {"YES": "그렇다", "NO": "아니다"}
        questions = {
            "action": question("직원의 주된 용건이나 필요한 물품의 용도를 고르세요.", INTENTS),
            "out": question("직원이 지금 외출을 시작하는가?", {
                "YES": "지금 외출한다", "NO": "외출을 시작하지 않는다"}),
            "back": question("직원이 외출을 마치고 복귀했는가?", {
                "YES": "외출 후 복귀했다", "NO": "외출 후 복귀한 것이 아니다"}),
        }
        answers = router.predict(transcript, questions, model="multilingual")["answers"]
        intent = selected(answers, "action", INTENTS) or "UNKNOWN"
        out = selected(answers, "out", binary)
        back = selected(answers, "back", binary)
        if out == "YES" and back == "NO":
            intent = "GO_OUT"
        elif back == "YES" and out == "NO":
            intent = "RESUME"
        elif out == "YES" and back == "YES":
            intent = "UNKNOWN"
        if intent in ONTOLOGY["purposes"]:
            return {"intent": "NEED", "need": intent}
        if intent not in {"RETURN", "GO_OUT", "CHECK_OUT"}:
            return {"intent": intent}

        # Only the utterance determines what was requested. Stock is checked afterward.
        questions = {"scope": question("직원이 명시한 물품 반환 범위를 고르세요.", SCOPES)}
        candidates = ITEM_ALIASES
        for item, aliases in candidates.items():
            label = ITEMS.get(item, item)
            questions[item] = question(f'{label} ({", ".join(aliases)})에 대한 요청은?', ITEM_CHOICES)

        answers = router.predict({"사용자 발화": transcript}, questions, model="multilingual")["answers"]
        scope = selected(answers, "scope", SCOPES)
        item_roles = {item: selected(answers, item, ITEM_CHOICES) for item in candidates}
        if scope is None or None in item_roles.values():
            return {"intent": "UNKNOWN"}
        return {
            "intent": intent,
            "scope": scope,
            "include": [item for item in ITEMS if item_roles.get(item) == "TAKE"],
            "exclude": [item for item in ITEMS if item_roles.get(item) == "LEAVE"],
            "unlisted_requested": [item for item in NON_CATALOG if item_roles.get(item) == "TAKE"],
        }

    return interpret
