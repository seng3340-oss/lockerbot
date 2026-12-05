"""Apply LockerBot custody policy to structured voice interpretations."""
import json
import re
from dataclasses import dataclass

from .resources import config_path

ONTOLOGY = json.loads(config_path("ontology.json").read_text(encoding="utf-8"))
EMPLOYEE = "유지환"
ITEMS = {"badge": "출입증", **{key: item["name"] for key, item in ONTOLOGY["items"].items()}}
STATES = {"OFF_DUTY": "퇴근 상태", "AT_WORK": "출근 중", "OUTSIDE": "외출 중"}
MISSING = "요청하신 물품 중 현재 보관 중이지 않은 물품이 있어요."


@dataclass(frozen=True)
class World:
    attendance: str
    stored: tuple[str, ...]

    @classmethod
    def from_message(cls, data):
        attendance, stored = data.get("attendance"), data.get("stored")
        if not isinstance(attendance, str) or attendance not in STATES:
            raise ValueError("근무 상태가 올바르지 않아요.")
        if not isinstance(stored, list) or any(
            not isinstance(item, str) or item not in ITEMS for item in stored
        ):
            raise ValueError("보관 물품 목록이 올바르지 않아요.")
        return cls(attendance, tuple(item for item in ITEMS if item in stored))


INTENTS = ("CHECK_IN", "RESUME", "ARRIVAL", "GO_OUT", "CHECK_OUT", "RETURN",
           "NEED", "YES", "NO", "UNKNOWN")
SCOPES = ("DEFAULT", "ONLY", "ALL", "NONE")


def decide(transcript, world, pending, interpret, use_model_for_confirmation=False):
    short = re.sub(r"[\s,.!?]", "", transcript)
    if pending and not use_model_for_confirmation and re.fullmatch(
        r"(?:(?:응|어|네|예|그래|좋아)(?:요)?)?(?:꺼내줘|꺼내주세요|꺼내|줘|주세요|가져다줘|가져다주세요|부탁해|부탁해요)?",
        short,
    ) and short:
        return apply(world, {"action": "YES"}, pending)
    if pending and not use_model_for_confirmation and short in {"아니", "아니요", "아니됐어", "됐어", "괜찮아"}:
        return apply(world, {"action": "NO"}, pending)

    parsed = interpret({
        "transcript": transcript,
        "world": {"employee": EMPLOYEE, "attendance": world.attendance, "stored": list(world.stored)},
        "catalog": ITEMS,
        "ontology": ONTOLOGY,
        "pending_offer": ITEMS.get(pending),
    })
    action = parsed["intent"]
    if action not in INTENTS or (action in {"YES", "NO"} and not pending):
        action = "UNKNOWN"
    include = set(parsed.get("include", []))
    exclude = set(parsed.get("exclude", []))
    decision = {
        "action": action,
        "scope": parsed.get("scope", "DEFAULT"),
        "need": parsed.get("need"),
        "outside": "YES" if parsed.get("unlisted_requested") else "NO",
    }
    for item in ITEMS:
        if item in include and item in exclude:
            decision[item] = "CONFLICT"
        elif item in include:
            decision[item] = "TAKE"
        elif item in exclude:
            decision[item] = "LEAVE"
    return apply(world, decision, pending)


def result(action, reply, items=(), pending=None):
    return {"action": action, "reply": reply, "items": list(items), "pending": pending}


def apply(world, decision, pending=None):
    action = decision["action"]
    stored = set(world.stored)
    scope = decision.get("scope", "DEFAULT")
    if action == "UNKNOWN":
        return result("ASK", "어떤 용건인지 다시 말씀해 주세요.", pending=pending)
    if action == "YES" and pending in stored:
        return result("RETURN", f"{ITEMS[pending]} 반환을 진행할게요.", [pending])
    if action == "YES":
        return result("UNAVAILABLE", MISSING)
    if action == "NO" and pending:
        return result("CANCEL", "알겠어요. 물품은 그대로 보관할게요.")
    if action == "ARRIVAL":
        action = {"OFF_DUTY": "CHECK_IN", "OUTSIDE": "RESUME", "AT_WORK": "ASK"}[world.attendance]
    if action == "ASK" or (action == "CHECK_IN" and world.attendance != "OFF_DUTY"):
        return result("ASK", "이미 출근 중이거나 출근할 상태가 아니에요. 어떤 용건인가요?")
    if action == "CHECK_IN":
        return result(action, "출입증을 보여 주세요.")
    if action == "RESUME":
        if world.attendance != "OUTSIDE":
            return result("ASK", "외출 기록이 없어요. 어떤 용건인지 확인해 주세요.")
        return result(action, "복귀를 확인했어요. 다시 맡길 물품을 트레이에 놓아 주세요.")
    if action in {"GO_OUT", "CHECK_OUT"} and world.attendance != "AT_WORK":
        return result("ASK", "현재 출근 중 상태가 아니에요. 근무 상태를 확인해 주세요.")
    offer = None
    need = decision.get("need")
    if action == "NEED" or (action in {"GO_OUT", "CHECK_OUT"} and need):
        appropriate = [key for key, item in ONTOLOGY["items"].items()
                       if item["purpose"] == need]
        offer = next((key for key in appropriate if key in stored), None)
        if action == "NEED":
            if not appropriate:
                return result("ASK", "어떤 물품이 필요하세요?")
            if offer is None:
                return result("UNAVAILABLE", MISSING)
            return result("PROPOSE", f"맡겨 두신 {ITEMS[offer]}, 꺼내 드릴까요?", pending=offer)

    if any(decision.get(key) == "CONFLICT" for key in ITEMS):
        return result("ASK", "같은 물품을 달라는 요청과 빼 달라는 요청이 있어요. 다시 말씀해 주세요.")
    take = {item for item in ITEMS if decision.get(item) == "TAKE"}
    leave = {item for item in ITEMS if decision.get(item) == "LEAVE"}
    outside = decision.get("outside") == "YES"
    if (scope == "ONLY" or action == "RETURN") and not take and not outside and scope != "ALL":
        return result("ASK", "어떤 물품을 돌려드릴까요?")
    # Fix: when scope=="ALL" AND explicit include items are present (e.g., "A 빼고 B,C만 줘" mis-tagged as ALL),
    # honor explicit `take` instead of silently leaking every other stored item.
    return_all = (scope == "ALL" and not take) or (scope == "DEFAULT" and action == "CHECK_OUT" and not take)
    selected = ((stored if return_all else take) - leave) & stored
    if scope == "NONE":
        selected.clear()

    messages = []
    missing = take - stored
    if action in {"GO_OUT", "RETURN"}:
        missing.discard("badge")
        selected.discard("badge")
        if "badge" in take:
            messages.append("출입증은 퇴근할 때 돌려드릴게요.")
    if missing or outside or (need and action in {"GO_OUT", "CHECK_OUT"} and offer is None):
        messages.append(MISSING)
    if action == "CHECK_OUT":
        if "badge" not in stored:
            return result("HOLD", "출입증 보관 기록을 확인할 수 없어 퇴근 처리를 보류할게요.")
        if "badge" in leave:
            messages.append("퇴근할 때는 출입증을 꼭 돌려드려야 해요.")
        selected.add("badge")

    items = [item for item in ITEMS if item in selected]
    if items:
        names = ", ".join(ITEMS[item] for item in items)
        messages.append(f"다음 물품의 반환을 진행할게요. {names}.")
    if offer and offer not in selected:
        messages.append(f"맡겨 두신 {ITEMS[offer]}, 꺼내 드릴까요?")
    elif not messages:
        messages.append("반환할 물품 없이 외출 처리를 진행할게요." if action == "GO_OUT"
                        else "현재 반환할 수 있는 물품이 없어요.")
    return result(action, " ".join(messages), items, pending=offer if offer not in selected else None)
