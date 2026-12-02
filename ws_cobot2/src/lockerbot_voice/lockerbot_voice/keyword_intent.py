"""Offline keyword interpreter (no model). Same output shape as laya_intent / openai_intent.

Taken from scripts/lab_dialog.py keyword_intent() (PR #13) and extended with item names so the
whole ROS flow can be tested without Laya or an OpenAI key. Accuracy is far below Laya/GPT.
"""
import re

from .answers import mentioned_items, short_answer
from .decision import ITEMS, ONTOLOGY

NEED_WORDS = {
    "lip_care": ("입술",),
    "listen": ("음악", "노래", "통화"),
    "sweet": ("사탕", "달달", "단거", "간식"),
    "drive": ("운전", "차문", "차에"),
}


def keyword_interpreter(context):
    text = context["transcript"]
    line = re.sub(r"[^가-힣]", "", text)
    if context.get("pending_offer"):
        answer = short_answer(text)
        if answer:
            return {"intent": answer}
    if any(word in line for word in ("안했", "안해", "않", "할까", "했어야")):
        return {"intent": "UNKNOWN"}
    items = mentioned_items(text)
    excluded = [key for key in items if re.search(
        rf"{re.escape(ITEMS[key])}\s*(?:은|는)?\s*(?:빼|말고|주지\s*마|남겨)", text)]
    included = [key for key in items if key not in excluded]
    scope = "ONLY" if "만" in line and included else ("ALL" if any(
        word in line for word in ("나머지", "전부", "다줘", "모두")) else "DEFAULT")
    request = {"scope": scope, "include": included, "exclude": excluded, "unlisted_requested": []}
    if "퇴근" in line:
        return {"intent": "CHECK_OUT", **request}
    if any(word in line for word in ("복귀", "돌아왔", "외출갔다왔", "외출하고왔")):
        return {"intent": "RESUME"}
    if "출근" in line:
        return {"intent": "CHECK_IN"}
    if "외출" in line or "나갔다" in line or "나갈게" in line:
        return {"intent": "GO_OUT", **request}
    if included and any(word in line for word in ("줘", "주세요", "꺼내", "돌려")):
        return {"intent": "RETURN", **request}
    for need, words in NEED_WORDS.items():
        if need in ONTOLOGY["purposes"] and any(word in line for word in words):
            return {"intent": "NEED", "need": need}
    if line in {"왔어", "나왔어", "도착했어"}:
        return {"intent": "ARRIVAL"}
    return {"intent": "UNKNOWN"}

