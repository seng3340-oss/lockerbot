"""Answer task_manager questions (DialogueContext) from one transcript.

YES/NO uses the same short-answer patterns as decision.decide() and scripts/lab_dialog.py first,
then (optionally) Laya's confirmation choice with the actual question text. ITEM_SELECTION matches
item names/aliases from the ontology against the candidate list.
"""
import re

from .decision import ITEMS
from .laya_intent import CONFIRMATION, ITEM_ALIASES, question, selected

YES_RE = re.compile(
    r"(?:(?:응|어|네|예|그래|좋아|맞아|그럼|당연하지)(?:요)?)+"
    r"(?:가져가(?:세요|도돼(?:요)?)?|꺼내(?:줘|주세요)?|줘|주세요|해줘|해주세요|부탁해(?:요)?|그렇게해(?:줘|주세요)?)?"
    r"|가져가(?:세요|도돼(?:요)?)|그렇게해(?:줘|주세요)?|부탁해(?:요)?")
NO_RE = re.compile(r"(?:아니(?:요|야)?|아뇨|싫어(?:요)?|안돼(?:요)?|됐어(?:요)?|괜찮아(?:요)?|하지마(?:세요)?)+")
# "네, 진행해 주세요" style: starts with a clear yes and adds no condition, negation or new request.
YES_START = re.compile(r"(?:네|예|응|그래|좋아|맞아)")
NOT_PLAIN = re.compile(r"아니|안|않|말고|싫|근데|대신|만|빼|잠깐|글쎄")


def short_answer(transcript):
    line = re.sub(r"[^가-힣]", "", transcript)
    if not line:
        return None
    if NO_RE.fullmatch(line):
        return "NO"
    if YES_RE.fullmatch(line):
        return "YES"
    if YES_START.match(line) and not NOT_PLAIN.search(line) and len(line) <= 12:
        return "YES"
    return None


def judge_yes_no(transcript, prompt="", router=None):
    """'YES', 'NO' or None (unclear)."""
    answer = short_answer(transcript)
    if answer or router is None:
        return answer
    state = {"직전 질문": prompt or "진행할까요?", "직원 응답": transcript}
    answers = router.predict(state, {"answer": question("직전 질문에 대한 직원의 답을 고르세요.",
                                                         CONFIRMATION)}, model="multilingual")["answers"]
    choice = selected(answers, "answer", CONFIRMATION)
    return choice if choice in {"YES", "NO"} else None


def mentioned_items(transcript):
    """Catalog keys whose name or alias appears in the transcript, in catalog order."""
    line = re.sub(r"\s", "", transcript)
    return [key for key in ITEMS
            if any(re.sub(r"\s", "", alias) in line for alias in ITEM_ALIASES.get(key, (ITEMS[key],)))]


def select_items(transcript, candidates, id_map):
    """Candidate DB item IDs named in the transcript (ITEM_SELECTION answer)."""
    wanted = {id_map.get(key, key) for key in mentioned_items(transcript)}
    return [item_id for item_id in candidates if item_id in wanted]
