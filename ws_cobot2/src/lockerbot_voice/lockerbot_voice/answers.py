"""Answer task_manager questions (DialogueContext) from one transcript.

YES/NO uses the same short-answer patterns as decision.decide() and scripts/lab_dialog.py first,
then (optionally) Laya's confirmation choice with the actual question text. ITEM_SELECTION matches
item names/aliases from the ontology against the candidate list.
"""
import re

from .decision import ITEMS
from .laya_intent import CONFIRMATION, ITEM_ALIASES, question, selected

YES_RE = re.compile(
    r"(?:(?:응|어|네|예|그래|좋아|맞아|그럼|당연하지)(?:요)?)*"
    r"(?:가져가(?:세요|도돼(?:요)?|줘|주세요)?|보관해(?:줘|주세요|도돼(?:요)?)?|맡길게(?:요)?|맡아(?:줘|주세요)?|"
    r"꺼내(?:줘|주세요)?|해줘|해주세요|부탁해(?:요)?|그렇게해(?:줘|주세요)?|"
    r"승인(?:할게(?:요)?|합니다|해요)?|수락(?:할게(?:요)?|합니다|해요)?|동의(?:할게(?:요)?|합니다|해요)?)"
    r"|(?:응|어|네|예|그래|좋아|맞아|그럼|당연하지)(?:요)?(?:줘|주세요)?"
    r"|(?:응|어|네|예|그래|좋아|맞아|그럼|당연하지)(?:요)?")
NO_RE = re.compile(
    r"(?:아니(?:요|야)?|아뇨|싫어(?:요)?|안돼(?:요)?|됐어(?:요)?|괜찮아(?:요)?|"
    r"하지마(?:세요)?|거절(?:할게(?:요)?|합니다|해요)?|거부(?:할게(?:요)?|합니다|해요)?|"
    r"안맡길(?:게|래)(?:요)?|보관하지마(?:세요)?)+")
# "네, 진행해 주세요" style: starts with a clear yes and adds no condition, negation or new request.
YES_START = re.compile(r"(?:네|예|응|어|그래|좋아|맞아)")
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


_DIGIT_HAS_FINAL = {"0": True, "1": True, "2": False, "3": True, "4": False,
                    "5": False, "6": True, "7": True, "8": True, "9": False}


def _has_final_consonant(text):
    last = (text or "").strip()[-1:]
    if not last:
        return False
    if "가" <= last <= "힣":
        return (ord(last) - 0xAC00) % 28 != 0
    return _DIGIT_HAS_FINAL.get(last, False)


def _with_topic(phrase):
    return f"{phrase}{'은' if _has_final_consonant(phrase) else '는'}"


def _join_korean_items(names):
    if len(names) <= 1:
        return names[0] if names else ""
    conj = "과" if _has_final_consonant(names[-2]) else "와"
    return f"{', '.join(names[:-1])}{conj} {names[-1]}"


_DEFAULT_LOCATION_LABELS = {
    "cabinet-top:temporary": "출입증 수납함",
    "drawer:main:level:1": "1층 서랍",
    "drawer:main:level:2": "2층 서랍",
    "temp:1": "임시 적치 공간",
    "tray:1": "반환 트레이",
}


def _location_label(location_id, raw_label=None, locations=None):
    loc = location_id or ""
    if raw_label and raw_label != loc:
        return raw_label
    mapped = (locations or {}).get(loc)
    if mapped and mapped != loc:
        return mapped
    if loc.startswith("badge-slot:"):
        return "출입증 수납함"
    if loc in _DEFAULT_LOCATION_LABELS:
        return _DEFAULT_LOCATION_LABELS[loc]
    return raw_label or loc or "보관함"


def _location_rank(location_id, label):
    loc = location_id or ""
    if loc == "cabinet-top:temporary" or loc.startswith("badge-slot:") or label == "출입증 수납함":
        return 0
    if loc == "drawer:main:level:1" or "1층" in label:
        return 1
    if loc == "drawer:main:level:2" or "2층" in label:
        return 2
    if loc == "tray:1" or "트레이" in label:
        return 3
    return 4


_ITEM_ORDER = {k: idx for idx, k in enumerate(ITEMS)}


def _display_item_name(row, catalog_names=ITEMS):
    kind = row.get("kind")
    raw_name = row.get("name") or ""
    is_raw_ascii_id = any(ch.isascii() and ch.isalpha() for ch in raw_name)
    if kind in catalog_names and (not raw_name or is_raw_ascii_id):
        return catalog_names[kind]
    return raw_name or catalog_names.get(kind, kind or "물품")


def format_stored_locations(rows, locations=None, catalog_names=ITEMS):
    """Describe stored items naturally grouped by location without parenthetical dumps."""
    if not rows:
        return "현재 보관 중인 물품이 없어요."
    grouped = {}
    for index, row in enumerate(rows):
        loc_id = row.get("location") or ""
        label = _location_label(loc_id, row.get("loc_label"), locations)
        kind = row.get("kind")
        name = _display_item_name(row, catalog_names)
        entry = grouped.setdefault(label, {"rank": (_location_rank(loc_id, label), index), "items": {}})
        entry["items"].setdefault(name, (_ITEM_ORDER.get(kind, len(_ITEM_ORDER)), index))
    ordered = sorted(grouped.items(), key=lambda pair: pair[1]["rank"])
    names_of = lambda entry: [n for n, _ in sorted(entry["items"].items(), key=lambda kv: kv[1])]
    if len(ordered) == 1:
        label, entry = ordered[0]
        return f"{_with_topic(_join_korean_items(names_of(entry)))} {label}에 보관 중이에요."
    clauses = []
    for pos, (label, entry) in enumerate(ordered):
        subject = _with_topic(_join_korean_items(names_of(entry)))
        if pos == 0:
            clauses.append(f"{subject} {label}에 있고")
        elif pos < len(ordered) - 1:
            clauses.append(f"{subject} {label}에")
        else:
            clauses.append(f"{subject} {label}에 보관 중이에요.")
    return ", ".join(clauses)


def format_item_location_query(rows, kinds, catalog_names=ITEMS, locations=None, *, tray_kinds=()):
    """Describe requested items' storage locations and note any items on tray or not currently stored."""
    by_kind = {row.get("kind"): row for row in rows if row.get("kind")}
    tray_set = set(tray_kinds)
    ordered = list(dict.fromkeys(kinds))
    found_rows = [by_kind[k] for k in ordered if k in by_kind]
    on_tray = [k for k in ordered if k not in by_kind and k in tray_set]
    missing = [k for k in ordered if k not in by_kind and k not in tray_set]
    parts = []
    if found_rows:
        parts.append(format_stored_locations(found_rows, locations, catalog_names))
    if on_tray:
        names = [catalog_names.get(k, k) for k in on_tray]
        parts.append(f"{_with_topic(_join_korean_items(names))} 현재 반환 트레이에 놓여 있어요.")
    if missing:
        names = [catalog_names.get(k, k) for k in missing]
        verb = "보관 중이 아니에요."
        parts.append(f"{_with_topic(_join_korean_items(names))} 현재 {verb}")
    return " ".join(parts) if parts else "현재 보관 중인 물품이 없어요."
