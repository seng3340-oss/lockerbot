"""Korean Jamo (Phonetic) Fuzzy Explorer & ASR Error Candidate Generator.

Inspired by HyPoradise (NeurIPS 2023) / GenSEC (IEEE SLT 2024) + OntoPlan Semantic Explorer:
  - Decomposes Hangul into Choseong/Jungseong/Jongseong Jamo with Korean pronunciation normalization
    (7-coda neutralization, fortis/aspirated proximity, common ASR vowel confusions: 차키/찾기, 줘/조,
    립밤/리밤, 사탕캔/사탄캔, 이어폰/이여폰).
  - Never removes stored items from GPT's schema; generates high-recall phonetic & ontology hints.
"""
from __future__ import annotations

import re
from typing import Any

from .decision import ITEMS, ONTOLOGY

CHOSEONG = (
    "ㄱ", "ㄲ", "ㄴ", "ㄷ", "ㄸ", "ㄹ", "ㅁ", "ㅂ", "ㅃ",
    "ㅅ", "ㅆ", "ㅇ", "ㅈ", "ㅉ", "ㅊ", "ㅋ", "ㅌ", "ㅍ", "ㅎ",
)
JUNGSEONG = (
    "ㅏ", "ㅐ", "ㅑ", "ㅒ", "ㅓ", "ㅔ", "ㅕ", "ㅖ", "ㅗ", "ㅘ", "ㅙ",
    "ㅚ", "ㅛ", "ㅜ", "ㅝ", "ㅞ", "ㅟ", "ㅠ", "ㅡ", "ㅢ", "ㅣ",
)
JONGSEONG = (
    "", "ㄱ", "ㄲ", "ㄳ", "ㄴ", "ㄵ", "ㄶ", "ㄷ", "ㄹ", "ㄺ", "ㄻ", "ㄼ",
    "ㄽ", "ㄾ", "ㄿ", "ㅀ", "ㅁ", "ㅂ", "ㅄ", "ㅅ", "ㅆ", "ㅇ", "ㅈ", "ㅊ",
    "ㅋ", "ㅌ", "ㅍ", "ㅎ",
)

CODA_NEUTRAL = {
    "ㄲ": "ㄱ", "ㅋ": "ㄱ", "ㄳ": "ㄱ", "ㄺ": "ㄱ",
    "ㅅ": "ㄷ", "ㅆ": "ㄷ", "ㅈ": "ㄷ", "ㅊ": "ㄷ", "ㅌ": "ㄷ", "ㅎ": "ㄷ",
    "ㅍ": "ㅂ", "ㅄ": "ㅂ", "ㄼ": "ㅂ", "ㄿ": "ㅂ",
    "ㄵ": "ㄴ", "ㄶ": "ㄴ",
    "ㄻ": "ㅁ",
    "ㄽ": "ㄹ", "ㄾ": "ㄹ", "ㅀ": "ㄹ",
}

SIMILAR_GROUPS = [
    {"ㄱ", "ㄲ", "ㅋ"},
    {"ㄷ", "ㄸ", "ㅌ"},
    {"ㅂ", "ㅃ", "ㅍ"},
    {"ㅅ", "ㅆ"},
    {"ㅈ", "ㅉ", "ㅊ"},
    {"ㄴ", "ㄹ", "ㅇ"},
    {"ㅁ", "ㅂ"},
    {"ㅏ", "ㅑ", "ㅓ"},
    {"ㅐ", "ㅔ", "ㅒ", "ㅖ"},
    {"ㅗ", "ㅜ", "ㅝ", "ㅘ", "ㅚ"},
    {"ㅡ", "ㅓ", "ㅜ"},
    {"ㅣ", "ㅢ", "ㅟ"},
]

DOMAIN_VERBS = {
    "줘": ("줘", "조", "주", "저"),
    "꺼내줘": ("꺼내줘", "꺼내조", "건내줘", "꺼네줘", "꺼내 주"),
    "빼고": ("빼고", "배고", "빼구", "페고"),
    "말고": ("말고", "말구", "마고"),
    "퇴근": ("퇴근", "테근", "퇴군", "되근"),
    "출근": ("출근", "출군", "충근"),
    "외출": ("외출", "웨출", "에출", "외줄"),
    "복귀": ("복귀", "복기", "복구", "복위"),
}

STOP_SPANS = {"있어", "없어", "해요", "할게", "주세요", "에서", "으로", "하고", "이랑", "나머지", "전부", "모두"}

DEFAULT_LEXICON: dict[str, dict[str, Any]] = {
    "badge": {
        "kind": "badge",
        "name": "출입증",
        "aliases": ["출입증", "사원증", "신분증", "출입카드", "사원카드", "카드"],
        "purpose": None,
    },
    **{
        k: {
            "kind": k,
            "name": v["name"],
            "aliases": sorted({v["name"], *v.get("aliases", [])}, key=len, reverse=True),
            "purpose": v.get("purpose"),
        }
        for k, v in ONTOLOGY["items"].items()
    },
}

DEFAULT_PURPOSE_CUES = {
    "lip_care": {"purpose": "lip_care", "description": ONTOLOGY["purposes"]["lip_care"],
                 "cues": ["입술", "건조", "텄", "보습", "갈라", "말랐"]},
    "listen": {"purpose": "listen", "description": ONTOLOGY["purposes"]["listen"],
               "cues": ["음악", "노래", "통화", "전화", "회의", "미팅", "듣고"]},
    "sweet": {"purpose": "sweet", "description": ONTOLOGY["purposes"]["sweet"],
              "cues": ["당 떨어", "당 보충", "단 게", "단 거", "간식", "달달", "졸려", "피곤"]},
    "drive": {"purpose": "drive", "description": ONTOLOGY["purposes"]["drive"],
              "cues": ["운전", "차 문", "차에", "차 가지러", "주차장", "시동", "외근"]},
}


def to_jamo(text: str) -> str:
    """Convert Hangul string to pronunciation-normalized Jamo sequence."""
    out: list[str] = []
    compact = re.sub(r"[^가-힣a-zA-Z0-9]", "", text).lower()
    syllables: list[tuple[str, ...]] = []
    for ch in compact:
        code = ord(ch)
        if 0xAC00 <= code <= 0xD7A3:
            offset = code - 0xAC00
            syllables.append((
                CHOSEONG[offset // 588],
                JUNGSEONG[(offset % 588) // 28],
                JONGSEONG[offset % 28],
            ))
        else:
            syllables.append((ch,))

    for idx, syl in enumerate(syllables):
        if len(syl) == 1:
            out.append(syl[0])
            continue
        cho, jung, jong = syl
        out.append(cho)
        out.append(jung)
        if jong:
            next_cho = syllables[idx + 1][0] if idx + 1 < len(syllables) and len(syllables[idx + 1]) == 3 else ""
            norm_jong = CODA_NEUTRAL.get(jong, jong)
            if norm_jong == "ㄷ" and next_cho in ("ㄱ", "ㄲ", "ㅋ"):
                continue
            if norm_jong == "ㄱ" and next_cho in ("ㄱ", "ㄲ", "ㅋ"):
                continue
            if norm_jong == "ㅂ" and next_cho in ("ㅂ", "ㅃ", "ㅍ"):
                continue
            if norm_jong == "ㅎ" and next_cho in ("ㄱ", "ㄷ", "ㅂ", "ㅈ"):
                continue
            out.append(norm_jong)
    return "".join(out)


def _sub_cost(a: str, b: str) -> float:
    if a == b:
        return 0.0
    for grp in SIMILAR_GROUPS:
        if a in grp and b in grp:
            return 0.30
    return 1.0


def phonetic_similarity(a: str, b: str) -> float:
    """Weighted Jamo Levenshtein similarity in [0.0, 1.0]."""
    ja, jb = to_jamo(a), to_jamo(b)
    if not ja or not jb:
        return 0.0
    if ja == jb:
        return 1.0
    m, n = len(ja), len(jb)
    dp = [[0.0] * (n + 1) for _ in range(m + 1)]
    for i in range(1, m + 1):
        dp[i][0] = float(i)
    for j in range(1, n + 1):
        dp[0][j] = float(j)
    for i in range(1, m + 1):
        for j in range(1, n + 1):
            cost = _sub_cost(ja[i - 1], jb[j - 1])
            dp[i][j] = min(dp[i - 1][j] + 0.9, dp[i][j - 1] + 0.9, dp[i - 1][j - 1] + cost)
    return max(0.0, round(1.0 - dp[m][n] / max(m, n), 3))


def explore_phonetic_and_ontology(
    text: str,
    world_ctx: dict[str, Any] | None = None,
    min_phonetic_score: float = 0.72,
) -> dict[str, Any]:
    """Produce high-recall phonetic ASR typo candidates + ontology hints grounded in World State.

    Works seamlessly with either full RDF `world.rich_context(user)` or fallback `ontology.json`.
    """
    ctx = world_ctx or {}
    lexicon = ctx.get("lexicon") or DEFAULT_LEXICON
    purposes = ctx.get("purposes") or DEFAULT_PURPOSE_CUES
    situations = ctx.get("situations") or {}
    stored_items = list(ctx.get("stored_items") or [])
    stored_kinds = {r["kind"] for r in stored_items if r.get("kind")}
    compact_text = re.sub(r"\s+", "", text)

    exact_matches: list[dict[str, Any]] = []
    matched_kinds_exact: set[str] = set()
    for kind, info in lexicon.items():
        for alias in info["aliases"]:
            alias_c = alias.replace(" ", "")
            if len(alias_c) >= 2 and alias_c in compact_text:
                matched_kinds_exact.add(kind)
                exact_matches.append({
                    "kind": kind,
                    "name": info["name"],
                    "matched_alias": alias,
                    "stored": kind in stored_kinds if stored_kinds else True,
                })
                break

    tokens = [re.sub(r"[^가-힣a-zA-Z0-9]", "", tok) for tok in re.split(r"[\s,.!?]+", text)]
    tokens = [t for t in tokens if len(t) >= 2]
    spans: list[str] = []
    seen_spans: set[str] = set()
    for tok in tokens:
        for length in (2, 3, 4):
            if len(tok) >= length:
                for cand in (tok[:length], tok[-length:]):
                    if cand not in seen_spans and cand not in STOP_SPANS:
                        seen_spans.add(cand)
                        spans.append(cand)

    phonetic_matches: list[dict[str, Any]] = []
    for kind, info in lexicon.items():
        if kind in matched_kinds_exact:
            continue
        best = None
        for span in spans:
            if any(span == a.replace(" ", "") for k2, i2 in lexicon.items() if k2 != kind for a in i2["aliases"]):
                continue
            for alias in info["aliases"]:
                alias_c = alias.replace(" ", "")
                if len(alias_c) < 2 or abs(len(span) - len(alias_c)) > 1:
                    continue
                sim = phonetic_similarity(span, alias_c)
                if sim >= min_phonetic_score and (best is None or sim > best["score"]):
                    best = {
                        "span": span,
                        "candidate_alias": alias,
                        "kind": kind,
                        "name": info["name"],
                        "score": sim,
                        "stored": kind in stored_kinds if stored_kinds else True,
                    }
        if best:
            phonetic_matches.append(best)

    phonetic_matches.sort(key=lambda x: (x["stored"], x["score"]), reverse=True)

    verb_hints: list[dict[str, Any]] = []
    raw_tokens = [re.sub(r"[^가-힣]", "", t) for t in text.split() if re.sub(r"[^가-힣]", "", t)]
    for canonical, variants in DOMAIN_VERBS.items():
        for tok in raw_tokens:
            if tok == canonical:
                continue
            if tok in variants or (len(tok) >= 2 and phonetic_similarity(tok, canonical) >= 0.80):
                verb_hints.append({"heard": tok, "canonical": canonical, "score": phonetic_similarity(tok, canonical)})
                break

    purpose_hints = []
    for pkey, pinfo in purposes.items():
        matched_cues = [c for c in pinfo.get("cues", []) if c.replace(" ", "") in compact_text]
        if matched_cues:
            matching_kinds = [k for k, v in ONTOLOGY["items"].items() if v.get("purpose") == pkey]
            purpose_hints.append({
                "purpose": pkey,
                "description": pinfo.get("description", ""),
                "matched_cues": matched_cues,
                "inferred_kinds": matching_kinds,
            })

    situation_hints = []
    for skey, sinfo in situations.items():
        matched_cues = [c for c in sinfo.get("cues", []) if c.replace(" ", "") in compact_text]
        if matched_cues:
            situation_hints.append({
                "situation": skey,
                "label": sinfo.get("label", skey),
                "matched_cues": matched_cues,
            })

    return {
        "user": ctx.get("user") or "",
        "attendance": ctx.get("attendance") or "UNKNOWN",
        "stored_items": stored_items,
        "exact_item_matches": exact_matches,
        "phonetic_item_candidates": phonetic_matches,
        "verb_typo_hints": verb_hints,
        "purpose_hints": purpose_hints,
        "situation_hints": situation_hints,
    }
