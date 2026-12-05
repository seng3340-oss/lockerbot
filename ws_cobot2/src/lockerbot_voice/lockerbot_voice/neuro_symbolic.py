"""Neuro-Symbolic GPT-4o CoT Formalizer + Symbolic Set Verifier + KnowNo Uncertainty Gate.

Replaces error-prone flat {scope, include, exclude} prompting and removes Laya completely:
  1. HyPoradise / GenSEC Generative ASR Error Correction grounded in Korean Jamo candidates + World State.
  2. Chain-of-Thought clause decomposition (`reasoning`) inside strict Structured Outputs.
  3. Exclusive Set Algebra (`INCLUDE_ONLY`, `EXCLUDE_FROM_ALL`, `ALL`, `NONE`, `TASK_DEFAULT`)
     eliminating polarity inversions ("A와 B만 줘" -> "C와 D") and CHECK_OUT leakage bugs.
  4. Deterministic Symbolic Set Verifier (+ 1-shot Self-Repair on contradiction).
  5. KnowNo Uncertainty Gate (confirm with user when low confidence or significant ASR correction).
  6. Integrated natural Korean `reply_tts` generated in the same single API call.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import re
from typing import Any

from . import goals as G
from .decision import ITEMS, ONTOLOGY
from .phonetic import explore_phonetic_and_ontology

ITEM_KINDS = list(ITEMS.keys())
PURPOSES = list(ONTOLOGY["purposes"].keys())
SITUATIONS = ["driving_out", "dry_weather", "focus_audio", "energy_boost"]
ROUTES = ["TASK", "OFFER", "QUERY", "ASK_USER", "CANCEL", "CONFIRM_YES", "CONFIRM_NO"]
MACROS = ["CHECK_IN", "RESUME", "ARRIVAL", "GO_OUT", "CHECK_OUT"]
SELECTION_MODES = ["INCLUDE_ONLY", "EXCLUDE_FROM_ALL", "ALL", "NONE", "TASK_DEFAULT"]
QUERY_TYPES = ["NONE", "ITEM_LOCATION", "STORED_LIST", "ATTENDANCE", "DRAWER_CONTENTS"]

ONLY_MARKER_RE = re.compile(r"[가-힣]+만(?:\s|$|[,.!?])")
EXCLUDE_ALL_RE = re.compile(r"(?:빼고|말고|제외하고)\s*(?:나머지|전부|다|모두)")

SYSTEM_PROMPT = """당신은 직원 개인 물품 보관 협동로봇 LockerBot의 뉴로-심볼릭(Neuro-Symbolic) 발화 형식화기(Formalizer)입니다.
입력 JSON에는 사용자의 음성 인식 결과(transcript), 현재 월드 상태(world: 근무상태·보관 물품·서랍 위치), 한국어 발음 유사도 후보(phonetic_candidates), 온톨로지 용도/상황 힌트(ontology_hints), 직전 확인/제안 질문(pending)이 제공됩니다.

반드시 다음 4단계 사고 순서로 분석하여 JSON을 출력하세요:

[1단계: STT 오인식 교정 (Generative Error Correction)]
- transcript에 음성 인식 오타가 있는지 발음(자모 유사도)과 보관 물품(world.stored_items)을 대조해 판단하세요.
- 대표 오인식 예: "찾기/차끼/착기"→"차키"(car_key), "조/저"→"줘", "리밤/입밤/립밥"→"립밤"(lip), "에어팥/이여폰"→"이어폰"(earphone), "사탄캔/사탕켄"→"사탕캔"(candy_can), "출입중/사원중"→"출입증"(badge), "테근"→"퇴근", "웨출"→"외출".
- 실제로 오타를 교정했다면 asr_corrected=true, asr_corrections에 기록하고 repaired_utterance에 복원된 문장을 쓰세요.
- 전혀 관련 없는 물품("우산", "지갑", "텀블러" 등)은 억지로 등록 물품으로 바꾸지 말고 unlisted_items에 넣으세요.

[2단계: 절 단위 논리 분해 (reasoning)]
- 한국어 대조·제외·한정 표현을 반드시 절 단위로 쪼개어 reasoning에 짧게 적으세요.
- "A 말고 B 줘", "A, B 빼고 C만 줘", "A랑 B만 줘", "퇴근할게 A랑 B만 줘"에서 포함과 제외가 절대 뒤집히지 않게 확인하세요.
- 정정("립밤 줘, 아니 차키만 줘")은 마지막으로 확정한 조건만 따르세요.

[3단계: 배타적 집합 연산 모드(selection_mode) 결정 — 가장 중요!]
오직 하나의 명확한 집합 모드만 고르세요:
1. INCLUDE_ONLY: 사용자가 지정한 물품(target_items)만 꺼내야 할 때!
   - 예: "차키랑 립밤만 줘" → selection_mode=INCLUDE_ONLY, target_items=[car_key, lip]
   - 예: "퇴근할게 차키랑 립밤만 줘" → task_macro=CHECK_OUT, selection_mode=INCLUDE_ONLY, target_items=[car_key, lip]
   - 예: "이어폰이랑 사탕캔 빼고 립밤만 줘" → selection_mode=INCLUDE_ONLY, target_items=[lip]
   - 예: "차키 말고 에어팟 가져다줘" → selection_mode=INCLUDE_ONLY, target_items=[earphone]
   - 예: "외출할게 차키 줘" → task_macro=GO_OUT, selection_mode=INCLUDE_ONLY, target_items=[car_key]
2. EXCLUDE_FROM_ALL: 보관 중인 전체 개인 물품에서 target_items만 빼고 나머지를 전부 꺼낼 때!
   - 예: "립밤 빼고 나머지 다 줘" → selection_mode=EXCLUDE_FROM_ALL, target_items=[lip]
   - 예: "퇴근할게 사탕캔은 두고 갈게" → task_macro=CHECK_OUT, selection_mode=EXCLUDE_FROM_ALL, target_items=[candy_can]
   ※ EXCLUDE_FROM_ALL일 때 target_items에는 **제외할(빼고 둘) 물품**만 넣으세요!
3. ALL: 보관 중인 개인 물품 전부를 꺼낼 때 ("내 물건 다 줘", "전부 꺼내줘"). target_items=[].
4. NONE: 개인 물품을 하나도 꺼내지 않을 때 ("물건은 다 두고 외출할게"). target_items=[].
5. TASK_DEFAULT: 물품 범위를 언급하지 않은 순수 근태 요청 ("출근할게", "퇴근할게요", "외출할게", "복귀했어", "나 왔어"). target_items=[].

[라우트 & 확인 규칙]
- route:
  - TASK: 실행 가능한 작업 요청 ("차에 좀 갔다 올게" = task_macro: GO_OUT, selection_mode: INCLUDE_ONLY, target_items: [car_key]).
  - OFFER: 물품 이름 없이 상태/필요/상황만 말함 ("입술이 건조해", "당 떨어져", "노래 듣고 싶어", "회의 들어가야 해").
    → need_purpose와 situation을 채우고 추천 물품을 target_items에 넣으세요.
  - QUERY: 보관 위치·보관 목록·서랍 내용·근무 상태 질문 ("내 차키 어디 있어?", "내가 뭐 맡겼지?", "1층 서랍에 뭐 있어?").
    ("립밤 꺼내 줄 수 있어?" 같은 부탁형 의문문은 QUERY가 아니라 TASK!)
  - ASK_USER: 대상/용건이 너무 모호해서 결정 불가할 때.
  - CANCEL: 작업 취소/중단 요청.
  - CONFIRM_YES / CONFIRM_NO: pending(직전 질문)이 존재하고 그에 대한 단순 수락/거절일 때만 사용. (새 물품 조건이 있으면 새로운 TASK!)
- confidence (0.0~1.0): 의도와 STT 복원이 확실하면 0.90~1.0, 애매하거나 오타가 심하면 0.50~0.80.
- reply_tts: 로봇이 사용자에게 말할 자연스러운 한국어 1~2문장(존댓말).
"""

REPAIR_ADDENDUM = """

[기호 검증기/플래너 재시도(Repair)]
이전 출력(previous_output)이 기호 검증기 또는 계획기에서 실패했습니다(diagnosis).
원래 사용자 발화(transcript)와 diagnosis를 참고해 논리 모순을 고치거나, 불가능하면 route=ASK_USER로 바꾸고 reply_tts에 이유를 쉬운 한국어 1문장으로 설명해 주세요.
"""


def build_schema() -> dict[str, Any]:
    enum = lambda vals: {"type": "string", "enum": list(vals)}
    return {
        "type": "json_schema",
        "name": "lockerbot_neuro_symbolic",
        "strict": True,
        "schema": {
            "type": "object",
            "additionalProperties": False,
            "required": [
                "repaired_utterance",
                "asr_corrected",
                "asr_corrections",
                "reasoning",
                "route",
                "task_macro",
                "selection_mode",
                "target_items",
                "query_type",
                "query_items",
                "need_purpose",
                "situation",
                "unlisted_items",
                "confidence",
                "ambiguity_reason",
                "reply_tts",
            ],
            "properties": {
                "repaired_utterance": {"type": "string"},
                "asr_corrected": {"type": "boolean"},
                "asr_corrections": {
                    "type": "array",
                    "items": {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["heard", "corrected", "reason"],
                        "properties": {
                            "heard": {"type": "string"},
                            "corrected": {"type": "string"},
                            "reason": {"type": "string"},
                        },
                    },
                },
                "reasoning": {"type": "string"},
                "route": enum(ROUTES),
                "task_macro": {"anyOf": [enum(MACROS), {"type": "null"}]},
                "selection_mode": enum(SELECTION_MODES),
                "target_items": {"type": "array", "items": enum(ITEM_KINDS)},
                "query_type": enum(QUERY_TYPES),
                "query_items": {"type": "array", "items": enum(ITEM_KINDS)},
                "need_purpose": {"anyOf": [enum(PURPOSES), {"type": "null"}]},
                "situation": {"anyOf": [enum(SITUATIONS), {"type": "null"}]},
                "unlisted_items": {"type": "array", "items": {"type": "string"}},
                "confidence": {"type": "number"},
                "ambiguity_reason": {"anyOf": [{"type": "string"}, {"type": "null"}]},
                "reply_tts": {"type": "string"},
            },
        },
    }


def _with_obj(name: str) -> str:
    last = name[-1:] if name else ""
    has_final = "가" <= last <= "힣" and (ord(last) - 0xAC00) % 28 != 0
    return f"{name}{'을' if has_final else '를'}"


def verify_formalization(out: dict[str, Any]) -> list[dict[str, Any]]:
    """Deterministic Symbolic Set Verifier catching logical contradictions before planning."""
    issues: list[dict[str, Any]] = []
    if out.get("route") != "TASK":
        return issues
    text = out.get("repaired_utterance") or ""
    mode = out.get("selection_mode")
    targets = list(out.get("target_items") or [])

    if mode in ("INCLUDE_ONLY", "EXCLUDE_FROM_ALL") and not targets:
        issues.append({"code": "EMPTY_TARGETS", "message": f"selection_mode={mode}인데 target_items가 비어 있습니다."})

    if EXCLUDE_ALL_RE.search(text) and mode == "INCLUDE_ONLY" and not ONLY_MARKER_RE.search(text):
        issues.append({
            "code": "MODE_INVERSION_SUSPECTED",
            "message": "'빼고 다/나머지'가 있는데 INCLUDE_ONLY로 분류되었습니다. EXCLUDE_FROM_ALL인지 재검토하세요.",
        })

    cleaned = re.sub(r"만\s*(?:빼고|말고|제외)", "", text)
    if ONLY_MARKER_RE.search(cleaned) and mode in ("ALL", "TASK_DEFAULT"):
        non_filler = [
            m.group(0).strip() for m in ONLY_MARKER_RE.finditer(cleaned)
            if not any(f in m.group(0) for f in ("잠깐만", "잠시만", "이만", "그만"))
        ]
        if non_filler:
            issues.append({
                "code": "ONLY_SCOPE_DROPPED",
                "spans": non_filler,
                "message": f"한정 표현({non_filler})이 있는데 selection_mode={mode}입니다. INCLUDE_ONLY로 수정하세요.",
            })
    return issues


def evaluate_knowno_gate(
    out: dict[str, Any],
    *,
    confidence_threshold: float = 0.85,
    confirm_on_asr_correction: bool = True,
) -> dict[str, Any]:
    """KnowNo-inspired uncertainty check: confirm before acting when uncertain or ASR-repaired."""
    route = out.get("route")
    conf = float(out.get("confidence", 1.0))
    asr_corrected = bool(out.get("asr_corrected", False))
    corrections = out.get("asr_corrections") or []
    reasons: list[str] = []

    if route == "TASK":
        if conf < confidence_threshold:
            reasons.append(f"확신도({conf:.2f}) < 임계값({confidence_threshold:.2f})")
        if confirm_on_asr_correction and asr_corrected and corrections:
            pairs = ", ".join(f"'{c['heard']}'→'{c['corrected']}'" for c in corrections)
            reasons.append(f"STT 오인식 교정({pairs}) 확인 필요")

    return {
        "needs_confirmation": bool(reasons),
        "confidence": round(conf, 3),
        "threshold": confidence_threshold,
        "asr_corrected": asr_corrected,
        "reasons": reasons,
    }


def build_confirmation_question(out: dict[str, Any]) -> str:
    repaired = out.get("repaired_utterance") or ""
    targets = out.get("target_items") or []
    names = ", ".join(ITEMS.get(k, k) for k in targets)
    if out.get("asr_corrected") and out.get("asr_corrections"):
        corr = out["asr_corrections"][0]
        if targets and out.get("selection_mode") == "INCLUDE_ONLY":
            return f"말씀하신 '{corr['heard']}'가 '{corr['corrected']}' 맞으신가요? {_with_obj(names)} 꺼내 드릴까요?"
        return f"'{repaired}' 말씀하신 게 맞으신가요? 진행할까요?"
    if out.get("reply_tts"):
        return out["reply_tts"]
    if targets:
        return f"{_with_obj(names)} 꺼내 드릴까요?"
    return f"'{repaired}' — 이대로 진행할까요?"


def to_goal_and_intent(out: dict[str, Any], pending: str | None = None) -> tuple[dict[str, Any], dict[str, Any]]:
    """Convert Neuro-Symbolic Exclusive Set output to BOTH ONTOPLAN goal dict and legacy intent dict."""
    route = out["route"]
    macro = out.get("task_macro")
    mode = out.get("selection_mode", "TASK_DEFAULT")
    targets = list(out.get("target_items") or [])
    unlisted = list(out.get("unlisted_items") or [])
    need = out.get("need_purpose")

    if route == "CONFIRM_YES":
        g = G.goal("TASK", at_end=[G.cond("onTray", pending)]) if pending else G.goal("ASK_USER")
        parsed = {"intent": "YES" if pending else "UNKNOWN"}
        return g, parsed
    if route == "CONFIRM_NO":
        return G.goal("CANCEL"), {"intent": "NO" if pending else "CANCEL"}
    if route == "CANCEL":
        return G.goal("CANCEL"), {"intent": "CANCEL"}
    if route == "QUERY":
        qitems = list(out.get("query_items") or [])
        g = {**G.goal("QUERY"), "about": qitems, "query_type": out.get("query_type", "STORED_LIST")}
        parsed = {
            "intent": "QUERY",
            "include": qitems,
            "query_type": out.get("query_type", "STORED_LIST"),
            "query_items": qitems,
        }
        return g, parsed
    if route == "ASK_USER":
        q = out.get("reply_tts") or "어떤 용건이나 물품인지 다시 말씀해 주세요."
        return G.goal("ASK_USER", question=q), {"intent": "UNKNOWN"}
    if route == "OFFER":
        offer_item = targets[0] if targets else (G.items_for_need(need)[0] if need and G.items_for_need(need) else None)
        if not offer_item:
            return G.goal("ASK_USER", question=out.get("reply_tts") or "어떤 물품이 필요하세요?"), {"intent": "UNKNOWN"}
        g = G.goal("OFFER", at_end=[G.cond("onTray", offer_item)])
        parsed = {
            "intent": "NEED",
            "need": need or ONTOLOGY["items"].get(offer_item, {}).get("purpose"),
            "scope": "DEFAULT",
            "include": [],
            "exclude": [],
            "unlisted_requested": unlisted,
        }
        return g, parsed

    # route == "TASK" -> Exclusive Set Algebra compilation
    at_end: list[dict[str, str]] = []
    if mode == "INCLUDE_ONLY":
        at_end = [G.cond("onTray", k) for k in targets]
        if macro == "CHECK_OUT":
            # Critical fix: explicitly suppress CHECK_OUT default '*' so ONLY target_items (+badge) return!
            at_end.append(G.cond("stored", G.WILDCARD))
        scope, include, exclude = "ONLY", targets, []
    elif mode == "EXCLUDE_FROM_ALL":
        if macro != "CHECK_OUT":
            at_end.append(G.cond("onTray", G.WILDCARD))
        at_end.extend(G.cond("stored", k) for k in targets)
        scope, include, exclude = "ALL", [], targets
    elif mode == "ALL":
        if macro != "CHECK_OUT":
            at_end.append(G.cond("onTray", G.WILDCARD))
        scope, include, exclude = "ALL", [], []
    elif mode == "NONE":
        at_end.append(G.cond("stored", G.WILDCARD))
        scope, include, exclude = "NONE", [], []
    else:  # TASK_DEFAULT
        scope, include, exclude = "DEFAULT", [], []

    g = {**G.goal("TASK", macro, at_end), "selection_mode": mode}
    parsed = {
        "intent": macro or "RETURN",
        "scope": scope,
        "include": include,
        "exclude": exclude,
        "need": need if macro == "GO_OUT" else None,
        "unlisted_requested": unlisted,
        "selection_mode": mode,
    }
    return g, parsed


class NeuroSymbolicStage:
    """System 2 GPT-4o CoT Formalizer + Phonetic Explorer + Symbolic Verifier + KnowNo Gate."""

    def __init__(
        self,
        model: str | None = None,
        env_file: Path | str | None = None,
        timeout: float = 12.0,
        client: Any = None,
        confidence_threshold: float = 0.85,
        confirm_on_asr_correction: bool = True,
    ):
        if client is None:
            from dotenv import load_dotenv
            from openai import OpenAI
            if env_file and Path(env_file).is_file():
                load_dotenv(env_file)
            key = os.environ.get("OPENAI_API_KEY", "").strip()
            if not key:
                raise ValueError("OPENAI_API_KEY가 없어요 (.env 또는 환경 변수)")
            client = OpenAI(api_key=key, timeout=timeout, max_retries=1)
        self.client = client
        self.model = model or os.environ.get("OPENAI_MODEL", "").strip() or "gpt-4o"
        self.schema = build_schema()
        self.confidence_threshold = confidence_threshold
        self.confirm_on_asr_correction = confirm_on_asr_correction

    def _invoke(self, instructions: str, payload: dict[str, Any]) -> tuple[dict[str, Any], dict[str, int]]:
        response = self.client.responses.create(
            model=self.model,
            instructions=instructions,
            input=json.dumps(payload, ensure_ascii=False),
            text={"format": self.schema},
            temperature=0,
            max_output_tokens=450,
            store=False,
        )
        usage = response.usage
        tokens = {
            "input": getattr(usage, "input_tokens", 0) or 0,
            "output": getattr(usage, "output_tokens", 0) or 0,
            "cached": getattr(getattr(usage, "input_tokens_details", None), "cached_tokens", 0) or 0,
        }
        if response.status != "completed" or not response.output_text:
            raise RuntimeError(f"NeuroSymbolic Formalizer 응답 실패: status={response.status}")
        return json.loads(response.output_text), tokens

    def __call__(
        self,
        text: str,
        pending: str | None = None,
        items: Any = None,
        world_ctx: dict[str, Any] | None = None,
    ) -> tuple[dict[str, Any], bool, dict[str, int]]:
        explored = explore_phonetic_and_ontology(text, world_ctx=world_ctx)
        stored_summary = [
            {"kind": r["kind"], "name": r["name"], "location": r.get("loc_label") or r.get("location") or ""}
            for r in explored["stored_items"]
        ]
        # If only a list of stored item kinds was passed via `items`, expose them too
        if not stored_summary and items:
            raw_items = items() if callable(items) else items
            stored_summary = [{"kind": k, "name": ITEMS.get(k, k), "location": ""} for k in (raw_items or []) if k in ITEMS]

        payload = {
            "transcript": text,
            "world": {
                "user": explored["user"],
                "attendance": explored["attendance"],
                "stored_items": stored_summary,
            },
            "catalog": {
                "badge": "출입증 (사원증, 신분증)",
                "lip": "립밤 (입술 보습 - lip_care)",
                "earphone": "이어폰 (에어팟, 버즈 / 음악·통화·회의 - listen)",
                "candy_can": "사탕캔 (사탕 통, 간식 / 당 보충·졸음 - sweet)",
                "car_key": "차키 (자동차 열쇠 / 운전·차 문 - drive)",
            },
            "phonetic_candidates": explored["phonetic_item_candidates"],
            "verb_typo_hints": explored["verb_typo_hints"],
            "ontology_hints": {
                "purposes": explored["purpose_hints"],
                "situations": explored["situation_hints"],
            },
            "pending": {"question": f"{ITEMS.get(pending, pending)} 꺼내 드릴까요?" if pending in ITEMS else pending} if pending else None,
        }

        out, tokens = self._invoke(SYSTEM_PROMPT, payload)

        # Symbolic Verifier (+ 1-shot Self-Repair on logical contradiction)
        issues = verify_formalization(out)
        if issues:
            diag = {"code": "SYMBOLIC_VERIFIER_FAILED", "issues": issues}
            rep_payload = {**payload, "previous_output": out, "diagnosis": diag}
            out, rtokens = self._invoke(SYSTEM_PROMPT + REPAIR_ADDENDUM, rep_payload)
            for k in tokens:
                tokens[k] += rtokens.get(k, 0)

        goal, parsed = to_goal_and_intent(out, pending=pending)
        knowno = evaluate_knowno_gate(
            out,
            confidence_threshold=self.confidence_threshold,
            confirm_on_asr_correction=self.confirm_on_asr_correction,
        )

        parsed.update({
            "goal": goal,
            "repaired_utterance": out["repaired_utterance"],
            "asr_corrected": out["asr_corrected"],
            "asr_corrections": out["asr_corrections"],
            "reasoning": out["reasoning"],
            "confidence": out["confidence"],
            "reply_tts": out["reply_tts"],
            "knowno": knowno,
            "needs_confirmation": knowno["needs_confirmation"],
            "confirmation_question": build_confirmation_question(out) if knowno["needs_confirmation"] else None,
            "phonetic_candidates": explored["phonetic_item_candidates"],
        })
        return parsed, True, tokens

    def repair(self, text: str, previous_goal: dict[str, Any], diagnosis: dict[str, Any], world_ctx: dict[str, Any] | None = None):
        explored = explore_phonetic_and_ontology(text, world_ctx=world_ctx)
        payload = {
            "transcript": text,
            "world": {
                "user": explored["user"],
                "attendance": explored["attendance"],
                "stored_items": [
                    {"kind": r["kind"], "name": r["name"], "location": r.get("loc_label") or r.get("location") or ""}
                    for r in explored["stored_items"]
                ],
            },
            "previous_output": previous_goal,
            "diagnosis": diagnosis,
        }
        out, tokens = self._invoke(SYSTEM_PROMPT + REPAIR_ADDENDUM, payload)
        goal, _parsed = to_goal_and_intent(out)
        return goal, tokens
