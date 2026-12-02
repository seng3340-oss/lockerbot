"""Goal conditions (ONTOPLAN): what must be true at the end / during a task, not how to do it.

  {"route": "TASK" | "OFFER" | "ASK_USER" | "QUERY" | "CANCEL",
   "macro": "CHECK_IN" | "RESUME" | "ARRIVAL" | "GO_OUT" | "CHECK_OUT" | None,
   "at_end": [{"pred": "onTray" | "stored", "item": ref}],
   "always": [{"pred": "stored", "item": ref}],
   "question": str | None}

ref = a kind key (lip, earphone, candy_can, car_key, badge), a DB item ID (after the Explorer found
the user's items) or "*" (all of the user's stored belongings, access card excluded).

  at_end onTray x   hand x back                         -> planner Problem.to_tray
  at_end stored x   do not hand x back ("x 빼고/말고")    -> excluded from to_tray
  always stored x   do not touch x at all ("건드리지 마")  -> Problem.keep (never moved, even aside)
  OFFER             a need without an item name: offer at_end onTray item (yes -> TASK)

The predicates are the ontology's lb:GoalPredicate keys (lockerbot_world/config/lockerbot.ttl);
lockerbot_world.tasks compiles goals into the planner problem and applies the business rules.

This module converts between goals and the older intent dicts (so rules, Laya, gpt-v1 and the lab
scripts keep working) and reads/writes the compact text form used in test/data/utterances.csv:
  route:TASK;macro:CHECK_OUT;at_end:stored:lip;always:stored:car_key
"""
from .decision import ITEMS, ONTOLOGY

ROUTES = ("TASK", "OFFER", "ASK_USER", "QUERY", "CANCEL")
MACROS = ("CHECK_IN", "RESUME", "ARRIVAL", "GO_OUT", "CHECK_OUT")
WILDCARD = "*"
BADGE = "badge"
CATALOG = tuple(key for key in ITEMS if key != BADGE)
# Goal predicates and their meaning (must match lb:GoalPredicate keys used in goals; see test_goals).
PREDICATES = {"onTray": "물품을 사용자에게 돌려준다(트레이)",
              "stored": "물품을 보관 상태로 둔다(at_end: 돌려주지 않음, always: 작업 중에도 건드리지 않음)"}


def goal(route="TASK", macro=None, at_end=(), always=(), question=None):
    return {"route": route, "macro": macro, "at_end": [dict(c) for c in at_end],
            "always": [dict(c) for c in always], "question": question}


def cond(pred, item):
    return {"pred": pred, "item": item}


def items_for_need(need):
    return [key for key, item in ONTOLOGY["items"].items() if item["purpose"] == need]


# ---------------------------------------------------------------------- intent dict -> goal
def from_intent(parsed, pending=None):
    """Older interpreter output (intent/scope/include/exclude/need) -> goal conditions."""
    intent = (parsed or {}).get("intent", "UNKNOWN")
    include = [k for k in (parsed.get("include") or []) if k in ITEMS]
    exclude = [k for k in (parsed.get("exclude") or []) if k in ITEMS]
    scope = parsed.get("scope") or "DEFAULT"
    need = parsed.get("need")
    if intent == "QUERY":
        return {**goal("QUERY"), "about": include}
    if intent == "CANCEL" or (intent == "NO" and pending):
        return goal("CANCEL")
    if intent == "YES" and pending:
        return goal("TASK", at_end=[cond("onTray", pending)])
    if intent == "NEED":
        offers = items_for_need(need)
        return goal("OFFER", at_end=[cond("onTray", offers[0])]) if offers else goal("ASK_USER")
    if intent in ("CHECK_IN", "RESUME", "ARRIVAL"):
        return goal("TASK", intent)
    if intent not in ("GO_OUT", "CHECK_OUT", "RETURN"):
        return goal("ASK_USER")
    macro = None if intent == "RETURN" else intent
    if intent == "RETURN" and not include and scope != "ALL":
        return goal("ASK_USER")
    give = list(include) + [k for k in items_for_need(need)[:1] if k not in include and intent == "GO_OUT"]
    at_end = [cond("onTray", k) for k in give]
    at_end += [cond("stored", k) for k in exclude if k not in give]
    if scope == "ALL" and intent != "CHECK_OUT":
        at_end.append(cond("onTray", WILDCARD))
    if (scope == "ONLY" and intent == "CHECK_OUT") or scope == "NONE":
        at_end.append(cond("stored", WILDCARD))
    return goal("TASK", macro, at_end)


# ---------------------------------------------------------------------- goal -> intent dict
def to_intent(g, item_kind=None):
    """Goal -> older intent dict (plan_turn, lab_entry). item_kind maps a DB item ID to its kind key."""
    kind = (lambda ref: ref if ref in ITEMS or ref == WILDCARD else (item_kind or {}).get(ref, ref))
    route = g.get("route")
    if route in ("QUERY", "CANCEL"):
        return {"intent": route, "include": [kind(r) for r in g.get("about", [])]}
    if route == "ASK_USER":
        return {"intent": "UNKNOWN"}
    give = [kind(c["item"]) for c in g.get("at_end", []) if c["pred"] == "onTray"]
    keep = [kind(c["item"]) for c in g.get("at_end", []) + g.get("always", []) if c["pred"] == "stored"]
    if route == "OFFER":
        offer = next((k for k in give if k in ONTOLOGY["items"]), None)
        need = ONTOLOGY["items"][offer]["purpose"] if offer else None
        return {"intent": "NEED", "need": need, "include": [], "exclude": [], "scope": "DEFAULT"}
    macro = g.get("macro")
    scope = "ALL" if WILDCARD in give else ("ONLY" if WILDCARD in keep and macro == "CHECK_OUT" else
                                            ("NONE" if WILDCARD in keep else ("ONLY" if give and not macro else "DEFAULT")))
    parsed = {"intent": macro or "RETURN", "scope": scope,
              "include": [k for k in give if k != WILDCARD], "exclude": [k for k in keep if k != WILDCARD],
              "unlisted_requested": []}
    return parsed


# ---------------------------------------------------------------------- compact text form (CSV)
def parse(text):
    """'route:TASK;macro:CHECK_OUT;at_end:stored:lip' -> goal dict ('' -> None)."""
    if not (text or "").strip():
        return None
    g = goal()
    for token in filter(None, (t.strip() for t in text.split(";"))):
        head, _, rest = token.partition(":")
        if head == "route":
            g["route"] = rest
        elif head == "macro":
            g["macro"] = rest or None
        elif head in ("at_end", "always"):
            pred, _, item = rest.partition(":")
            g[head].append(cond(pred, item))
        else:
            raise ValueError(f"unknown goal token: {token}")
    return g


def format_goal(g):
    parts = [f"route:{g.get('route')}"]
    if g.get("macro"):
        parts.append(f"macro:{g['macro']}")
    parts += [f"{when}:{c['pred']}:{c['item']}" for when in ("at_end", "always") for c in g.get(when) or []]
    return ";".join(parts)


def key(g):
    """Comparable form. ASK_USER / QUERY / CANCEL compare by route only."""
    if g is None:
        return None
    if g.get("route") in ("ASK_USER", "QUERY", "CANCEL"):
        return (g.get("route"),)
    return (g.get("route"), g.get("macro") or None,
            frozenset((c["pred"], c["item"]) for c in g.get("at_end") or []),
            frozenset((c["pred"], c["item"]) for c in g.get("always") or []))


def kept_items(g):
    """Items the user said must not be handed back (at_end stored or always stored)."""
    return {c["item"] for when in ("at_end", "always") for c in (g or {}).get(when) or [] if c["pred"] == "stored"}


def given_items(g):
    return {c["item"] for c in (g or {}).get("at_end") or [] if c["pred"] == "onTray"}


def violates_keep(expected, got):
    """A kept item the got-goal hands back: the most harmful error (always-violation)."""
    kept, given = kept_items(expected) - {WILDCARD}, given_items(got)
    return bool(kept & given) or (WILDCARD in given and bool(kept - kept_items(got)))
