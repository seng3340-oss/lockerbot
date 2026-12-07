"""World model: ontology (TBox) + live facts (ABox) in one rdflib graph, queried with SPARQL.

Three layers as in ONTOPLAN: ontology (lockerbot.ttl classes/rules), static (locations, kinds),
dynamic (people, items, attendance, drawer/occlusion, item moves). OWL 2 RL inference adds derived
facts (lb:servesPurpose = hasKind o hasPurpose, lb:StoredItem/lb:TrayItem, lb:owns) so questions such
as "which of my items is for dry lips" are one SPARQL hop.

ask / tell:
  ask  = named SPARQL queries (`rows`, `query`) and the Explorer (`ground`)
  tell = `set_drawer_open`, `set_occlusion`, `tell_item`, `apply_step` (effects of an executed robot step)

The SQLite storage (lockerbot_storage) stays the single source of truth for people, items and
attendance; this graph is a read view rebuilt from it. Facts that are not in the DB (drawer open,
which item occludes which, items moved aside to the temp area) are kept separately so a DB reload
does not erase them.
"""
from decimal import Decimal
from pathlib import Path
import sqlite3
from urllib.parse import quote

from rdflib import Graph, Literal, Namespace, OWL, RDF, RDFS
from rdflib.collection import Collection
from rdflib.namespace import XSD

from .queries import PREFIX, QUERIES, params_of

LB = Namespace("https://github.com/seng3340-oss/lockerbot/ontology#")
ATTENDANCE_AFTER = {"CHECK_IN": "AT_WORK", "RETURN": "AT_WORK", "GO_OUT": "OUTSIDE", "CHECK_OUT": "OFF_DUTY"}
TEMP_LOCATION = "temp:1"
# Effect of an executed planner step on the item it moved: (new status). Location = step.target.
STEP_EFFECTS = {"RETURN_ITEM": "ON_TRAY", "RETURN_BADGE": "ON_TRAY", "STORE_ITEM": "STORED", "STORE_BADGE": "STORED",
                "TEMP_MOVE_ITEM": "STORED", "RESTORE_ITEM": "STORED"}


def default_reasoner():
    """LOCKERBOT_REASONER=owlrl|rules|none; default: full OWL-RL (owlrl package) when installed."""
    import os
    choice = os.environ.get("LOCKERBOT_REASONER", "").strip()
    if choice:
        return choice
    try:
        import owlrl  # noqa: F401
        return "owlrl"
    except ImportError:
        return "rules"


def with_topic(name):
    """'립밤' -> '립밤은', '차키' -> '차키는' (Korean topic particle)."""
    last = name[-1:] if name else ""
    has_final = "가" <= last <= "힣" and (ord(last) - 0xAC00) % 28 != 0
    return f"{name}{'은' if has_final else '는'}"


def default_ontology():
    local = Path(__file__).resolve().parents[1] / "config" / "lockerbot.ttl"
    if local.is_file():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("lockerbot_world")) / "config" / "lockerbot.ttl"


def plain(term):
    value = None if term is None else term.toPython()
    return float(value) if isinstance(value, Decimal) else value


def node(kind, value):
    return LB[f"{kind}/{quote(str(value), safe='')}"]


class TBoxRules:
    """The OWL 2 RL rules this ontology actually uses, applied to a fixpoint (fast path for frequent
    `tell`s): 2-link property chains, inverse properties, hasValue class definitions, subclass types.
    `reasoner="owlrl"` runs the full OWL-RL closure instead (same derived facts, slower)."""

    def __init__(self, tbox):
        self.chains = [(p, list(Collection(tbox, lst))) for p, lst in tbox.subject_objects(OWL.propertyChainAxiom)]
        self.inverses = list(tbox.subject_objects(OWL.inverseOf))
        self.has_value = []
        for cls, restriction in tbox.subject_objects(OWL.equivalentClass):
            prop, value = tbox.value(restriction, OWL.onProperty), tbox.value(restriction, OWL.hasValue)
            if prop is not None and value is not None:
                self.has_value.append((cls, prop, value))
        self.supers = {}
        for sub in set(tbox.subjects(RDFS.subClassOf)):
            self.supers[sub] = set(tbox.transitive_objects(sub, RDFS.subClassOf)) - {sub}

    def expand(self, g):
        while True:
            new = set()
            for p, links in self.chains:
                if len(links) == 2:
                    for x, y in g.subject_objects(links[0]):
                        new |= {(x, p, z) for z in g.objects(y, links[1])}
            for p, q in self.inverses:
                new |= {(y, p, x) for x, y in g.subject_objects(q)}
                new |= {(y, q, x) for x, y in g.subject_objects(p)}
            for cls, prop, value in self.has_value:
                new |= {(x, RDF.type, cls) for x in g.subjects(prop, value)}
            for x, cls in list(g.subject_objects(RDF.type)):
                new |= {(x, RDF.type, sup) for sup in self.supers.get(cls, ())}
            new = {t for t in new if t not in g}
            if not new:
                return g
            for t in new:
                g.add(t)


_DB_KIND_ALIASES = {
    "lip_balm": "lip",
    "ear_phone_case": "earphone",
    "earphone_case": "earphone",
    "candy_can": "candy_can",
    "car_key": "car_key",
    "access_card": "badge",
}


class WorldModel:
    def __init__(self, ontology=None, reasoner=None):
        self.base = Graph()
        self.base.parse(str(ontology or default_ontology()), format="turtle")
        self.base.bind("lb", LB)
        self.reasoner = reasoner or default_reasoner()
        self.rules = TBoxRules(self.base)
        self.kind_by_word = self._lexicon()
        for alias, kind in _DB_KIND_ALIASES.items():
            self.kind_by_word.setdefault(alias, kind)
        for kind in set(self.kind_by_word.values()):
            self.kind_by_word.setdefault(kind, kind)
        self.location_by_id = {str(o): s for s, o in self.base.subject_objects(LB.locationId)}
        self.db_facts = Graph()
        # moved: item -> (location, status) told by the robot; home: item -> drawer it was taken from
        self.runtime = {"open": set(), "occludes": set(), "moved": {}, "home": {}}
        self.graph = self.base
        self._rebuild()

    # ------------------------------------------------------------------ loading
    def _lexicon(self):
        words = {}
        for kind, name, alias, _purpose in self.query("kind_lexicon", graph=self.base):
            for word in (name, alias):
                if word:
                    words[word.replace(" ", "")] = kind
        return words

    def kind_of(self, name, item_kind="BELONGING"):
        """SQLite items.name ('립밤', 'lip_balm', '차키 2') -> kind key; ACCESS_CARD -> badge."""
        if item_kind == "ACCESS_CARD":
            return "badge"
        compact = (name or "").replace(" ", "")
        lowered = compact.lower()
        for word in sorted(self.kind_by_word, key=len, reverse=True):
            if word in compact or word in lowered:
                return self.kind_by_word[word]
        return None

    def load_storage(self, db_path):
        """Rebuild DB facts from a lockerbot_storage SQLite file (read-only)."""
        from lockerbot_storage import Storage
        storage = Storage(db_path)
        uri = Path(db_path).expanduser().absolute().as_uri() + "?mode=ro"
        with sqlite3.connect(uri, uri=True) as conn:
            users = conn.execute("SELECT user_id, name FROM users ORDER BY user_id").fetchall()
        records = []
        for user_id, name in users:
            history = storage.attendance_history(user_id)
            state = ATTENDANCE_AFTER[history[-1]["event_type"]] if history else "OFF_DUTY"
            records.append((user_id, name, state, storage.list_items(user_id)))
        # The DB records STORE/RETURN results; only temp-area moves exist nowhere but here.
        self.runtime["moved"] = {i: v for i, v in self.runtime["moved"].items() if v[0] == TEMP_LOCATION}
        self.runtime["home"] = {i: d for i, d in self.runtime["home"].items() if i in self.runtime["moved"]}
        self.load_records(records)

    def load_records(self, records):
        """records: [(user_id, name, attendance_state, [item dicts as from Storage.list_items])]."""
        g = Graph()
        for user_id, name, state, items in records:
            u = node("user", user_id)
            g.add((u, RDF.type, LB.Employee))
            g.add((u, LB.userId, Literal(user_id)))
            g.add((u, RDFS.label, Literal(name)))
            g.add((u, LB.attendance, LB[state]))
            for item in items:
                i = node("item", item["item_id"])
                kind = self.kind_of(item["name"], item.get("kind", "BELONGING"))
                g.add((i, RDF.type, LB.AccessCard if kind == "badge" else LB.PersonalItem))
                g.add((i, LB.itemId, Literal(item["item_id"])))
                g.add((i, RDFS.label, Literal(item["name"])))
                g.add((i, LB.ownedBy, u))
                g.add((i, LB.status, Literal(item["status"])))
                if kind:
                    g.add((i, LB.hasKind, LB[f"kind_{kind}"]))
                location = item.get("location")
                if location:
                    g.add((i, LB.storedAt, self._location(g, location)))
        self.db_facts = g
        self._rebuild()

    def _location(self, g, location_id):
        if location_id not in self.location_by_id:      # e.g. "user:soeun": not a robot location
            loc = node("location", location_id)
            g.add((loc, LB.locationId, Literal(location_id)))
            return loc
        return self.location_by_id[location_id]

    # ------------------------------------------------------------------ runtime facts
    def set_drawer_open(self, location_id, is_open=True):
        (self.runtime["open"].add if is_open else self.runtime["open"].discard)(location_id)
        self._rebuild()

    def set_occlusion(self, blocker_item, target_item, occludes=True):
        pair = (blocker_item, target_item)
        (self.runtime["occludes"].add if occludes else self.runtime["occludes"].discard)(pair)
        self._rebuild()

    def clear_occlusions(self):
        self.runtime["occludes"].clear()
        self._rebuild()

    def tell_item(self, item, location, status):
        """An item was observed / moved: overrides the DB view until the DB says the same (or reload)."""
        self.runtime["moved"][item] = (location, status)
        self._rebuild()

    def apply_step(self, step):
        """tell: effect of a robot step that just succeeded, so the next utterance and the next plan
        start from the real state (e.g. an item still in the temp area after a failure)."""
        if step.action == "OPEN_DRAWER":
            self.runtime["open"].add(step.target)
        elif step.action == "CLOSE_DRAWER":
            self.runtime["open"].discard(step.source)
        elif step.action == "WAIT_PICKUP":
            for item in self.rows("items_on_tray"):
                self.runtime["moved"][item["item"]] = ("", "WITH_USER")
        elif step.action in STEP_EFFECTS and step.item:
            if step.action == "TEMP_MOVE_ITEM":
                self.runtime["home"][step.item] = step.source
            elif step.action == "RESTORE_ITEM":
                self.runtime["home"].pop(step.item, None)
            self.runtime["moved"][step.item] = (step.target, STEP_EFFECTS[step.action])
        else:
            return False
        self._rebuild()
        return True

    def home_of(self, item):
        """Drawer an item in the temp area belongs back in (None when not moved aside)."""
        return self.runtime["home"].get(item)

    def _rebuild(self):
        g = Graph()
        for triple in self.base:
            g.add(triple)
        for triple in self.db_facts:
            g.add(triple)
        for location_id, loc in self.location_by_id.items():
            if (loc, RDF.type, LB.Drawer) in self.base:
                g.add((loc, LB.isOpen, Literal(location_id in self.runtime["open"], datatype=XSD.boolean)))
        for blocker, target in self.runtime["occludes"]:
            g.add((node("item", blocker), LB.occludes, node("item", target)))
        for item, (location, status) in self.runtime["moved"].items():
            i = node("item", item)
            if (i, LB.itemId, None) not in g:
                continue
            g.remove((i, LB.storedAt, None))
            g.remove((i, LB.status, None))
            g.add((i, LB.status, Literal(status)))
            if location:
                g.add((i, LB.storedAt, self._location(g, location)))
        self._infer(g)
        self.graph = g

    def _infer(self, g):
        if self.reasoner == "owlrl":
            import owlrl
            owlrl.DeductiveClosure(owlrl.OWLRL_Semantics, rdfs_closure=False, axiomatic_triples=False,
                                   datatype_axioms=False).expand(g)
        elif self.reasoner == "rules":
            self.rules.expand(g)

    # ------------------------------------------------------------------ queries
    def query(self, name, graph=None, **params):
        if name not in QUERIES:
            raise KeyError(f"unknown world query: {name}")
        missing = [p for p in params_of(name) if p not in params]
        if missing:
            raise ValueError(f"{name} needs {missing}")
        bindings = {p: Literal(params[p]) for p in params_of(name)}
        result = (graph or self.graph).query(PREFIX + QUERIES[name][1], initBindings=bindings)
        return [tuple(None if v is None else v.toPython() for v in row) for row in result]

    def rows(self, name, **params):
        """Query result as dicts keyed by the SELECT variable names."""
        result = self.graph.query(PREFIX + QUERIES[name][1],
                                  initBindings={p: Literal(params[p]) for p in params_of(name)})
        names = [str(v) for v in result.vars]
        return [{k: plain(v) for k, v in zip(names, row)} for row in result]

    # ------------------------------------------------------------------ convenience
    def attendance(self, user):
        rows = self.query("attendance", user=user)
        return rows[0][0] if rows else None

    def ground(self, user, text):
        """Explorer: this user's items the sentence refers to (exact IDs, names, places, status),
        plus a hint when it names something that is not in storage. No LLM involved."""
        found = {}
        for row in self.rows("ground_mentions", user=user, text=text):
            entry = found.setdefault(row["item"], {**row, "match": []})
            entry["match"].append(row["match"])
        items = [r for r in found.values() if r["status"] == "STORED"]
        stored_kinds = {r["kind"] for r in items}
        own_kinds = {r["kind"] for r in found.values()}
        hints = []
        for kind in self.rows("mentioned_kinds", text=text):
            if kind["kind"] in stored_kinds:
                continue
            name = with_topic(kind["name"])
            hints.append(f"{name} 지금 보관 중이 아니에요." if kind["kind"] in own_kinds
                         else f"{name} 맡기신 적이 없어요.")
        return {"items": items, "empty": not items, "hint": " ".join(hints) or None}

    def snapshot(self, user=None):
        data = {"locations": self.rows("locations"), "actions": self.rows("action_catalog")}
        if user:
            data.update(user=user, attendance=self.attendance(user), stored=self.rows("stored_items", user=user),
                        occludes=sorted(self.runtime["occludes"]))
        return data

    def lexicon_catalog(self):
        """Ontology item kinds, aliases and purposes for phonetic matching & STT biasing."""
        kinds = {}
        for row in self.rows("kind_lexicon"):
            k = row["kind"]
            entry = kinds.setdefault(k, {"kind": k, "name": row["name"], "aliases": set(), "purpose": row["purpose"]})
            entry["aliases"].add(row["name"])
            if row["alias"]:
                entry["aliases"].add(row["alias"])
        for entry in kinds.values():
            entry["aliases"] = sorted(entry["aliases"], key=len, reverse=True)
        return kinds

    def purpose_catalog(self):
        out = {}
        for row in self.rows("purpose_cues"):
            p = row["purpose"]
            entry = out.setdefault(p, {"purpose": p, "description": row["description"], "cues": []})
            if row["cue"] and row["cue"] not in entry["cues"]:
                entry["cues"].append(row["cue"])
        return out

    def situation_catalog(self):
        out = {}
        for row in self.rows("situations"):
            s = row["situation"]
            entry = out.setdefault(s, {"situation": s, "label": row["label"], "description": row["description"], "cues": []})
            if row["cue"] and row["cue"] not in entry["cues"]:
                entry["cues"].append(row["cue"])
        return out

    def rich_context(self, user):
        """Full non-restrictive world context for Neuro-Symbolic Explorer & STT Contextual Biasing."""
        loc_labels = {r["location"]: r["label"] for r in self.rows("locations")}
        stored = []
        for r in self.rows("stored_items", user=user):
            stored.append({
                **r,
                "loc_label": loc_labels.get(r.get("location"), r.get("location") or ""),
            })
        return {
            "user": user,
            "attendance": self.attendance(user) or "OFF_DUTY",
            "stored_items": stored,
            "all_user_items": self.rows("all_user_items", user=user),
            "lexicon": self.lexicon_catalog(),
            "purposes": self.purpose_catalog(),
            "situations": self.situation_catalog(),
        }
