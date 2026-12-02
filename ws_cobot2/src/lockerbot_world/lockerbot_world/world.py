"""World model: ontology (TBox) + live facts (ABox) in one rdflib graph, queried with SPARQL.

The SQLite storage (lockerbot_storage) stays the single source of truth for people, items and
attendance; this graph is a read view rebuilt from it. Facts that are not in the DB (drawer open,
which item occludes which) come from perception/robot and are kept separately so a DB reload
does not erase them.
"""
from decimal import Decimal
from pathlib import Path
import sqlite3
from urllib.parse import quote

from rdflib import Graph, Literal, Namespace, RDF, RDFS
from rdflib.namespace import XSD

from .queries import PREFIX, QUERIES, params_of

LB = Namespace("https://github.com/seng3340-oss/lockerbot/ontology#")
ATTENDANCE_AFTER = {"CHECK_IN": "AT_WORK", "RETURN": "AT_WORK", "GO_OUT": "OUTSIDE", "CHECK_OUT": "OFF_DUTY"}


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


class WorldModel:
    def __init__(self, ontology=None):
        self.base = Graph()
        self.base.parse(str(ontology or default_ontology()), format="turtle")
        self.base.bind("lb", LB)
        self.kind_by_word = self._lexicon()
        self.location_by_id = {str(o): s for s, o in self.base.subject_objects(LB.locationId)}
        self.db_facts = Graph()
        self.runtime = {"open": set(), "occludes": set()}
        self.graph = self.base

    # ------------------------------------------------------------------ loading
    def _lexicon(self):
        words = {}
        for kind, name, alias, _purpose in self.query("kind_lexicon", graph=self.base):
            for word in (name, alias):
                if word:
                    words[word.replace(" ", "")] = kind
        return words

    def kind_of(self, name, item_kind="BELONGING"):
        """SQLite items.name ('립밤', '차키 2') -> kind key; ACCESS_CARD -> badge."""
        if item_kind == "ACCESS_CARD":
            return "badge"
        compact = name.replace(" ", "")
        for word in sorted(self.kind_by_word, key=len, reverse=True):
            if word in compact:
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
        self.graph = g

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

    def snapshot(self, user=None):
        data = {"locations": self.rows("locations"), "actions": self.rows("action_catalog")}
        if user:
            data.update(user=user, attendance=self.attendance(user), stored=self.rows("stored_items", user=user),
                        occludes=sorted(self.runtime["occludes"]))
        return data
