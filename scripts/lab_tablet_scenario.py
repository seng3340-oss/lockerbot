"""Editable, in-memory attendance and custody for the tablet voice preview."""
from datetime import datetime
from pathlib import Path
import sys

from lab_web import NAMES

SRC = Path(__file__).resolve().parents[1] / "ws_cobot2/src"
for package in ("lockerbot_voice", "lockerbot_world"):
    path = str(SRC / package)
    if path not in sys.path:
        sys.path.insert(0, path)

from lockerbot_voice.answers import format_item_location_query, format_stored_locations
from lockerbot_voice.decision import ITEMS, STATES, World, decide, result
from lockerbot_world.world import WorldModel


ATTENDANCE_AFTER = {"CHECK_IN": "AT_WORK", "RESUME": "AT_WORK", "CHECK_OUT": "OFF_DUTY", "GO_OUT": "OUTSIDE"}
TABLET_STATUS = {"AT_WORK": "present", "OFF_DUTY": "off", "OUTSIDE": "away"}
CALLERS = {"webcam": "실제 웹캠 얼굴 인식", **NAMES, "visitor": "외부인"}
LOCATIONS = {"card": "cabinet-top:temporary", "1": "drawer:main:level:1", "2": "drawer:main:level:2"}


class Scenario:
    def __init__(self):
        self.caller = "webcam"
        self.people = {user: {"attendance": "OFF_DUTY", "stored": {}, "tray": []} for user in NAMES}
        self.log = []
        self.world = None

    def configure(self, data):
        caller, user = data["caller"], data["user"]
        attendance, stored, tray = data["attendance"], data["stored"], data["tray"]
        if caller not in CALLERS or user not in NAMES or attendance not in STATES:
            raise ValueError("호출자와 근무 상태를 확인해 주세요.")
        if not isinstance(stored, dict) or any(
            item not in ITEMS or location not in (("card",) if item == "badge" else ("1", "2"))
            for item, location in stored.items()
        ):
            raise ValueError("보관 물품과 위치를 확인해 주세요.")
        if not isinstance(tray, list) or any(item not in ITEMS or item == "badge" or item in stored for item in tray):
            raise ValueError("트레이에는 아직 보관하지 않은 개인 물품만 놓을 수 있어요.")
        self.people[user] = {"attendance": attendance, "stored": dict(stored), "tray": list(dict.fromkeys(tray))}
        self.caller = caller
        self.world = None

    def records(self):
        return {
            "state": "ok",
            "people": {user: {"status": TABLET_STATUS[data["attendance"]], "time": data.get("time")}
                       for user, data in self.people.items()},
            "log": self.log[:6],
        }

    def context(self, user):
        if self.world is None:
            world = WorldModel()
            world.load_records([
                (uid, NAMES[uid], data["attendance"], [
                    {"item_id": f"{uid}:{kind}", "name": ITEMS[kind],
                     "kind": "ACCESS_CARD" if kind == "badge" else "BELONGING",
                     "status": "STORED", "location": LOCATIONS[location]}
                    for kind, location in data["stored"].items()
                ])
                for uid, data in self.people.items()
            ])
            self.world = world
        return self.world.rich_context(user)

    def plan(self, user, parsed, pending=None, context=None):
        data = self.people[user]
        intent = parsed["intent"]
        if intent == "CANCEL":
            return result("CANCEL", "알겠어요. 이번 요청을 취소할게요.")
        if intent == "QUERY":
            context = context or self.context(user)
            if parsed.get("query_type") == "ATTENDANCE":
                return result("QUERY", f"현재 {STATES[data['attendance']]}입니다.")
            kinds = parsed.get("query_items") or parsed.get("include") or []
            if kinds and parsed.get("query_type") in ("ITEM_LOCATION", "STORED_LIST", None, ""):
                return result("QUERY", format_item_location_query(context["stored_items"], kinds, ITEMS))
            return result("QUERY", format_stored_locations(context["stored_items"]))
        reply = decide("", World(data["attendance"], tuple(data["stored"])), pending,
                       lambda _: parsed, use_model_for_confirmation=True)
        if parsed.get("intent") == "UNKNOWN" and reply["action"] == "ASK":
            question = (parsed.get("goal") or {}).get("question") or parsed.get("reply_tts")
            if question:
                reply = {**reply, "reply": question}
        return reply

    def finish(self, user, plan):
        data = self.people[user]
        action = plan["action"]
        for item in plan["items"]:
            data["stored"].pop(item, None)
        if action in ("CHECK_IN", "RESUME"):
            if action == "CHECK_IN":
                data["stored"]["badge"] = "card"
            for item in data["tray"]:
                data["stored"][item] = "1"
            data["tray"] = []
        if action in ATTENDANCE_AFTER:
            data["attendance"] = ATTENDANCE_AFTER[action]
            data["time"] = datetime.now().strftime("%H:%M")
            self.log.insert(0, {"t": data["time"], "name": NAMES[user], "status": TABLET_STATUS[data["attendance"]]})
            del self.log[6:]
        self.world = None
