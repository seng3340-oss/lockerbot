"""Local tablet and administrator web UI. Hardware work stays on the lab thread."""
from collections import deque
from contextlib import contextmanager, closing
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import math
from pathlib import Path
import re
import socket
import sqlite3
import ssl
from threading import Condition, Event, Thread
import time
from urllib.parse import urlsplit

ROOT = Path(__file__).with_suffix("")
NAMES = {"jihwan": "유지환", "seungmuk": "강승묵", "soeun": "이소은", "hojin": "소호진"}
ON_DUTY = {"CHECK_IN": "present", "RETURN": "present", "GO_OUT": "away", "CHECK_OUT": "off"}
CARD_BOX_PHASES = {"card", "card_retry"}
BOX_PHASES = CARD_BOX_PHASES | {"face"}
CAMERA_PHASES = BOX_PHASES | {"waking", "intent", "card_pose", "consent"}
FRAME_BYTES = 2560
SCAN_HOLD_SECONDS = 3.  # 외출·퇴근 중 관측·스캔이 끝난 뒤에도 마지막 인식 화면을 이만큼 더 보여 준다
LOG_ROWS = 6
# Item labels written by lab_entry (the vision classes, also items.item_id/name). Unknown labels show as stored.
ITEM_NAMES = {"candy_can": "사탕캔", "car_key": "차키", "ear_phone_case": "이어폰 케이스", "lip_balm": "립밤"}
# Same rule as lockerbot_return_selection.locations.drawer_details: only an explicit level maps to a floor.
DRAWER_LEVEL = re.compile(r"drawer:[A-Za-z0-9_-]+:level:([12])")
UNKNOWN_BIN_LEVEL = "unknown"
PUBLIC = {"/": ("index.html", "text/html"), "/admin": ("index.html", "text/html"),
          "/ui.css": ("ui.css", "text/css"), "/ui.js": ("ui.js", "text/javascript"),
          "/mic.js": ("mic.js", "text/javascript")}
# What the screens may read from the records. Everything else (item_events, other columns, any write) is refused.
READ_SCOPE = {"users": {"user_id", "name"},
              "attendance_events": {"user_id", "event_type", "occurred_at"},
              "items": {"item_id", "owner_id", "name", "kind", "status", "location", "last_confirmed_location", "updated_at"}}


def read_scope(action, table, column, *_):
    if action in (sqlite3.SQLITE_SELECT, sqlite3.SQLITE_FUNCTION):
        return sqlite3.SQLITE_OK
    if action == sqlite3.SQLITE_READ and (column in READ_SCOPE.get(table, ()) or (column or "").lower() in ("rowid", "")):
        return sqlite3.SQLITE_OK
    return sqlite3.SQLITE_DENY


class Panel:
    def __init__(self, db=None, *, admin=False, local_mic=False):
        self.db = db
        self.local_mic = local_mic
        self.admin = admin
        self.condition = Condition()
        self.state = dict(phase="starting", message="", user=None, task=None,
                          drawer="unavailable", level=None, active_level=None,
                          listening=None, notice=0, speech="", step=None,
                          mic="local" if local_mic else "tablet", scan=None,
                          return_in=None, inspect=None)
        self.frames = deque(maxlen=25)
        self.command = None
        self.image = None
        self.images = deque(maxlen=12)
        self.inspect_images = {"inspect": None, "hand": None}
        self.inspect_stop_event = Event()
        self.inspect_reset_event = Event()
        self.spoken = 0
        self.speech_audio = b""
        self.voice = None
        self.cache = {}
        self.scan_until = None  # scan_view 가 끝난 뒤 인식 화면을 내릴 시각(monotonic). None = 아직 스캔 중
        self.return_deadline = None  # done 상태에서 idle 로 자동 복귀할 시각(monotonic)

    def update(self, **values):
        with self.condition:
            if "drawer" in values and (values["drawer"] == "viewing") != (self.state["drawer"] == "viewing"):
                self.drop_images()  # a drawer picture never outlives its viewing session
            return_after = values.pop("return_after", None)
            if "return_in" in values:
                self.return_deadline = None
            self.state.update(values)
            if self.state.get("phase") != "done":
                self.return_deadline = None
                self.state["return_in"] = None
            elif return_after is not None:
                self.return_deadline = time.monotonic() + max(0., float(return_after))
                self.state["return_in"] = max(0, math.ceil(self.return_deadline - time.monotonic()))
            self.condition.notify_all()

    def drop_images(self):
        self.image = None
        self.images.clear()

    def clear_inspect_events(self):
        self.inspect_stop_event.clear()
        self.inspect_reset_event.clear()

    def drop_inspect_images(self):
        with self.condition:
            self.inspect_images = {"inspect": None, "hand": None}

    def publish_inspect_frame(self, kind, frame):
        """Publish a live JPEG for the Phase-2 inspection camera ('inspect') or hand webcam ('hand')."""
        import cv2

        if kind not in ("inspect", "hand") or frame is None:
            return
        h, w = frame.shape[:2]
        if w > 640:
            frame = cv2.resize(frame, (640, round(h * 640 / w)))
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 72])
        if ok:
            with self.condition:
                if self.state["drawer"] != "inspecting":
                    return
                self.inspect_images[kind] = (jpeg.tobytes(), time.monotonic_ns() // 1000, time.monotonic())

    def say(self, message):
        with self.condition:
            notice = self.state["notice"] + 1
            self.speech_audio = b""
            self.state.update(message=message, notice=notice, speech="")
            self.condition.notify_all()
            return notice

    def play_speech(self, notice, audio):
        if not audio:
            return
        with self.condition:
            if self.state["notice"] != notice:
                return
            self.speech_audio = audio
            self.state["speech"] = f"/api/speech?{notice}"
            self.condition.notify_all()
            self.condition.wait_for(lambda: self.spoken == notice or self.state["notice"] != notice, timeout=25)
            if self.state["notice"] == notice:
                self.state["speech"] = ""
                self.speech_audio = b""

    def wants_image(self):
        with self.condition:
            return self.state["phase"] in CAMERA_PHASES or self.state["drawer"] == "viewing"

    def wants_items(self):
        """관리자 1·2층 서랍 점검 중에만 등록 물품 인식 박스를 그린다(미인증 보관함은 원본 수직 RGB 화면 유지)."""
        with self.condition:
            return self.state["drawer"] == "viewing" and self.state["level"] in (1, 2)

    def scan_live(self):
        """외출·퇴근 등 작업(working) 중 로봇이 관측·스캔하는 화면을 보여 줄 때인가. condition 을 잡은 채로 부른다."""
        if not self.state["scan"]:
            return False
        if self.scan_until is not None and time.monotonic() >= self.scan_until:
            self.state["scan"], self.scan_until = None, None
            return False
        return True

    @contextmanager
    def scan_view(self, title):
        """작업 중 서랍·트레이 관측/스캔 동안 태블릿 작업 화면에 카메라와 물품 박스를 띄운다(끝나고 SCAN_HOLD_SECONDS 유지)."""
        with self.condition:
            self.drop_images()
            self.scan_until = None
            self.state["scan"] = title
            self.condition.notify_all()
        try:
            yield
        finally:
            with self.condition:
                if self.state["scan"] == title:
                    self.scan_until = time.monotonic() + SCAN_HOLD_SECONDS
                self.condition.notify_all()

    @contextmanager
    def card_search(self):
        """Show the camera again while a card grasp in progress reacquires its target."""
        with self.condition:
            retry = self.state["phase"] == "working" and self.state["step"] == "badge"
            if retry:
                self.drop_images()
                self.update(phase="card_retry")
        try:
            yield
        finally:
            with self.condition:
                if retry and self.state["phase"] == "card_retry":
                    self.update(phase="working")

    # ---- SQLite (read only: no writes, only the columns shown on the screens) ----
    @contextmanager
    def reader(self):
        with closing(sqlite3.connect(self.db.resolve().as_uri() + "?mode=ro", uri=True, timeout=0.2)) as conn:
            conn.execute("PRAGMA query_only=ON")
            conn.set_authorizer(read_scope)
            yield conn

    def cached(self, key, load):
        now = time.monotonic()
        hit = self.cache.get(key)
        if hit and now - hit[0] < 1:
            return hit[1]
        value = load()
        self.cache[key] = (now, value)
        return value

    def attendance(self):
        """Latest attendance per person and today's events. state: ok | none (no records file) | error."""
        return self.cached("attendance", self.load_attendance)

    def load_attendance(self):
        if not (self.db and self.db.is_file()):
            return dict(state="none", people={}, log=[])
        try:
            with self.reader() as conn:
                rows = conn.execute("SELECT e.user_id,u.name,e.event_type,e.occurred_at FROM attendance_events e "
                                    "JOIN users u ON u.user_id=e.user_id ORDER BY e.occurred_at,e.rowid").fetchall()
        except sqlite3.Error:
            return dict(state="error", people={}, log=[])
        today = datetime.now().astimezone().date()
        people, log = {}, []
        for uid, name, kind, at in rows:
            try:
                local = datetime.fromisoformat(at).astimezone()
            except ValueError:
                local = None
            status = ON_DUTY.get(kind)
            # an earlier day's record shows its date, so a stale 퇴근 is never read as today's
            people[uid] = dict(status=status, time=None if not local else local.strftime("%H:%M" if local.date() == today else "%-m/%-d %H:%M"))
            if local and local.date() == today and status:
                log.append(dict(t=local.strftime("%H:%M"), name=NAMES.get(uid, name), status=status))
        return dict(state="ok", people=people, log=log[::-1][:LOG_ROWS])

    def inventory(self, level):
        """What the records say is stored on one floor. unavailable (cannot be read) is not the same as empty."""
        return self.cached(("inventory", level), lambda: self.load_inventory(level))

    def load_inventory(self, level):
        if not (self.db and self.db.is_file()):
            return dict(state="unavailable", reason="none", level=level)
        try:
            with self.reader() as conn:
                rows = conn.execute("SELECT i.item_id,i.name,i.kind,i.status,i.location,i.last_confirmed_location,u.name "
                                    "FROM items i JOIN users u ON u.user_id=i.owner_id "
                                    "WHERE i.status IN ('STORED','UNKNOWN') ORDER BY i.updated_at,i.rowid").fetchall()
        except sqlite3.Error:
            return dict(state="unavailable", reason="error", level=level)
        items, other = [], 0
        for item_id, name, kind, status, location, last_location, owner in rows:
            # UNKNOWN keeps no location; its last confirmed one tells where to look, flagged as unconfirmed.
            where = location if status == "STORED" else last_location
            match = DRAWER_LEVEL.fullmatch(where or "")
            if match and int(match.group(1)) == level:
                label = "출입증" if kind == "ACCESS_CARD" else ITEM_NAMES.get(item_id) or ITEM_NAMES.get(name) or name
                items.append(dict(owner=owner, item=label, status="stored" if status == "STORED" else "unknown"))
            elif status == "STORED" and (where or "").startswith("drawer:") and not match:
                other += 1  # a drawer record without an explicit floor is never guessed onto one
        return dict(state="ok", level=level, items=items, other=other)

    def unknown_inventory(self):
        """Stored unknown-object bin metadata (count, date/time, owner, 2D outline, 3D point cloud)."""
        return self.cached("unknown_inventory", self.load_unknown_inventory)

    def load_unknown_inventory(self):
        if self.db is None:
            return dict(state="ok", count=0, items=[])
        try:
            from lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path
        except ModuleNotFoundError:
            from scripts.lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path
        path = unknown_bin_store_path(self.db)
        if not path.is_file():
            return dict(state="ok", count=0, items=[])
        try:
            items = UnknownBinStore(path).list_items(status="STORED", include_crop=False)
        except RuntimeError:
            return dict(state="error", count=0, items=[])
        return dict(state="ok", count=len(items), items=items)

    def snapshot(self, admin=False):
        with self.condition:
            scanning = not admin and self.scan_live()
            data = dict(self.state)
            if data.get("phase") == "done" and self.return_deadline is not None:
                data["return_in"] = max(0, math.ceil(self.return_deadline - time.monotonic()))
            image = self.image
        # relevant = data["drawer"] == "viewing" if admin else data["phase"] in CAMERA_PHASES
        # data["camera"] = relevant and image is not None and time.monotonic() - image[3] < 2
        relevant = data["drawer"] == "viewing" if admin else data["phase"] in CAMERA_PHASES or scanning
        fresh = 2 + (SCAN_HOLD_SECONDS if scanning else 0)  # 관측 결과 한 장은 스캔이 끝난 뒤에도 보여 준다
        data["camera"] = relevant and image is not None and time.monotonic() - image[3] < fresh
        data["scan"] = data["scan"] if scanning else None
        # data["boxes"] = image[1] if data["camera"] and not admin and image[4] == data["phase"] else []
        # 관리자 화면: 서랍 점검 중 물품 박스(publish 가 viewing 일 때만 items 박스를 넣는다)
        data["boxes"] = image[1] if data["camera"] and (admin or image[4] == data["phase"]) else []
        data["frame"] = image[2] if data["camera"] else None
        if admin:
            unk = self.unknown_inventory()
            data["unknown_count"] = unk["count"]
            if data["drawer"] == "viewing" and data["level"] in (1, 2):
                data["inventory"] = self.inventory(data["level"])
            elif data["drawer"] == "viewing" and data["level"] == UNKNOWN_BIN_LEVEL:
                data["unknown_inventory"] = unk
            elif data["drawer"] == "inspecting":
                now_mono = time.monotonic()
                with self.condition:
                    ins_img = self.inspect_images.get("inspect")
                    hand_img = self.inspect_images.get("hand")
                data["inspect_frame"] = ins_img[1] if ins_img and now_mono - ins_img[2] < 3.0 else None
                data["hand_frame"] = hand_img[1] if hand_img and now_mono - hand_img[2] < 3.0 else None
        else:
            record = self.attendance()
            data["records"] = record["state"]
            data["people"] = [{"id": uid, "name": name, "photo": (ROOT / "portraits" / (uid + ".jpg")).is_file(),
                               **{"status": "unknown", "time": None, **record["people"].get(uid, {})}}
                              for uid, name in NAMES.items()]
            data["log"] = record["log"]
        return data

    # def publish(self, frame, faces=None, *, cards=None):
    def publish(self, frame, faces=None, *, cards=None, items=None):
        """items: 물품 인식 결과([{label, conf, box}]). 관리자 서랍 점검(viewing) 중일 때만 박스로 그린다."""
        import cv2

        with self.condition:
            phase = self.state["phase"]
            scanning = self.scan_live()
            # if phase not in CAMERA_PHASES and self.state["drawer"] != "viewing":
            if phase not in CAMERA_PHASES and self.state["drawer"] != "viewing" and not scanning:
                return
            if cards is not None and phase not in CARD_BOX_PHASES:
                return
            # if self.state["drawer"] != "viewing":
            if self.state["drawer"] != "viewing" and not scanning:
                items = None
        h, w = frame.shape[:2]
        boxes = []
        if cards is not None:
            detections = [(card["box"], NAMES.get(card["label"].removesuffix("_card"))) for card in cards]
            labels = [(box, f"{owner} 출입증" if owner else "출입증", True) for box, owner in detections]
        elif items is not None:
            # labels = [(item["box"], f"{ITEM_NAMES.get(item['label'], item['label'])} {item['conf']:.2f}", True)
            #           for item in items]
            labels = [(item["box"], ITEM_NAMES.get(item["label"], item["label"])
                       + ("" if item.get("conf") is None else f" {item['conf']:.2f}"), True) for item in items]
        else:
            detections = [(face["bbox"], NAMES.get(face["name"], face["name"] if face["name"] in NAMES.values() else None))
                          for face in (faces or ())] if phase == "face" else []
            labels = [(box, name or "확인 중", bool(name)) for box, name in detections]
        for box, name, known in labels:
            # boxes.append({"name": name, "known": known, "xyxy": [max(0., min(1., float(v / s)))
            #                                                       for v, s in zip(box, (w, h, w, h))]})
            entry = {"name": name, "known": known,
                     "xyxy": [max(0., min(1., float(v / s))) for v, s in zip(box, (w, h, w, h))]}
            if items is not None and cards is None:
                entry["kind"] = "item"
            boxes.append(entry)
        if w > 640:
            frame = cv2.resize(frame, (640, round(h * 640 / w)))
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 72])
        if ok:
            with self.condition:
                # if self.state["phase"] != phase or (phase not in CAMERA_PHASES and self.state["drawer"] != "viewing"):
                if self.state["phase"] != phase or (phase not in CAMERA_PHASES and self.state["drawer"] != "viewing"
                                                    and not self.scan_live()):
                    return
                # Give the current inference frame priority so its boxes match its image.
                if (phase in BOX_PHASES and faces is None and cards is None and self.image and self.image[1]
                        and self.image[4] == phase
                        and time.monotonic() - self.image[3] < .25):
                    return
                self.image = (jpeg.tobytes(), boxes, time.monotonic_ns() // 1000, time.monotonic(), phase)
                self.images.append(self.image)

    def enqueue(self, level, action):
        with self.condition:
            drawer = self.state["drawer"]
            valid_level = (type(level) is int and level in (1, 2)) or level == UNKNOWN_BIN_LEVEL
            permitted = (action == "open" and drawer == "idle" and self.state["phase"] == "idle"
                         or action == "close" and drawer == "viewing" and self.state["level"] == level)
            if not self.admin or not valid_level or not permitted:
                return False
            if action == "close":
                self.drop_images()
            self.state.update(drawer="opening" if action == "open" else "closing", level=level)
            self.command = (level, action)
            self.frames.clear()
            self.condition.notify_all()
            return True

    def enqueue_inspect(self, action, item_id=None):
        """Admin control for Phase-2 unknown-object pick-present-hand-teleop inspection."""
        with self.condition:
            if not self.admin:
                return False
            drawer = self.state["drawer"]
            if action == "start":
                permitted = (self.state["phase"] == "idle"
                             and drawer in ("idle", "viewing")
                             and (drawer == "idle" or self.state["level"] == UNKNOWN_BIN_LEVEL))
                if not permitted or not isinstance(item_id, str) or not item_id.strip():
                    return False
                self.drop_images()
                self.inspect_images = {"inspect": None, "hand": None}
                self.inspect_stop_event.clear()
                self.inspect_reset_event.clear()
                self.state.update(
                    drawer="inspecting",
                    level=UNKNOWN_BIN_LEVEL,
                    inspect={
                        "item_id": item_id,
                        "phase": "starting",
                        "engaged": False,
                        "hand_detected": False,
                        "pinch_ratio": 1.0,
                        "yrp_deg": [0.0, 0.0, 0.0],
                        "limit_hit": False,
                        "inspect_cam_ready": False,
                        "hand_cam_ready": False,
                        "servol_ready": False,
                        "message": "선택한 미인증 물체 살펴보기를 준비하는 중입니다.",
                    },
                )
                self.command = (UNKNOWN_BIN_LEVEL, "inspect", item_id)
                self.frames.clear()
                self.condition.notify_all()
                return True
            if action == "reset" and drawer == "inspecting":
                self.inspect_reset_event.set()
                return True
            if action == "finish" and drawer == "inspecting":
                self.inspect_stop_event.set()
                return True
            return False

    def next_input(self, timeout):
        with self.condition:
            self.condition.wait_for(lambda: self.command or self.frames, timeout)
            if self.command:
                command, self.command = self.command, None
                return command, None
            return None, self.frames.popleft() if self.frames else None

    def receive(self, body, *, local=False):
        if local != self.local_mic:
            return  # one audio source per run: the tablet browser or the laptop microphone
        with self.condition:
            if not self.state["listening"] or self.state["drawer"] not in ("idle", "unavailable"):
                return
            self.frames.extend(body[i:i+FRAME_BYTES] for i in range(0, len(body), FRAME_BYTES))
            self.condition.notify_all()

    def start_local_mic(self, device=None, gain=1.):
        """Feed a microphone on the running laptop (e.g. a USB webcam mic) into the same listen() path.

        USB webcam mics such as the C270 fail when ALSA is asked for 16 kHz directly, so the stream
        opens at the device's own rate (a multiple of 16 kHz) and is low-pass filtered and decimated here.
        """
        import numpy as np
        import sounddevice
        from scipy.signal import firwin, lfilter, lfilter_zi

        if device == "default":
            device = None
        elif isinstance(device, str) and device.isdecimal():
            device = int(device)
        info = sounddevice.query_devices(device, "input")
        rate = int(info["default_samplerate"])
        if rate % 16000:
            rate = 16000
        step = rate // 16000
        sounddevice.check_input_settings(device=device, samplerate=rate, channels=1, dtype="int16")
        taps = firwin(63, 7000, fs=rate) if step > 1 else None

        def capture():
            state = lfilter_zi(taps, 1.) * 0. if step > 1 else None
            phase, pending = 0, np.zeros(0, dtype=np.int16)
            with sounddevice.RawInputStream(samplerate=rate, channels=1, dtype="int16", device=device,
                                            blocksize=FRAME_BYTES // 2 * step) as stream:
                while True:
                    raw, overflow = stream.read(FRAME_BYTES // 2 * step)
                    samples = np.frombuffer(raw, dtype="<i2")
                    if step > 1:
                        filtered, state = lfilter(taps, 1., samples.astype(np.float32), zi=state)
                        phase_next = (phase - len(filtered)) % step
                        samples, phase = filtered[phase::step], phase_next
                    if step > 1 or gain != 1.:
                        samples = np.clip(np.asarray(samples, np.float32) * gain, -32768, 32767).astype("<i2")
                    pending = np.concatenate((pending, samples))
                    whole = len(pending) // (FRAME_BYTES // 2) * (FRAME_BYTES // 2)
                    body, pending = pending[:whole], pending[whole:]
                    if not overflow and whole:
                        self.receive(body.tobytes(), local=True)

        Thread(target=capture, name="local-mic", daemon=True).start()
        return f"{info['name']} ({rate} Hz → 16000 Hz, 증폭 x{gain:g})"

    def listen(self, mode, timeout, inspect=None):
        from voice_input import VoiceSession

        if self.voice is None:
            self.voice = VoiceSession()
        self.voice.ready(follow_up=mode == "reply")
        with self.condition:
            self.frames.clear()
            self.state["listening"] = mode
        deadline = time.monotonic() + timeout if timeout else None
        try:
            while deadline is None or time.monotonic() < deadline:
                command, frame = self.next_input(.2)
                if command and inspect:
                    inspect(*command)
                    self.voice.ready()
                    continue
                if frame is None:
                    continue
                event = self.voice.feed(frame)
                if event and event[0] == "wake" and mode == "wake":
                    with self.condition:
                        if self.command or self.state["drawer"] not in ("idle", "unavailable"):
                            self.voice.ready()
                            continue
                        self.state.update(phase="waking", drawer="unavailable")
                    return True
                if event and event[0] in ("result", "timeout") and mode == "reply":
                    return event[1]
            return ""
        finally:
            with self.condition:
                self.state["listening"] = None
                self.frames.clear()


def handler_for(panel):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, code, body=b"", content_type="application/json", cache="no-store"):
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", cache)
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def reply(self, code, value):
            self.send(code, json.dumps(value, ensure_ascii=False).encode())

        def local_admin(self):
            host = urlsplit("//" + self.headers.get("Host", "")).hostname
            return (host in ("localhost", "127.0.0.1", "::1")
                    and ipaddress.ip_address(self.client_address[0]).is_loopback)

        def do_GET(self):
            uri = urlsplit(self.path)
            route = uri.path
            admin = route == "/admin" or uri.query.startswith("admin=1")
            if admin and not self.local_admin():
                return self.reply(403, {"error": "관리자 화면은 실행 노트북에서만 열 수 있어요."})
            if route == "/api/state":
                return self.reply(200, panel.snapshot(admin))
            if route == "/api/frame":
                try:
                    key = int(dict(pair.split("=", 1) for pair in uri.query.split("&"))["frame"])
                except (ValueError, KeyError):
                    return self.send(404)
                with panel.condition:
                    image = next((entry for entry in reversed(panel.images) if entry[2] == key), None)
                    # permitted = panel.state["drawer"] == "viewing" if admin else panel.state["phase"] in CAMERA_PHASES
                    scanning = not admin and panel.scan_live()
                    permitted = panel.state["drawer"] == "viewing" if admin else panel.state["phase"] in CAMERA_PHASES or scanning
                # if permitted and image and image[2] == key and time.monotonic() - image[3] < 2:
                if permitted and image and image[2] == key and time.monotonic() - image[3] < 2 + (SCAN_HOLD_SECONDS if scanning else 0):
                    return self.send(200, image[0], "image/jpeg")
                return self.send(404)
            if route == "/api/inspect-frame":
                if not self.local_admin():
                    return self.send(403)
                try:
                    params = dict(pair.split("=", 1) for pair in uri.query.split("&") if "=" in pair)
                    kind = params["kind"]
                    key = int(params["frame"])
                except (ValueError, KeyError):
                    return self.send(404)
                if kind not in ("inspect", "hand"):
                    return self.send(404)
                with panel.condition:
                    entry = panel.inspect_images.get(kind)
                    active = panel.state["drawer"] == "inspecting"
                if active and entry and entry[1] == key and time.monotonic() - entry[2] < 3.0:
                    return self.send(200, entry[0], "image/jpeg")
                return self.send(404)
            if route in PUBLIC:
                item, mime = PUBLIC[route]
                return self.send(200, (ROOT / "static" / item).read_bytes(), mime + "; charset=utf-8")
            if route == "/api/speech":
                with panel.condition:
                    clip = panel.speech_audio if self.path == panel.state["speech"] else b""
                return self.send(200, clip, "audio/mpeg") if clip else self.send(404)
            if route.startswith("/portraits/"):
                uid = route.removeprefix("/portraits/").removesuffix(".jpg")
                if uid in NAMES and route.endswith(".jpg"):
                    path = ROOT / "portraits" / (uid + ".jpg")
                    if path.is_file():
                        return self.send(200, path.read_bytes(), "image/jpeg", "private, max-age=60")
            self.send(404)

        def do_POST(self):
            scheme = "https" if isinstance(self.connection, ssl.SSLSocket) else "http"
            if self.headers.get("Origin") != f"{scheme}://{self.headers.get('Host')}":
                return self.send(403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return self.send(400)
            if self.path == "/api/audio" and 0 < size <= 8 * FRAME_BYTES and size % FRAME_BYTES == 0:
                panel.receive(self.rfile.read(size))
                return self.send(204)
            if self.path == "/api/spoken" and 0 < size <= 20:
                try:
                    notice = int(self.rfile.read(size))
                except ValueError:
                    return self.send(400)
                with panel.condition:
                    if notice == panel.state["notice"] and panel.state["speech"]:
                        panel.spoken = notice
                        panel.condition.notify_all()
                return self.send(204)
            if self.path == "/api/unknown/inspect":
                if not self.local_admin() or not 0 < size <= 1024:
                    return self.send(403)
                try:
                    data = json.loads(self.rfile.read(size))
                    action = data["action"]
                    item_id = data.get("item_id")
                except (ValueError, TypeError, KeyError):
                    return self.send(400)
                if action not in ("start", "reset", "finish"):
                    return self.send(400)
                if not panel.enqueue_inspect(action, item_id):
                    return self.reply(409, {"error": "현재 상태에서는 살펴보기를 실행할 수 없어요."})
                return self.send(204)
            if self.path != "/api/drawer" or not self.local_admin() or not 0 < size <= 1024:
                return self.send(403)
            try:
                data = json.loads(self.rfile.read(size))
                level, action = data["level"], data["action"]
                if not (type(level) is int or level == UNKNOWN_BIN_LEVEL):
                    return self.send(400)
            except (ValueError, TypeError, KeyError):
                return self.send(400)
            if not panel.enqueue(level, action):
                return self.reply(409, {"error": "현재 상태에서는 서랍을 조작할 수 없어요."})
            self.send(204)

    return Handler


def tablet_host(bound_host):
    if bound_host != "0.0.0.0":
        return bound_host
    try:
        # A UDP connect selects the source IP for the default route without sending a packet.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
            route.connect(("192.0.2.1", 9))
            return route.getsockname()[0]
    except OSError:
        return "127.0.0.1"


@contextmanager
def serve(panel, host, port, cert=None, key=None):
    if bool(cert) != bool(key):
        raise ValueError("TLS 인증서와 키를 함께 지정해 주세요.")
    with ThreadingHTTPServer((host, port), handler_for(panel)) as http:
        if cert:
            tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            tls.load_cert_chain(cert, key)
            http.socket = tls.wrap_socket(http.socket, server_side=True)
        thread = Thread(target=http.serve_forever, daemon=True)
        thread.start()
        try:
            scheme = "https" if cert else "http"
            bound_host, bound_port = http.server_address
            tablet_url = f"{scheme}://{tablet_host(host or bound_host)}:{bound_port}/"
            if bound_host in ("0.0.0.0", "127.0.0.1"):
                admin_info = f"{scheme}://localhost:{bound_port}/admin  (실행 노트북에서 접속)"
            else:
                admin_info = "로컬 접속을 쓰려면 --ui-host 0.0.0.0 또는 127.0.0.1로 실행하세요."
            print("\n=============== LockerBot UI ===============\n"
                  f"태블릿       {tablet_url}\n"
                  f"관리자 HMI   {admin_info}\n"
                  "============================================\n", flush=True)
            yield http
        finally:
            http.shutdown()
            thread.join()
