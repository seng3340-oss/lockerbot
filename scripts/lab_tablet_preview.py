"""Test the tablet UI and voice pipeline on localhost with simulated robot operations."""
import argparse
from contextlib import closing
import json
import os
from http.server import ThreadingHTTPServer
from pathlib import Path
from queue import Empty, Full, Queue
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np

import lab_mic
from lab_dialog import CONSENT_QUESTION
from lab_tablet_scenario import CALLERS, ITEMS, STATES, Scenario
from lockerbot_voice.answers import short_answer
from lockerbot_voice.contextual_stt import build_bias_prompt
from lockerbot_voice.nlu import build_pipeline

from lab_entry_vision import LabVision, LabVisionError
from lab_web import CAMERA_PHASES, FRAME_BYTES, NAMES, Panel, ROOT, handler_for


SAMPLE_CARD_XYZ_MM = (340, -120, 165)
DONE_HOLD_SECONDS = 5
ACTIONS = {"idle": "start", "intent": "check-in", "consent": "consent", "done": "reset"}
ASSETS = Path(__file__).with_suffix("")
EDITABLE = {"idle", "done"}
VOICE_DIR = Path(__file__).resolve().parent / "voice"
if str(VOICE_DIR) not in sys.path:
    sys.path.insert(0, str(VOICE_DIR))


class PreviewReset(Exception):
    """Raised when the user requests returning to idle during an active reply turn."""


class PreviewSpeaker:
    """Play robot replies through the laptop audio using the same Edge/OpenAI/spd-say chain."""

    def __init__(self, stop, enabled=True):
        self.stop = stop
        self.enabled = enabled
        self._lock = Lock()
        self._proc = None
        self._gen = 0
        self._worker = None

    def interrupt(self):
        with self._lock:
            self._gen += 1
            proc = self._proc
            self._proc = None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                proc.kill()

    def _run_player(self, cmd, gen):
        with self._lock:
            if not self.enabled or self.stop.is_set() or gen != self._gen:
                return False
            proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self._proc = proc
        try:
            while proc.poll() is None:
                if self.stop.wait(.05):
                    proc.terminate()
                    break
                with self._lock:
                    if gen != self._gen:
                        proc.terminate()
                        break
            return proc.returncode == 0
        finally:
            with self._lock:
                if self._proc is proc:
                    self._proc = None

    def say(self, text):
        if not self.enabled or not text or self.stop.is_set():
            return
        if self._worker is None:
            import lab_voice_worker
            self._worker = lab_voice_worker
        worker = self._worker
        with self._lock:
            self._gen += 1
            gen = self._gen
            old = self._proc
            self._proc = None
        if old is not None and old.poll() is None:
            old.terminate()
        ffplay = shutil.which("ffplay")
        if ffplay:
            for loader in (
                lambda: worker.edge_audio(text),
                lambda: self._openai_wav(worker, text),
            ):
                if self.stop.is_set():
                    return
                try:
                    audio = loader()
                except Exception as error:  # noqa: BLE001 - fall back across TTS engines
                    print(f"[TTS 건너뜀] {type(error).__name__}: {error}", file=sys.stderr, flush=True)
                    continue
                if audio is None:
                    continue
                if isinstance(audio, tuple):
                    path, tmpdir = audio
                    try:
                        if self._run_player([ffplay, "-nodisp", "-autoexit", "-loglevel", "quiet",
                                             "-af", f"atempo={worker.TTS_SPEED}", str(path)], gen):
                            return
                    finally:
                        tmpdir.cleanup()
                elif self._run_player([ffplay, "-nodisp", "-autoexit", "-loglevel", "quiet", str(audio)], gen):
                    return
        spd = shutil.which("spd-say")
        if spd and not self.stop.is_set():
            self._run_player([spd, "-w", "-r", "50", "-l", "ko", text], gen)

    @staticmethod
    def _openai_wav(worker, text):
        tmpdir = TemporaryDirectory()
        path = Path(tmpdir.name) / "say.wav"
        try:
            if not worker.synthesize_openai(text, path):
                tmpdir.cleanup()
                return None
        except Exception:
            tmpdir.cleanup()
            raise
        return path, tmpdir


class PreviewPanel(Panel):
    def __init__(self, db=None):
        super().__init__(db, local_mic=True)
        self.actions = Queue(maxsize=1)
        self.scenario = Scenario()
        self.speaker = None
        self.mic_enabled = False
        self.mic_label = ""
        self.mic_error = ""
        self.stt_backend = ""
        self.nlu_mode = "rules+neuro"
        self.mic_level = 0
        self.heard = ""
        self.turns = []
        self.input_source = ""

    def attendance(self):
        with self.condition:
            return self.scenario.records()

    def request(self, action, data):
        with self.condition:
            phase = self.state["phase"]
            if action == "configure":
                if phase not in EDITABLE or not self.actions.empty():
                    return False
                self.scenario.configure(data)
                self.heard = ""
                self.drop_images()
                idle(self)
                return True
            if action == "mic":
                if type(data["enabled"]) is not bool:
                    raise ValueError("마이크 상태를 확인해 주세요.")
                self.mic_enabled = data["enabled"]
                self.mic_error = ""
                self.mic_level = 0
                self.frames.clear()
                self.condition.notify_all()
                return True
            text = None
            if action == "text":
                text = data["text"]
                if not isinstance(text, str) or not 0 < len(text.strip()) <= 500:
                    raise ValueError("1~500자의 문장을 입력해 주세요.")
                if phase not in EDITABLE | {"intent", "consent"} or not self.state["listening"]:
                    return False
            elif action == "reset":
                if not (phase == "done" or (phase in {"intent", "consent"} and self.state["listening"])):
                    return False
            elif not (ACTIONS.get(phase) == action or phase == "done" and action == "start"):
                return False
            elif action in {"check-in", "consent"} and not self.state["listening"]:
                return False
            try:
                self.actions.put_nowait((action, text.strip() if text else None))
            except Full:
                return False
            self.condition.notify_all()
            return True

    def record_turn(self, text, trace, plan=None):
        with self.condition:
            self.turns = [{"text": text, "source": self.input_source or "버튼",
                           "trace": trace, "plan": plan}, *self.turns[:7]]

    def diagnostics(self):
        return dict(caller=self.scenario.caller, people=self.scenario.people, phase=self.state["phase"],
                    listening=self.state["listening"], message=self.state["message"],
                    mic=self.mic_enabled, mic_label=self.mic_label, mic_error=self.mic_error,
                    stt_backend=self.stt_backend, nlu_mode=self.nlu_mode, mic_level=self.mic_level, heard=self.heard,
                    turns=self.turns, callers=CALLERS,
                    names=NAMES, items=ITEMS, states=STATES)

    def speak(self, text):
        if self.speaker is not None and text:
            self.speaker.say(text)

    def say_and_speak(self, text):
        self.say(text)
        self.speak(text)

    def say_during(self, text, seconds, wait=time.sleep):
        self.say(text)
        if self.speaker is None or not text:
            wait(seconds)
            return
        thread = Thread(target=self.speaker.say, args=(text,), daemon=True)
        thread.start()
        try:
            wait(seconds)
        finally:
            thread.join()


class _FaceBoxSink:
    """Capture face detection boxes from LabVision.get_face() without replacing the 30 FPS stream."""

    def __init__(self, camera):
        self.camera = camera

    def publish(self, _frame, faces=None, **_kwargs):
        self.camera.set_faces(faces or ())


class WebcamFace(LabVision):
    """Initialize only the state needed by the shared face recognition path."""

    def __init__(self, panel, camera, face_db):
        self._lock = Lock()
        self._frame_lock = Lock()
        self._panel = panel
        self._tablet = _FaceBoxSink(self)
        self._preview_enabled = False
        self._load_face({"db": face_db, "cpu": True, "camera": camera})
        source = self._webcam_source(camera)
        self.camera = cv2.VideoCapture(source, cv2.CAP_V4L2)
        if not self.camera.isOpened():
            self.camera.release()
            raise LabVisionError(f"웹캠을 열 수 없습니다: {source}")
        self.camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.camera.set(cv2.CAP_PROP_FPS, 30)
        self.camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._latest = None
        self._latest_seq = 0
        self._last_analyzed_seq = -1
        self._latest_faces = ([], 0.0)
        self._read_error = None
        self._capture_stop = Event()
        self._capture_thread = Thread(target=self._capture_loop, name="webcam-capture", daemon=True)
        self._capture_thread.start()

    def _capture_loop(self):
        was_active = False
        while not self._capture_stop.is_set():
            active = (self._panel.scenario.caller == "webcam"
                      and self._panel.state["phase"] in CAMERA_PHASES)
            if not active:
                was_active = False
                self._capture_stop.wait(.05)
                continue
            if not was_active:
                for _ in range(2):
                    self.camera.grab()
                was_active = True
            ok, image = self.camera.read()
            if not ok or image is None:
                with self._frame_lock:
                    self._read_error = "웹캠 영상을 읽지 못했습니다."
                self._capture_stop.wait(.05)
                continue
            with self._frame_lock:
                self._latest = image
                self._latest_seq += 1
                self._read_error = None

    def set_faces(self, faces):
        with self._frame_lock:
            self._latest_faces = (list(faces), time.monotonic())

    def current_faces(self, max_age=0.8):
        with self._frame_lock:
            faces, at = self._latest_faces
            return list(faces) if time.monotonic() - at <= max_age else []

    def latest_frame(self):
        with self._frame_lock:
            if self._latest is None:
                return None, 0, self._read_error
            return self._latest.copy(), self._latest_seq, self._read_error

    def get_face(self, *args, **kwargs):
        self.set_faces(())
        self._last_analyzed_seq = -1
        return super().get_face(*args, **kwargs)

    def _read_face(self):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            with self._frame_lock:
                error = self._read_error
                image = self._latest
                seq = self._latest_seq
                if image is not None and seq != self._last_analyzed_seq:
                    self._last_analyzed_seq = seq
                    return image.copy()
            if error:
                raise LabVisionError(error)
            time.sleep(0.01)
        raise LabVisionError("웹캠 영상을 읽지 못했습니다.")

    def close(self):
        self._capture_stop.set()
        self._capture_thread.join(timeout=2)
        self.camera.release()


def idle(panel, text="헬로 로키라고 불러 주세요.", *, speak=False):
    if speak and text:
        panel.update(phase="idle", task=None, step=None, user=None, listening=None)
        panel.say_and_speak(text)
        panel.update(listening="wake")
        return
    panel.update(phase="idle", task=None, step=None, user=None, listening="wake")
    panel.say(text)


def recognize_caller(panel, recognize):
    panel.update(phase="face", listening=None)
    panel.say("카메라를 바라봐 주세요.")
    speaker = None
    if panel.speaker is not None:
        speaker = Thread(target=panel.speak, args=("카메라를 바라봐 주세요.",), daemon=True)
        speaker.start()
    try:
        user = recognize()
    except LabVisionError as error:
        if speaker is not None:
            speaker.join()
        idle(panel, "얼굴을 확인하지 못했어요. 다시 호출해 주세요.", speak=True)
        print(f"[미리보기] {error}", flush=True)
        return False
    if speaker is not None:
        speaker.join()
    if user not in NAMES:
        idle(panel, "등록된 얼굴을 확인하지 못했어요. 다시 호출해 주세요.", speak=True)
        print(f"[미리보기] 등록 얼굴 불일치: {user!r}", flush=True)
        return False

    return user


def simulate_card(panel, user, confirm, wait):
    name = NAMES[user]
    panel.update(phase="card", task="CHECK_IN", listening=None)
    panel.say_during(f"출근을 도와드릴게요. {name}님의 출입증을 카메라에 보여 주세요.", 3, wait)
    panel.update(phase="consent", listening=None)
    if not confirm(f"{name}님 출입증이 확인됐어요. 출입증과 맡기실 물품을 보관할까요?"):
        return False
    panel.update(phase="card_pose", listening=None)
    panel.say_during("카드를 로봇 방향으로 기울여 고정하고 손을 빼 주세요.", 3, wait)
    print(f"[미리보기] 카드 좌표 계산 완료 (모의 XYZ, mm): {SAMPLE_CARD_XYZ_MM}", flush=True)
    panel.update(phase="working", step="badge")
    panel.say("출입증 위치를 확인했어요. 카드를 가져갈게요.")
    return True


def run_conversation(panel, recognize, hear, interpret, wait=time.sleep, first_text=None):
    scenario = panel.scenario
    caller = scenario.caller
    if caller == "visitor":
        idle(panel, "미등록 사용자입니다. 출입과 보관 물품 반납을 진행할 수 없어요.", speak=True)
        return
    if caller == "webcam":
        user = recognize_caller(panel, recognize)
    else:
        panel.update(phase="face", listening=None)
        panel.say_during(f"{NAMES[caller]}님으로 가상 얼굴 확인 중이에요.", .6, wait)
        user = caller
    if not user:
        return
    panel.update(phase="intent", user=user, listening=None)
    panel.say_and_speak(f"안녕하세요, {NAMES[user]}님. 만나서 반가워요. 오늘은 어떤 일로 오셨나요?")
    context = scenario.context(user)
    pending = None

    def confirm(question, offer):
        panel.update(listening=None)
        panel.say_and_speak(question)
        for _ in range(2):
            text = hear(context)
            if text:
                answer = short_answer(text)
                trace = ({"stage": "rules", "parsed": {"intent": answer}}
                         if answer else interpret(text, context, offer))
                panel.record_turn(text, trace)
                if trace["parsed"]["intent"] in ("YES", "NO"):
                    return trace["parsed"]["intent"] == "YES"
            panel.update(listening=None)
            panel.say_and_speak("수락 또는 거절 의사를 말씀해 주세요.")
        return False

    try:
        for turn in range(12):
            text = first_text if turn == 0 and first_text else hear(context)
            if not text:
                idle(panel, "용건을 확인하지 못했어요. 헬로 로키라고 다시 불러 주세요.", speak=True)
                return
            panel.update(listening=None)
            panel.say("요청하신 내용을 확인하고 있어요.")
            answer = short_answer(text) if pending else None
            trace = ({"stage": "rules", "parsed": {"intent": answer}}
                     if answer else interpret(text, context, pending))
            parsed = trace["parsed"]
            if parsed.get("needs_confirmation") and parsed.get("confirmation_question"):
                panel.record_turn(text, trace)
                question = parsed["confirmation_question"]
                if not confirm(question, question):
                    panel.say_and_speak("알겠어요. 원하시는 용건이나 물품을 다시 말씀해 주세요.")
                    continue
            plan = scenario.plan(user, parsed, pending, context)
            action = plan["action"]
            pending = plan.get("pending")
            panel.record_turn(text, trace, plan)
            if action == "CANCEL":
                idle(panel, plan["reply"], speak=True)
                return
            if action == "CHECK_IN":
                if not simulate_card(panel, user, lambda q: confirm(q, CONSENT_QUESTION), wait):
                    idle(panel, "알겠어요. 보관 작업 없이 대기할게요.", speak=True)
                    return
                panel.say_during("출입증 위치를 확인했어요. 카드를 가져갈게요.", 1.5, wait)
            elif not (action in ("RESUME", "GO_OUT", "CHECK_OUT") or (action == "RETURN" and plan["items"])):
                panel.say_and_speak(plan["reply"])
                continue
            elif pending and confirm(plan["reply"], pending):
                plan = {**plan, "items": list(dict.fromkeys([*plan["items"], pending])),
                        "reply": f"{ITEMS[pending]}도 함께 돌려드릴게요."}
                panel.record_turn(text, trace, plan)

            task = "RETURN" if action == "RESUME" else ("RETRIEVE_ITEMS" if action == "RETURN" else action)
            panel.update(phase="working", task=task, step="scan", listening=None)
            panel.say_during(plan["reply"] if action != "CHECK_IN" else "트레이에 놓은 물품을 확인할게요.", 1.5, wait)
            if (action in ("CHECK_IN", "RESUME") and scenario.people[user]["tray"]) or plan["items"]:
                panel.update(step="store")
                wait(1.5)
            if action == "CHECK_OUT":
                panel.update(step="badge")
                wait(1.5)
            done_text = f"가상 {dict(CHECK_IN='출근', RESUME='복귀', GO_OUT='외출', CHECK_OUT='퇴근', RETURN='물품 반환')[action]} 처리를 마쳤어요."
            with panel.condition:
                scenario.finish(user, plan)
                panel.update(phase="done", listening=None, step=None, return_in=DONE_HOLD_SECONDS)
                panel.say(done_text)
            panel.speak(done_text)
            panel.update(listening="wake", return_after=DONE_HOLD_SECONDS)
            return
        idle(panel, "새 요청은 헬로 로키라고 다시 불러 주세요.", speak=True)
    except PreviewReset:
        if panel.speaker is not None:
            panel.speaker.interrupt()
        panel.heard = ""
        panel.drop_images()
        idle(panel)


def preview_handler(panel):
    class Handler(handler_for(panel)):
        def do_GET(self):
            route = self.path.partition("?")[0]
            if route == "/":
                html = (ROOT / "static" / "index.html").read_text()
                controls = (ASSETS / "controls.html").read_text()
                self.send(200, html.replace("</body>", controls + "\n</body>").encode(), "text/html; charset=utf-8")
            elif route == "/preview/state":
                with panel.condition:
                    self.reply(200, panel.diagnostics())
            elif route in ("/preview/controls.js", "/preview/controls.css"):
                asset = ASSETS / route.rsplit("/", 1)[1]
                mime = "text/javascript" if asset.suffix == ".js" else "text/css"
                self.send(200, asset.read_bytes(), mime + "; charset=utf-8")
            elif route == "/admin":
                self.send(404)
            else:
                super().do_GET()

        def do_POST(self):
            if not self.path.startswith("/preview/"):
                return super().do_POST()
            if not self.local_admin() or self.headers.get("Origin") != f"http://{self.headers.get('Host')}":
                return self.send(403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 <= size <= 4096:
                    return self.send(400)
                data = json.loads(self.rfile.read(size)) if size else {}
                if not isinstance(data, dict):
                    return self.send(400)
                accepted = panel.request(self.path.removeprefix("/preview/"), data)
            except (KeyError, TypeError, ValueError) as error:
                return self.reply(400, {"error": str(error)})
            self.send(204 if accepted else 409)

    return Handler


def show_camera(panel, get_camera, stop):
    last_seq = -1
    while not stop.wait(.033):
        camera = get_camera()
        if camera is None:
            continue
        phase = panel.state["phase"]
        if panel.scenario.caller != "webcam" or phase not in CAMERA_PHASES:
            continue
        frame, seq, error = camera.latest_frame()
        if error and frame is None:
            print(f"[미리보기] {error}", file=sys.stderr)
            return
        if frame is None or seq == last_seq:
            continue
        last_seq = seq
        if phase == "face":
            panel.publish(frame, faces=camera.current_faces())
        elif phase == "card" and panel.state["user"]:
            h, w = frame.shape[:2]
            cards = [{"box": (w * .34, h * .52, w * .66, h * .83),
                      "label": panel.state["user"] + "_card"}]
            panel.publish(frame, cards=cards)
        else:
            panel.publish(frame)


class PreviewVoice:
    def __init__(self, panel, stop, mic, gain):
        self.panel = panel
        self.stop = stop
        self.mic = mic
        self.gain = gain
        self.voice = None

    def capture(self):
        panel = self.panel
        while not self.stop.is_set():
            with panel.condition:
                panel.condition.wait_for(lambda: panel.mic_enabled or self.stop.is_set(), timeout=.5)
                if not panel.mic_enabled or self.stop.is_set():
                    continue
            try:
                device, label, _ = lab_mic.resolve(self.mic)
                if device is None:
                    import sounddevice
                    label = f"시스템 기본 마이크 ({sounddevice.query_devices(None, 'input')['name']})"
                with closing(lab_mic.frames(FRAME_BYTES, device, self.gain)) as stream:
                    for index, (frame, overflow) in enumerate(stream):
                        if self.stop.is_set() or not panel.mic_enabled:
                            break
                        if index == 0:
                            with panel.condition:
                                panel.mic_label = label
                            print(f"[마이크] {label}", flush=True)
                        if not overflow:
                            if index % 3 == 0:
                                samples = np.frombuffer(frame, dtype="<i2").astype(np.float32) / 32768
                                with panel.condition:
                                    panel.mic_level = round(100 * min(1., 5 * float(np.sqrt(np.mean(samples ** 2)))))
                            panel.receive(frame, local=True)
            except Exception as error:
                with panel.condition:
                    panel.mic_enabled = False
                    panel.mic_error = str(error)
                print(f"[마이크] {error}", file=sys.stderr, flush=True)

    def listen(self, mode, context=None, timeout=None):
        panel = self.panel
        ready = False
        reply = mode == "reply"
        deadline = time.monotonic() + timeout if timeout else None
        with panel.condition:
            panel.frames.clear()
            panel.state["listening"] = mode
            panel.condition.notify_all()
        try:
            while not self.stop.is_set() and (deadline is None or time.monotonic() < deadline):
                with panel.condition:
                    panel.condition.wait_for(lambda: not panel.actions.empty() or panel.frames or self.stop.is_set(), .2)
                    try:
                        action, text = panel.actions.get_nowait()
                    except Empty:
                        action, text = None, None
                    frame = panel.frames.popleft() if panel.frames else None
                    if not panel.mic_enabled:
                        frame = None
                        ready = False
                    if not reply and action in ("start", "text"):
                        panel.heard = ""
                        panel.drop_images()
                        panel.update(phase="waking", user=None, task=None, step=None)
                    if text:
                        panel.heard = text
                if action:
                    panel.input_source = "키보드" if action == "text" else "버튼"
                    return action, text
                if frame is None:
                    continue
                try:
                    if self.voice is None:
                        from voice_input import VoiceSession
                        self.voice = VoiceSession(stt_backend=os.environ["LOCKERBOT_STT_BACKEND"])
                        panel.stt_backend = self.voice.active_backend
                    if not ready:
                        if context:
                            self.voice.set_bias_prompt(build_bias_prompt([item["name"] for item in context["stored_items"]]))
                        self.voice.ready(follow_up=reply)
                        ready = True
                    event = self.voice.feed(frame)
                except Exception as error:
                    with panel.condition:
                        panel.mic_error = str(error)
                        panel.frames.clear()
                        if self.voice is None:
                            panel.mic_enabled = False
                    ready = False
                    print(f"[음성 인식] {error}", file=sys.stderr, flush=True)
                    continue
                if not event:
                    continue
                kind, transcript = event
                if kind == "timeout":
                    ready = False
                if kind == "partial" and reply and transcript:
                    with panel.condition:
                        panel.heard = transcript
                if (kind == "wake" and not reply) or (kind == "result" and reply):
                    with panel.condition:
                        if not panel.mic_enabled:
                            continue
                        panel.mic_error = ""
                        panel.input_source = "노트북 마이크"
                        if not reply:
                            panel.heard = ""
                            panel.drop_images()
                            panel.update(phase="waking", user=None, task=None, step=None)
                            print("[음성 인식] 헬로 로키 감지", flush=True)
                            return "start", None
                        panel.heard = transcript
                    print(f"[STT] {transcript}", flush=True)
                    return "text", transcript
            return None, None
        finally:
            with panel.condition:
                panel.state["listening"] = None
                panel.frames.clear()

    def hear(self, context):
        action, text = self.listen("reply", context, timeout=45)
        if action == "reset":
            raise PreviewReset()
        return {"check-in": "출근할게요", "consent": "네, 맡길게요"}.get(action, text)


def main():
    project = ROOT.parents[1]
    original = Path.home() / "ws_cobot_pjt2"
    default_db = project / "training/face_recognition_test/face_db_insightface.npz"
    if not default_db.is_file():
        default_db = original / default_db.relative_to(project)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="0", help="웹캠 번호, /dev/videoN 또는 장치 이름")
    parser.add_argument("--face-db", type=Path, default=default_db)
    parser.add_argument("--caller", choices=CALLERS, default="webcam", help="시작할 때 선택된 호출자")
    parser.add_argument("--mic", default="default", help="시스템 기본 입력 또는 마이크 이름/장치 번호")
    parser.add_argument("--mic-gain", type=float, default=1., help="마이크 소프트웨어 증폭")
    parser.add_argument("--stt", choices=("whisper", "sherpa"), default="sherpa",
                        help="로컬 Sherpa (기본) 또는 OpenAI Whisper")
    parser.add_argument("--nlu", choices=("rules+neuro", "rules"), default="rules+neuro",
                        help="현재 고도화 해석 (기본) 또는 로컬 규칙만")
    parser.add_argument("--env-file", type=Path, default=project / ".env" if (project / ".env").is_file() else original / ".env")
    parser.add_argument("--no-voice", action="store_true", help="TTS 음성 안내 끄기")
    parser.add_argument("--port", type=int, default=8769)
    parser.add_argument("--chrome", action=argparse.BooleanOptionalAction, default=False,
                        help="Chrome 미리보기 창도 열기 (기본: 서버만 실행)")
    args = parser.parse_args()
    chrome = shutil.which("google-chrome") or shutil.which("chromium") or shutil.which("chromium-browser")
    if args.chrome and not chrome:
        parser.error("Chrome을 찾지 못했습니다. --chrome 없이 실행하면 서버만 시작합니다.")

    from dotenv import load_dotenv
    load_dotenv(args.env_file)
    os.environ["LOCKERBOT_STT_BACKEND"] = args.stt
    model = Path("models/sherpa-onnx-streaming-zipformer-korean-2024-06-16")
    if not (project / model).is_dir() and (original / model).is_dir():
        os.environ.setdefault("LOCKERBOT_ASR_MODEL", str(original / model))
    pipeline = build_pipeline(args.nlu, env_file=args.env_file, model=os.environ.get("OPENAI_MODEL") or None)

    def interpret(text, context, pending):
        stored = [item["kind"] for item in context["stored_items"]]
        trace = pipeline(text, pending, stored or None, lambda _: context).as_dict()
        if trace["parsed"]["intent"] in ("YES", "NO") and not pending:
            trace["parsed"] = {**trace["parsed"], "intent": "UNKNOWN"}
        return trace

    panel = PreviewPanel()
    panel.nlu_mode = args.nlu
    panel.scenario.caller = args.caller
    stop = Event()
    panel.speaker = PreviewSpeaker(stop, enabled=not args.no_voice)
    idle(panel)
    camera = None
    voice = PreviewVoice(panel, stop, args.mic, args.mic_gain)
    browser = None

    def recognize():
        nonlocal camera
        if camera is None:
            camera = WebcamFace(panel, args.camera, args.face_db)
        return camera.get_face()

    with TemporaryDirectory(prefix="lockerbot-tablet-") as tmp:
        with ThreadingHTTPServer(("127.0.0.1", args.port), preview_handler(panel)) as server:
            url = f"http://127.0.0.1:{server.server_port}/"
            web_thread = Thread(target=server.serve_forever, daemon=True)
            camera_thread = Thread(target=show_camera, args=(panel, lambda: camera, stop), daemon=True)
            mic_thread = Thread(target=voice.capture, daemon=True)
            for thread in (web_thread, camera_thread, mic_thread):
                thread.start()
            print(f"=============== 태블릿 음성·상황 미리보기 ===============\n{url}\n종료: Ctrl+C", flush=True)
            try:
                if args.chrome:
                    browser = subprocess.Popen([
                        chrome, f"--app={url}", f"--user-data-dir={tmp}/chrome",
                        "--window-size=1280,800", "--force-device-scale-factor=1",
                        "--no-first-run", "--no-default-browser-check",
                    ], stderr=subprocess.DEVNULL)
                while True:
                    wait_return = None
                    with panel.condition:
                        if panel.state["phase"] == "done" and panel.return_deadline is not None:
                            wait_return = max(.05, panel.return_deadline - time.monotonic())
                    action, text = voice.listen("wake", timeout=wait_return)
                    if action is None:
                        if panel.state["phase"] == "done":
                            idle(panel)
                        continue
                    if action == "reset":
                        idle(panel)
                    elif action in ("start", "text"):
                        try:
                            run_conversation(panel, recognize, voice.hear, interpret, first_text=text)
                        except Exception as error:
                            print(f"[미리보기] {error}", file=sys.stderr, flush=True)
                            idle(panel, f"테스트 중 오류가 발생했어요. {type(error).__name__}: {error}")
            except KeyboardInterrupt:
                pass
            finally:
                stop.set()
                panel.speaker.interrupt()
                with panel.condition:
                    panel.condition.notify_all()
                server.shutdown()
                for thread in (web_thread, camera_thread, mic_thread):
                    thread.join(timeout=2)
                if camera is not None:
                    camera.close()
                if browser is not None and browser.poll() is None:
                    browser.terminate()


if __name__ == "__main__":
    try:
        main()
    except (LabVisionError, OSError) as error:
        raise SystemExit(f"[태블릿 미리보기] {error}") from error
