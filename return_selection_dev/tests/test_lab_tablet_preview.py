from unittest.mock import Mock

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from lab_tablet_preview import PreviewPanel, recognize_caller, simulate_card
from lab_entry_vision import LabVisionTimeout


def test_check_in_requires_real_face_before_simulating_two_card_steps():
    panel = PreviewPanel()
    face = Mock(return_value="jihwan")
    screens = []
    confirmations = []

    def confirm(question):
        confirmations.append((panel.state["phase"], question))
        return True

    def wait(seconds):
        screens.append((panel.state["phase"], seconds))

    user = recognize_caller(panel, face)
    panel.update(user=user)
    assert simulate_card(panel, user, confirm, wait)
    face.assert_called_once()
    assert len(confirmations) == 1 and confirmations[0][0] == "consent"
    assert screens == [("card", 3), ("card_pose", 3)]
    assert (panel.state["user"], panel.state["phase"], panel.state["step"]) == ("jihwan", "working", "badge")


def test_failed_face_returns_to_idle_without_simulating_a_card():
    panel = PreviewPanel()
    assert not recognize_caller(panel, Mock(side_effect=LabVisionTimeout("timeout")))
    assert panel.state["phase"] == "idle"
    assert panel.state["user"] is None


def test_scenario_keeps_each_owners_inventory_and_enforces_checkout_badge():
    from lab_tablet_scenario import Scenario

    scenario = Scenario()
    scenario.configure({"caller": "jihwan", "user": "jihwan", "attendance": "AT_WORK",
                        "stored": {"badge": "card", "lip": "1", "car_key": "2"}, "tray": []})
    scenario.configure({"caller": "jihwan", "user": "soeun", "attendance": "AT_WORK",
                        "stored": {"car_key": "1"}, "tray": []})
    reply = scenario.plan("jihwan", {"intent": "CHECK_OUT", "scope": "ALL", "exclude": ["badge", "lip"]})
    assert set(reply["items"]) == {"badge", "car_key"}
    scenario.finish("jihwan", reply)
    assert scenario.people["jihwan"]["attendance"] == "OFF_DUTY"
    assert scenario.people["jihwan"]["stored"] == {"lip": "1"}
    assert scenario.people["soeun"]["stored"] == {"car_key": "1"}


def test_scenario_arrival_changes_with_current_attendance_and_query_stays_personal():
    from lab_tablet_scenario import Scenario

    scenario = Scenario()
    scenario.configure({"caller": "jihwan", "user": "jihwan", "attendance": "OUTSIDE",
                        "stored": {"lip": "2"}, "tray": ["car_key"]})
    scenario.configure({"caller": "jihwan", "user": "soeun", "attendance": "AT_WORK",
                        "stored": {"earphone": "1"}, "tray": []})
    context = scenario.context("jihwan")
    assert [(item["kind"], item["loc_label"]) for item in context["stored_items"]] == [("lip", "2층 서랍")]
    assert scenario.plan("jihwan", {"intent": "ARRIVAL"})["action"] == "RESUME"
    assert "2층 서랍" in scenario.plan("jihwan", {"intent": "QUERY", "query_type": "ITEM_LOCATION",
                                              "query_items": ["lip"]}, context=context)["reply"]
    assert scenario.plan("soeun", {"intent": "ARRIVAL"})["action"] == "ASK"


def test_preview_rejects_an_outside_caller_before_interpreting_any_request():
    from lab_tablet_preview import run_conversation

    panel = PreviewPanel()
    panel.scenario.caller = "visitor"
    recognize, hear, interpret = Mock(), Mock(), Mock()
    run_conversation(panel, recognize, hear, interpret)
    recognize.assert_not_called()
    hear.assert_not_called()
    interpret.assert_not_called()
    assert panel.state["phase"] == "idle"
    assert "미등록" in panel.state["message"]


def test_preview_voice_imports_voice_session_and_handles_wake_partial_and_result(monkeypatch):
    from threading import Event, Thread
    import time
    from unittest.mock import patch
    import lab_tablet_preview as preview
    import voice_input

    class FakeVoiceSession:
        def __init__(self, stt_backend=None):
            self.active_backend = stt_backend or "sherpa"
            self.bias = None
            self.events = iter([("wake", ""), ("partial", "출근"), ("result", "출근할게요")])

        def set_bias_prompt(self, prompt):
            self.bias = prompt

        def ready(self, follow_up=False):
            pass

        def feed(self, frame):
            return next(self.events, None)

    monkeypatch.setenv("LOCKERBOT_STT_BACKEND", "sherpa")
    panel = PreviewPanel()
    panel.mic_enabled = True
    voice = preview.PreviewVoice(panel, Event(), "default", 1.0)

    def feed_when_listening(expected_mode, count):
        with panel.condition:
            panel.condition.wait_for(lambda: panel.state["listening"] == expected_mode, timeout=1)
        for _ in range(count):
            panel.receive(b"\x00" * preview.FRAME_BYTES, local=True)
            time.sleep(0.01)

    with patch.object(voice_input, "VoiceSession", FakeVoiceSession):
        Thread(target=feed_when_listening, args=("wake", 1), daemon=True).start()
        assert voice.listen("wake", timeout=1) == ("start", None)
        assert panel.stt_backend == "sherpa"
        assert panel.state["phase"] == "waking"
        Thread(target=feed_when_listening, args=("reply", 2), daemon=True).start()
        assert voice.hear({"stored_items": [{"name": "립밤"}]}) == "출근할게요"
        assert panel.heard == "출근할게요"


def test_configure_from_done_resets_panel_to_idle_for_next_wake():
    panel = PreviewPanel()
    panel.update(phase="done", task="CHECK_IN", user="jihwan", listening="wake")
    assert panel.request("configure", {
        "caller": "soeun", "user": "soeun", "attendance": "AT_WORK",
        "stored": {"badge": "card", "lip": "1"}, "tray": []
    })
    assert panel.state["phase"] == "idle"
    assert panel.state["user"] is None
    assert panel.state["task"] is None
    assert panel.state["listening"] == "wake"
    assert panel.scenario.caller == "soeun"


def test_reset_during_intent_returns_conversation_to_idle():
    from threading import Event, Thread
    import lab_tablet_preview as preview

    panel = PreviewPanel()
    panel.scenario.caller = "jihwan"
    voice = preview.PreviewVoice(panel, Event(), "default", 1.0)

    def send_reset():
        with panel.condition:
            panel.condition.wait_for(
                lambda: panel.state["phase"] == "intent" and panel.state["listening"] == "reply",
                timeout=1,
            )
        assert panel.request("reset", {})

    Thread(target=send_reset, daemon=True).start()
    preview.run_conversation(panel, Mock(), voice.hear, Mock(), wait=lambda _: None)
    assert panel.state["phase"] == "idle"
    assert panel.state["listening"] == "wake"


def test_speaker_speaks_without_mic_overlap_and_skips_idle_banner():
    from threading import Event
    import lab_tablet_preview as preview

    panel = PreviewPanel()
    panel.scenario.caller = "jihwan"
    events = []

    class FakeSpeaker:
        def say(self, text):
            events.append((text, panel.state["listening"]))

        def interrupt(self):
            events.append(("interrupt", panel.state["listening"]))

    panel.speaker = FakeSpeaker()
    preview.idle(panel)
    assert events == []

    answers = iter(["출근할게요", "네, 맡길게요"])

    def hear(_context):
        events.append(("hear", panel.state["listening"]))
        return next(answers)

    def interpret(text, _context, _pending):
        return {"parsed": {"intent": "CHECK_IN", "scope": "DEFAULT", "include": [], "exclude": []}}

    preview.run_conversation(panel, Mock(), hear, interpret, wait=lambda _: None)
    spoken = [(t, l) for t, l in events if t not in ("hear", "interrupt")]
    assert spoken
    assert all(listening is None for _, listening in spoken)
    assert any("가상 출근 처리를 마쳤어요" in t for t, _ in spoken)
    assert panel.state["phase"] == "done"
    assert panel.state["listening"] == "wake"


def test_preview_speaker_plays_cached_edge_audio_and_falls_back(monkeypatch, tmp_path):
    from threading import Event
    from unittest.mock import patch
    import lab_tablet_preview as preview
    import lab_voice_worker

    clip = tmp_path / "say.mp3"
    clip.write_bytes(b"mp3")
    calls = []

    class FakeProc:
        returncode = 0

        def poll(self):
            return 0

        def terminate(self):
            pass

        def wait(self, timeout=None):
            return 0

    speaker = preview.PreviewSpeaker(Event(), enabled=True)
    with (patch("lab_tablet_preview.shutil.which", side_effect=lambda cmd: "/usr/bin/ffplay" if cmd == "ffplay" else None),
          patch.object(lab_voice_worker, "edge_audio", return_value=clip),
          patch("lab_tablet_preview.subprocess.Popen", side_effect=lambda cmd, **kw: (calls.append(cmd), FakeProc())[1])):
        speaker.say("안녕하세요")
    assert calls == [["/usr/bin/ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", str(clip)]]


def test_scenario_preserves_neuro_ask_question():
    from lab_tablet_scenario import Scenario

    scenario = Scenario()
    reply = scenario.plan("jihwan", {"intent": "UNKNOWN", "goal": {"route": "ASK_USER", "question": "어떤 물품을 꺼내 드릴까요?"}})
    assert reply["action"] == "ASK"
    assert reply["reply"] == "어떤 물품을 꺼내 드릴까요?"


def test_show_camera_publishes_full_rate_during_face_and_card_without_locking_insightface():
    from threading import Event, Thread
    import numpy as np
    import lab_tablet_preview as preview

    panel = PreviewPanel()
    panel.scenario.caller = "webcam"
    panel.update(phase="face", user="jihwan")
    stop = Event()
    frame = np.zeros((72, 128, 3), np.uint8)
    published = []

    class FakeCamera:
        def __init__(self):
            self.seq = 0

        def latest_frame(self):
            self.seq += 1
            if self.seq >= 2:
                panel.update(phase="card")
            if self.seq >= 4:
                stop.set()
            return frame, self.seq, None

        def current_faces(self):
            return [{"bbox": (10, 10, 50, 60), "name": "jihwan"}]

    orig_publish = panel.publish
    def capture_publish(img, faces=None, *, cards=None, **kw):
        published.append((panel.state["phase"], faces, cards))
        orig_publish(img, faces, cards=cards, **kw)

    panel.publish = capture_publish
    cam = FakeCamera()
    t = Thread(target=preview.show_camera, args=(panel, lambda: cam, stop), daemon=True)
    t.start()
    t.join(timeout=2)
    assert any(p == "face" and faces for p, faces, _ in published)
    assert any(p == "card" and cards for p, _, cards in published)


def test_scenario_query_formats_badge_and_floor_combinations_naturally():
    from lab_tablet_scenario import Scenario

    scenario = Scenario()
    scenario.configure({"caller": "jihwan", "user": "jihwan", "attendance": "AT_WORK",
                        "stored": {"badge": "card", "car_key": "1", "lip": "2", "earphone": "2"}, "tray": []})
    reply = scenario.plan("jihwan", {"intent": "QUERY", "query_type": "STORED_LIST"})["reply"]
    assert reply == "출입증은 출입증 수납함에 있고, 차키는 1층 서랍에, 립밤과 이어폰은 2층 서랍에 보관 중이에요."
    item_reply = scenario.plan("jihwan", {"intent": "QUERY", "include": ["car_key"]})["reply"]
    assert item_reply == "차키는 1층 서랍에 보관 중이에요."


def test_preview_retrieves_requested_items_directly_without_changing_attendance():
    import lab_tablet_preview as preview

    panel = PreviewPanel()
    panel.scenario.configure({
        "caller": "jihwan", "user": "jihwan", "attendance": "AT_WORK",
        "stored": {"badge": "card", "lip": "1", "car_key": "2"}, "tray": [],
    })
    answers = iter(["립밤 줘"])
    interpret = lambda text, _ctx, _pending: {
        "parsed": {"intent": "RETURN", "scope": "ONLY", "include": ["lip"], "exclude": []}
    }
    preview.run_conversation(panel, Mock(), lambda _ctx: next(answers), interpret, wait=lambda _: None)
    assert panel.state["phase"] == "done"
    assert panel.state["task"] == "RETRIEVE_ITEMS"
    assert panel.scenario.people["jihwan"]["attendance"] == "AT_WORK"
    assert panel.scenario.people["jihwan"]["stored"] == {"badge": "card", "car_key": "2"}
    assert "물품 반환" in panel.state["message"]


def test_preview_proposes_item_for_need_and_retrieves_on_short_confirmation():
    import lab_tablet_preview as preview

    panel = PreviewPanel()
    panel.scenario.configure({
        "caller": "jihwan", "user": "jihwan", "attendance": "AT_WORK",
        "stored": {"badge": "card", "lip": "1"}, "tray": [],
    })
    answers = iter(["입술이 건조해", "응 꺼내줘"])
    interpret = Mock(return_value={
        "parsed": {"intent": "NEED", "need": "lip_care", "scope": "DEFAULT", "include": [], "exclude": []}
    })
    preview.run_conversation(panel, Mock(), lambda _ctx: next(answers), interpret, wait=lambda _: None)
    assert panel.state["phase"] == "done"
    assert panel.state["task"] == "RETRIEVE_ITEMS"
    assert panel.scenario.people["jihwan"]["attendance"] == "AT_WORK"
    assert panel.scenario.people["jihwan"]["stored"] == {"badge": "card"}
    interpret.assert_called_once()  # second turn ("응 꺼내줘") resolved directly via short_answer


def test_preview_keeps_listening_when_return_requests_badge_only():
    import lab_tablet_preview as preview

    panel = PreviewPanel()
    panel.scenario.configure({
        "caller": "jihwan", "user": "jihwan", "attendance": "AT_WORK",
        "stored": {"badge": "card", "lip": "1"}, "tray": [],
    })
    answers = iter(["출입증 줘", "그만할래"])
    responses = iter([
        {"parsed": {"intent": "RETURN", "scope": "ONLY", "include": ["badge"], "exclude": []}},
        {"parsed": {"intent": "CANCEL", "scope": "DEFAULT", "include": [], "exclude": []}},
    ])
    preview.run_conversation(panel, Mock(), lambda _ctx: next(answers), lambda *_a: next(responses), wait=lambda _: None)
    assert panel.state["phase"] == "idle"
    assert panel.scenario.people["jihwan"]["stored"] == {"badge": "card", "lip": "1"}
    assert any(t["plan"]["reply"] == "출입증은 퇴근할 때 돌려드릴게요." for t in panel.turns)


def test_done_countdown_ticks_and_clears_on_idle():
    import time
    import lab_tablet_preview as preview

    panel = PreviewPanel()
    panel.update(phase="done", task="CHECK_IN", user="jihwan", return_after=1.5)
    assert panel.snapshot()["return_in"] == 2
    time.sleep(0.7)
    assert panel.snapshot()["return_in"] == 1
    preview.idle(panel)
    assert panel.state["phase"] == "idle"
    assert panel.snapshot()["return_in"] is None
