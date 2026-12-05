"""dialogue_node: wake word -> StartSession -> STT -> intent -> ExecuteTask, plus answers and TTS.

Contract: docs/ros_interfaces.md (dialogue_node row of each table).

  wake word ("헬로 로키")        -> /lockerbot/start_session      (StartSession)
  first utterance              -> intent -> /lockerbot/execute_task (ExecuteTask goal)
  /lockerbot/dialogue_context  -> listen -> /lockerbot/submit_answer (SubmitAnswer)
  /lockerbot/tablet_state      -> speak text when speak=true (deduplicated by event_id)

Audio comes from the local microphone (audio_source=mic). audio_source=file plays a 16 kHz mono
WAV instead (testing), audio_source=none disables audio. ~/text_input (std_msgs/String) injects a
transcript as if it had been heard, which also starts a session when idle. ~/status publishes JSON
state changes for monitoring and tests.
"""
import json
import os
import queue
import threading
import time
import uuid
import wave

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from builtin_interfaces.msg import Duration, Time

from lockerbot_interfaces.action import ExecuteTask
from lockerbot_interfaces.msg import DialogueContext, OperationStatus, TabletState
from lockerbot_interfaces.srv import StartSession, SubmitAnswer

from . import answers, goals, tts
from .decision import ITEMS, ONTOLOGY
from .resources import model_dir
from .task_mapping import Plan, plan_goal

FRAME_SAMPLES = 1280            # 80 ms at 16 kHz = voice_input.FRAME_BYTES / 2
IDLE, LISTENING, TASK, ANSWERING = "IDLE", "LISTENING", "TASK", "ANSWERING"
QUESTION_TYPES = {DialogueContext.YES_NO, DialogueContext.ITEM_SELECTION, DialogueContext.FREE_TEXT}


def wall_time():
    """UTC wall-clock time (docs: never ROS sim time for event timestamps)."""
    now = time.time_ns()
    return Time(sec=now // 1_000_000_000, nanosec=now % 1_000_000_000)


def to_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def wait_future(future, timeout):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout):
        return None
    return future.result()


class DialogueNode(Node):
    def __init__(self):
        super().__init__("dialogue_node")
        self.events = queue.Queue()
        p = self.declare_parameter
        self.device_id = p("device_id", "pc-01").value
        self.wake_word = p("wake_word", "Hello ROKEY").value
        self.models = p("model_dir", "").value
        self.wake_threshold = p("wake_threshold", 0.3).value
        self.audio_source = p("audio_source", "mic").value
        self.audio_file = p("audio_file", "").value
        self.mic_device = p("mic_device", "").value
        self.interpreter_name = p("interpreter", "rules+j").value
        self.stt_backend = p("stt_backend", "whisper").value
        self.confidence_threshold = p("confidence_threshold", 0.85).value
        self.confirm_on_asr_correction = p("confirm_on_asr_correction", True).value
        self.openai_env = p("openai_env_file", "").value
        if not self.openai_env:     # default: <lockerbot repo>/.env (same file the lab scripts use)
            candidate = model_dir(self.models).parents[1] / ".env"
            self.openai_env = str(candidate) if candidate.is_file() else ""
        default_model = "gpt-4o-2024-08-06" if self.interpreter_name == "rules+j" else "gpt-4o"
        self.gpt_model = p("gpt_model", default_model).value
        self.laya_threshold = p("laya_threshold", 0.6).value
        self.listen_timeout = p("listen_timeout_sec", 12.0).value
        self.answer_timeout = p("answer_timeout_sec", 15.0).value
        self.max_tries = p("max_tries", 3).value
        self.task_timeout = p("task_timeout_sec", 300.0).value
        self.service_timeout = p("service_timeout_sec", 3.0).value
        self.tts_enabled = p("tts_enabled", True).value
        self.tts_engines = [e.strip() for e in p("tts_engines", "edge-tts,openai,spd-say").value.split(",")
                            if e.strip()]
        self.speak_questions = p("speak_questions", False).value
        # Identified user (face ID / simulation). When set, the world model resolves "나 왔어" by
        # attendance and limits the GPT item list to what this user has stored.
        self.world_user = p("world_user", "").value
        self.id_map = dict(entry.split("=", 1) for entry in p("item_id_map", [""]).value if "=" in entry)

        group = ReentrantCallbackGroup()
        self.start_client = self.create_client(StartSession, "/lockerbot/start_session", callback_group=group)
        self.answer_client = self.create_client(SubmitAnswer, "/lockerbot/submit_answer", callback_group=group)
        from lockerbot_interfaces.srv import QueryWorld
        self.world_client = self.create_client(QueryWorld, "/lockerbot/world/query", callback_group=group)
        self.task_client = ActionClient(self, ExecuteTask, "/lockerbot/execute_task", callback_group=group)
        self.create_subscription(DialogueContext, "/lockerbot/dialogue_context", self.on_context, 10,
                                 callback_group=group)
        self.create_subscription(TabletState, "/lockerbot/tablet_state", self.on_tablet_state, 10,
                                 callback_group=group)
        self.create_subscription(String, "~/text_input", lambda m: self.events.put(("text", m.data)), 10,
                                 callback_group=group)
        self.status_pub = self.create_publisher(String, "~/status", 10)

        self.muted = threading.Event()
        self.stopping = threading.Event()
        self.state = IDLE
        self.session_id = ""
        self.session_expires = 0.0
        self.pending = ""
        self.pending_task = None       # KnowNo confirmation: (plan, utterance) waiting for YES/NO
        self.tries = 0
        self.deadline = 0.0
        self.question = None
        self.goal_handle = None
        self.spoken_events = []
        self.router = None
        self.pipeline = None           # cascaded NLU (rules -> [explorer] -> formalizer/gpt), when used
        self.last_trace = None
        self.sent = None               # (utterance, goal) of the running task, for the Planning Manager retry
        self.repairs = 0
        self.max_repairs = p("max_repairs", 1).value

        self.interpret = self.load_interpreter()
        self.voice = self.load_voice()
        self.threads = [threading.Thread(target=self.dialogue_loop, daemon=True)]
        if self.voice is not None:
            self.threads.append(threading.Thread(target=self.audio_loop, daemon=True))
        for thread in self.threads:
            thread.start()
        self.publish_status("ready", interpreter=self.interpreter_name, audio=self.audio_source)
        self.get_logger().info(f"준비 완료: 해석기={self.interpreter_name}, 오디오={self.audio_source}. "
                               f"'헬로 로키'라고 말하거나 ~/text_input 으로 문장을 보내세요.")

    # ------------------------------------------------------------------ setup
    def load_interpreter(self):
        name = self.interpreter_name
        from .nlu import PIPELINES
        if name in PIPELINES:
            return self.load_pipeline(name)
        if name == "laya":
            try:
                return self.load_laya()
            except Exception as error:  # noqa: BLE001 - missing package/model -> keyword fallback
                self.get_logger().error(f"Laya를 불러오지 못해 키워드 해석으로 바꿉니다: {error}")
                name = "keyword"
        if name == "openai":
            from .openai_intent import openai_interpreter
            return openai_interpreter(self.openai_env or None)
        if name != "keyword":
            self.get_logger().warn(f"알 수 없는 interpreter '{name}' -> keyword")
        from .keyword_intent import keyword_interpreter
        self.interpreter_name = "keyword"
        return keyword_interpreter

    def load_pipeline(self, name):
        """Cascaded NLU (rules -> [Laya] -> GPT). Logs which stage answered and the GPT tokens."""
        from .nlu import build_pipeline
        if "laya" in name:
            try:
                self.load_laya()
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f"Laya를 불러오지 못해 {name} 대신 rules+gpt 를 씁니다: {error}")
                name = "rules+gpt"
                self.interpreter_name = name
        pipeline = build_pipeline(
            name, self.router, self.openai_env or None, self.gpt_model or None,
            self.laya_threshold,
            confidence_threshold=self.confidence_threshold,
            confirm_on_asr_correction=self.confirm_on_asr_correction,
        )
        self.pipeline = pipeline
        self.token_total = {"input": 0, "output": 0, "calls": 0}

        def interpret(context):
            explorer = (self.neuro_world_context if name in ("rules+neuro", "neuro_symbolic")
                        else (self.explore if self.world_user else None))
            trace = pipeline(context["transcript"], self.pending or None, self.user_item_kinds, explorer)
            self.last_trace = trace
            tokens = trace.tokens
            if tokens["input"]:
                self.token_total["input"] += tokens["input"]
                self.token_total["output"] += tokens["output"]
                self.token_total["calls"] += 1
            errors = [s["error"] for s in trace.stages if "error" in s]
            self.get_logger().info(f"해석 단계={trace.stage} GPT토큰={tokens['input']}+{tokens['output']} "
                                   f"(누적 {self.token_total}) {trace.seconds}s" + (f" 오류={errors}" if errors else ""))
            self.publish_status("nlu", stage=trace.stage, tokens=tokens, seconds=trace.seconds,
                                goal=trace.goal)
            return trace.parsed
        return interpret

    def load_laya(self):
        hf = model_dir(self.models) / "hf"
        os.environ.setdefault("HF_HOME", str(hf))
        os.environ.setdefault("HF_HUB_DISABLE_XET", "1")
        if (hf / "hub").is_dir():
            os.environ.setdefault("HF_HUB_OFFLINE", "1")   # use the cached model, no network check
        import torch
        from laya import Router
        from .laya_intent import make_interpreter
        torch.set_num_threads(2)
        self.get_logger().info("Laya 한국어 모델을 준비 중입니다...")
        self.router = Router()
        interpret = make_interpreter(self.router)
        interpret({"transcript": "출근했어"})
        self.get_logger().info("Laya 준비 완료")
        return interpret

    def load_voice(self):
        if self.audio_source == "none":
            return None
        from .voice_input import VoiceSession
        try:
            return VoiceSession(
                self.models or None,
                wake_threshold=self.wake_threshold,
                stt_backend=self.stt_backend,
                env_file=self.openai_env or None,
                bias_prompt=self.build_stt_bias_prompt,
                stt_model="whisper-1" if self.interpreter_name == "rules+j" else None,
            )
        except Exception as error:  # noqa: BLE001 - keep text input working without audio
            self.get_logger().error(f"음성 입력을 켜지 못했어요 ({error}). ~/text_input 으로만 동작합니다.")
            return None

    # ------------------------------------------------------------------ audio
    def audio_loop(self):
        try:
            if self.audio_source == "file":
                self.read_file()
            else:
                self.read_microphone()
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f"오디오 입력 오류: {error}")

    def push_frame(self, frame):
        if not self.muted.is_set():
            self.events.put(("audio", frame))

    def read_microphone(self):
        import sounddevice
        device = int(self.mic_device) if self.mic_device.isdecimal() else (self.mic_device or None)
        with sounddevice.RawInputStream(samplerate=16000, channels=1, dtype="int16", device=device,
                                        blocksize=FRAME_SAMPLES) as stream:
            self.get_logger().info(f"마이크 입력: {stream.device}")
            while not self.stopping.is_set():
                raw, _overflow = stream.read(FRAME_SAMPLES)
                self.push_frame(bytes(raw))

    def read_file(self):
        with wave.open(self.audio_file) as wav:
            if (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) != (16000, 1, 2):
                raise ValueError("audio_file은 16 kHz, mono, 16-bit WAV여야 해요.")
            pcm = wav.readframes(wav.getnframes())
        self.get_logger().info(f"파일 입력: {self.audio_file} ({len(pcm) / 32000:.1f}s)")
        step = FRAME_SAMPLES * 2
        silence = bytes(step)
        offset = 0
        while not self.stopping.is_set():
            chunk = pcm[offset:offset + step] if offset < len(pcm) else silence
            self.push_frame(chunk.ljust(step, b"\0"))
            offset += step
            time.sleep(FRAME_SAMPLES / 16000)

    # ------------------------------------------------------------------ ROS callbacks
    def on_context(self, msg):
        self.events.put(("question", msg))

    def on_tablet_state(self, msg):
        if not msg.speak or not msg.text or msg.device_id not in ("", self.device_id):
            return
        if msg.event_id and msg.event_id in self.spoken_events:
            return
        if msg.event_id:
            self.spoken_events = (self.spoken_events + [msg.event_id])[-50:]
        self.events.put(("speak", msg.text))

    # ------------------------------------------------------------------ main loop
    def dialogue_loop(self):
        handlers = {"audio": self.on_audio, "text": self.on_text, "question": self.on_question,
                    "speak": self.say, "task_done": self.on_task_done}
        while not self.stopping.is_set():
            try:
                kind, data = self.events.get(timeout=0.1)
            except queue.Empty:
                self.check_deadline()
                continue
            try:
                handlers[kind](data)
            except Exception as error:  # noqa: BLE001 - one bad turn must not kill the node
                self.get_logger().error(f"{kind} 처리 중 오류: {type(error).__name__}: {error}")
                if self.state in (LISTENING, ANSWERING):
                    self.say("죄송해요, 처리하지 못했어요.")
                    self.end_turn()

    def publish_status(self, event, **values):
        self.status_pub.publish(String(data=json.dumps(
            {"event": event, "state": self.state, "session_id": self.session_id, **values},
            ensure_ascii=False)))

    def say(self, text):
        self.get_logger().info(f"[로키] {text}")
        self.publish_status("say", text=text)
        if not self.tts_enabled:
            return
        self.muted.set()          # do not hear ourselves
        try:
            tts.speak(text, self.tts_engines, self.openai_env or None, self.get_logger().warn)
        finally:
            time.sleep(0.3)
            self.drain_audio()
            self.muted.clear()
            if self.voice is not None and self.state in (LISTENING, ANSWERING):
                self.voice.ready(follow_up=True)

    def drain_audio(self):
        kept = []
        while True:
            try:
                item = self.events.get_nowait()
            except queue.Empty:
                break
            if item[0] != "audio":
                kept.append(item)
        for item in kept:
            self.events.put(item)

    def listen(self, state, timeout=None):
        self.state = state
        self.deadline = time.monotonic() + (timeout or self.listen_timeout)
        if self.voice is not None:
            self.voice.ready(follow_up=True)
        self.publish_status("listening")

    def end_turn(self):
        """Back to wake-word mode, or to waiting for the task when a goal is running."""
        self.pending = ""
        self.pending_task = None
        self.tries = 0
        self.question = None
        self.state = TASK if self.goal_handle is not None else IDLE
        if self.state == IDLE:
            self.session_id = ""
        if self.voice is not None:
            self.voice.ready(follow_up=False)
        self.publish_status("idle" if self.state == IDLE else "waiting_task")

    def check_deadline(self):
        if self.state in (LISTENING, ANSWERING) and time.monotonic() > self.deadline:
            self.on_silence()

    # ------------------------------------------------------------------ events
    def on_audio(self, frame):
        if self.voice is None or self.state == TASK:
            return
        event = self.voice.feed(frame)
        if event is None:
            return
        kind, text = event
        if self.state == IDLE:
            if kind == "wake":
                self.get_logger().info("호출어 감지")
                if self.start_session():
                    self.say("네, 말씀하세요.")
                    self.listen(LISTENING)
                    return
            self.voice.ready(follow_up=False)   # stay in wake-word mode without a session
            return
        if kind == "partial":
            self.publish_status("partial", text=text)
        elif kind == "result":
            self.on_text(text)
        elif kind == "timeout":
            self.on_silence()

    def on_text(self, text):
        text = text.strip()
        if not text:
            return
        self.get_logger().info(f"[사용자] {text}")
        self.publish_status("heard", text=text)
        if self.state == IDLE:
            if not self.start_session():
                return
            self.state = LISTENING
        if self.state == LISTENING:
            self.handle_utterance(text)
        elif self.state == ANSWERING:
            self.handle_answer(text)
        else:
            self.get_logger().info("작업 진행 중이라 질문이 올 때까지 발화를 무시합니다.")

    def on_silence(self):
        if self.state not in (LISTENING, ANSWERING):
            return
        self.tries += 1
        if self.tries < self.max_tries:
            self.say("말씀을 듣지 못했어요. 다시 말씀해 주세요.")
            self.listen(self.state, self.answer_timeout if self.state == ANSWERING else None)
            return
        if self.state == LISTENING:
            self.say("다음에 다시 불러 주세요.")
        self.end_turn()

    # ------------------------------------------------------------------ session + task
    def start_session(self):
        if not self.start_client.wait_for_service(timeout_sec=self.service_timeout):
            self.say("작업 관리자에 연결할 수 없어요.")
            return False
        request = StartSession.Request(request_id=f"wake-{uuid.uuid4()}", device_id=self.device_id,
                                       wake_word=self.wake_word, detected_at=wall_time())
        response = wait_future(self.start_client.call_async(request), self.service_timeout)
        if response is None or not response.status.success:
            code = response.status.code if response is not None else -1
            self.get_logger().warn(f"StartSession 실패: code={code} "
                                   f"{response.status.message if response is not None else 'timeout'}")
            self.say("지금은 다른 요청을 처리하고 있어요. 잠시 후에 다시 불러 주세요."
                     if code == OperationStatus.BUSY else "지금은 세션을 시작할 수 없어요.")
            return False
        self.session_id = response.session_id
        self.session_expires = to_seconds(response.expires_at)
        self.tries = 0
        self.pending = ""
        self.get_logger().info(f"세션 시작: {self.session_id}")
        self.publish_status("session_started")
        return True

    def world_query(self, name, *, timeout=None, **params):
        """Named SPARQL query on world_state_node; None when it is not running."""
        from lockerbot_interfaces.srv import QueryWorld
        if timeout is not None:
            if not self.world_client.service_is_ready():
                return None
        elif not self.world_client.wait_for_service(timeout_sec=0.5):
            return None
        response = wait_future(self.world_client.call_async(
            QueryWorld.Request(query=name, params_json=json.dumps(params, ensure_ascii=False))),
            self.service_timeout if timeout is None else min(timeout, self.service_timeout))
        if response is None or not response.status.success:
            return None
        return json.loads(response.result_json)

    def user_item_kinds(self):
        """Item kinds the identified user has stored (GPT enum), or None for the whole catalog."""
        if not self.world_user:
            return None
        rows = self.world_query("stored_items", user=self.world_user, timeout=0.4)
        kinds = sorted({r["kind"] for r in rows or [] if r.get("kind") in ITEMS})
        return kinds or None

    def build_stt_bias_prompt(self):
        from .contextual_stt import build_bias_prompt
        stored_names = []
        if self.world_user:
            rows = self.world_query("stored_items", user=self.world_user, timeout=0.4) or []
            stored_names = [r["name"] for r in rows if r.get("name")]
        return build_bias_prompt(stored_names)

    def neuro_world_context(self, _text=None):
        """Non-restrictive world context for NeuroSymbolicStage (stored items + locations + attendance)."""
        if not self.world_user:
            return None
        stored = self.world_query("stored_items", user=self.world_user, timeout=0.4) or []
        locs = {r["location"]: r["label"] for r in (self.world_query("locations", timeout=0.4) or [])}
        att_rows = self.world_query("attendance", user=self.world_user, timeout=0.4) or []
        enriched = [{**r, "loc_label": locs.get(r.get("location"), r.get("location") or "")} for r in stored]
        return {
            "user": self.world_user,
            "attendance": att_rows[0]["state"] if att_rows else "OFF_DUTY",
            "stored_items": enriched,
        }

    def explore(self, text):
        """Explorer (world SPARQL, no LLM): this user's items the sentence refers to + a hint."""
        result = self.world_query("explore", user=self.world_user, text=text, timeout=0.5)
        if result is not None:
            self.get_logger().info(f"Explorer: {[r['item'] for r in result.get('items', [])]} "
                                   f"hint={result.get('hint')}")
        return result

    def resolve_arrival(self, parsed):
        """'나 왔어' (ARRIVAL): off duty -> CHECK_IN, outside -> RESUME, from the world model."""
        if parsed.get("intent") != "ARRIVAL" or not self.world_user:
            return parsed
        rows = self.world_query("arrival_task", user=self.world_user) or []
        task = rows[0]["task"] if rows else None
        intent = {"CHECK_IN": "CHECK_IN", "RETURN": "RESUME"}.get(task)
        self.get_logger().info(f"ARRIVAL -> world({self.world_user}) -> {task or '판단 불가'}")
        return {**parsed, "intent": intent} if intent else parsed

    def handle_utterance(self, text):
        # Handle KnowNo pending task confirmation first
        if self.pending_task is not None:
            short = answers.short_answer(text)
            if short == "YES":
                plan, orig_text = self.pending_task
                self.pending_task = None
                self.say(plan.reply)
                self.repairs = 0
                self.send_task(plan, orig_text)
                return
            if short == "NO":
                self.pending_task = None
                self.say("알겠어요. 요청을 취소하고 물품은 그대로 보관할게요.")
                self.end_turn()
                return
            self.pending_task = None

        context = {"transcript": text, "catalog": ITEMS, "ontology": ONTOLOGY,
                   "pending_offer": ITEMS.get(self.pending)}
        started = time.perf_counter()
        self.last_trace = None
        parsed = self.interpret(context)
        goal = self.last_trace.goal if self.last_trace is not None else goals.from_intent(parsed, self.pending)
        arrival = parsed.get("intent") == "ARRIVAL"
        parsed = self.resolve_arrival(parsed)
        if arrival and parsed.get("intent") in ("CHECK_IN", "RESUME"):
            goal = {**goal, "macro": parsed["intent"]}
        if self.interpreter_name == "rules+j":
            from .final_j_plan import plan_goal as plan_j_goal
            plan = plan_j_goal(goal, parsed, self.pending)
        else:
            plan = plan_goal(goal, parsed, self.pending)
        self.get_logger().info(f"의도 {parsed} 목표 {goals.format_goal(goal)} -> {plan.kind} {plan.task_type} "
                               f"({time.perf_counter() - started:.2f}s)")
        self.publish_status("plan", parsed=parsed, plan=plan.__dict__)
        if plan.kind == "QUERY":
            self.say(self.answer_query(plan.include, parsed.get("query_type", "STORED_LIST")))
            self.end_turn()
        elif plan.kind == "TASK":
            if parsed.get("needs_confirmation") and parsed.get("confirmation_question"):
                self.pending_task = (plan, parsed.get("repaired_utterance") or text)
                self.say(parsed["confirmation_question"])
                self.listen(LISTENING)
                return
            self.say(plan.reply)
            self.repairs = 0
            self.send_task(plan, text)
        elif plan.kind in ("ASK", "PROPOSE"):
            self.tries += 1
            if self.tries >= self.max_tries:
                self.say("용건을 이해하지 못했어요. 다음에 다시 불러 주세요.")
                self.end_turn()
                return
            self.pending = plan.pending
            self.say(plan.reply)
            self.listen(LISTENING)
        else:
            self.say(plan.reply)
            self.end_turn()

    def answer_query(self, item_kinds, query_type="STORED_LIST"):
        if not self.world_user:
            return "현재 요청하신 상태를 확인할 수 없어요."
        rows = self.world_query("stored_items", user=self.world_user, timeout=0.4)
        if rows is None:
            return "지금은 보관 기록을 조회할 수 없어요."
        locs = {r["location"]: r["label"] for r in (self.world_query("locations", timeout=0.4) or [])}
        if item_kinds:
            parts = []
            for kind in item_kinds:
                name = ITEMS.get(kind, kind)
                found = next((r for r in rows if r.get("kind") == kind), None)
                if found:
                    loc_label = locs.get(found.get("location"), found.get("location") or "보관함")
                    parts.append(f"{name}은(는) {loc_label}에 보관 중이에요.")
                else:
                    parts.append(f"현재 보관 기록에서 {name}을(를) 찾지 못했어요.")
            return " ".join(parts)
        if not rows:
            return "현재 보관 중인 물품이 없어요."
        summary = ", ".join(f"{r['name']}({locs.get(r.get('location'), r.get('location') or '보관함')})" for r in rows)
        return f"현재 보관 중인 물품은 {summary}입니다."

    def send_task(self, plan: Plan, utterance):
        if not self.task_client.wait_for_server(timeout_sec=self.service_timeout):
            self.say("작업 관리자에 연결할 수 없어요.")
            self.end_turn()
            return
        include, exclude = plan.item_ids(self.id_map)
        timeout = Duration(sec=int(self.task_timeout), nanosec=int(self.task_timeout % 1 * 1e9))
        goal = ExecuteTask.Goal(session_id=self.session_id, task_id=f"voice-{uuid.uuid4()}",
                                task_type=plan.task_type, utterance=utterance,
                                include_item_ids=include, exclude_item_ids=exclude,
                                return_access_card=plan.return_access_card, timeout=timeout,
                                goal_json=json.dumps(plan.goal, ensure_ascii=False) if plan.goal else "")
        self.sent = (utterance, plan.goal)
        self.get_logger().info(f"ExecuteTask 전송: {goal.task_type} include={include} exclude={exclude} "
                               f"return_access_card={goal.return_access_card} goal={goal.goal_json or '-'} "
                               f"task_id={goal.task_id}")
        handle = wait_future(self.task_client.send_goal_async(goal, feedback_callback=self.on_feedback),
                             self.service_timeout)
        if handle is None or not handle.accepted:
            self.get_logger().warn("ExecuteTask 목표가 거절되었어요.")
            self.publish_status("task_rejected", task_id=goal.task_id)
            self.say("지금은 요청을 처리할 수 없어요.")
            self.end_turn()
            return
        self.goal_handle = handle
        self.state = TASK
        self.pending = ""
        self.tries = 0
        self.publish_status("task_accepted", task_id=goal.task_id, task_type=goal.task_type,
                            include=include, exclude=exclude,
                            return_access_card=goal.return_access_card)
        handle.get_result_async().add_done_callback(
            lambda future: self.events.put(("task_done", future.result())))

    def on_feedback(self, message):
        fb = message.feedback
        self.get_logger().info(f"진행: {fb.stage} {fb.progress:.0%} {fb.message}")
        self.publish_status("task_feedback", stage=fb.stage, progress=fb.progress, message=fb.message)

    def on_task_done(self, response):
        result = response.result
        diagnosis = json.loads(result.diagnosis_json) if getattr(result, "diagnosis_json", "") else None
        self.get_logger().info(f"ExecuteTask 종료: code={result.status.code} success={result.status.success} "
                               f"{result.status.message} unresolved={list(result.unresolved_item_ids)}"
                               + (f" 진단={diagnosis}" if diagnosis else ""))
        self.publish_status("task_done", task_id=result.task_id, success=result.status.success,
                            code=result.status.code, message=result.status.message, diagnosis=diagnosis)
        self.goal_handle = None
        if diagnosis and not result.status.success and self.sent and self.sent[1]:
            self.handle_diagnosis(diagnosis, result.status.message)
            return
        self.end_turn()

    def handle_diagnosis(self, diagnosis, message):
        """Planning Manager: the goal could not be planned. Ask the Formalizer once to fix sub-goals
        (never by dropping the user's conditions); otherwise tell the user why and listen again."""
        utterance, goal = self.sent
        question = message
        if self.repairs < self.max_repairs and self.pipeline is not None:
            self.repairs += 1
            try:
                fixed = self.pipeline.repair(utterance, goal, diagnosis, self.explore if self.world_user else None)
            except Exception as error:  # noqa: BLE001 - no key / network: fall back to asking
                self.get_logger().warn(f"목표 수정 실패: {type(error).__name__}: {error}")
                fixed = None
            if fixed is not None:
                new_goal, tokens = fixed
                self.get_logger().info(f"목표 수정({diagnosis.get('code')}): {goals.format_goal(goal)} -> "
                                       f"{goals.format_goal(new_goal)} 토큰={tokens['input']}+{tokens['output']}")
                plan = plan_goal(new_goal, goals.to_intent(new_goal, (self.last_trace.parsed or {}).get("item_kinds")
                                                           if self.last_trace else None))
                if plan.kind == "TASK" and goals.key(new_goal) != goals.key(goal) and self.start_session():
                    self.say(plan.reply)
                    self.send_task(plan, utterance)
                    return
                question = new_goal.get("question") or question
        if not self.start_session():
            self.end_turn()
            return
        # The Formalizer's question already asks something; the planner's message only states why.
        self.say(question if question != message else f"{message}. 다시 말씀해 주시겠어요?")
        self.listen(LISTENING)

    # ------------------------------------------------------------------ questions
    def on_question(self, msg):
        if not self.session_id or msg.session_id != self.session_id:
            return
        if not msg.question_id:
            if self.state == ANSWERING:
                self.get_logger().info("질문이 해제되었어요.")
                self.end_turn()
            return
        if msg.question_type not in QUESTION_TYPES:
            self.get_logger().warn(f"지원하지 않는 질문 종류: {msg.question_type}")
            return
        self.question = msg
        self.tries = 0
        self.get_logger().info(f"질문 수신 {msg.question_id} ({msg.question_type}): {msg.prompt}")
        self.publish_status("question", question_id=msg.question_id, question_type=msg.question_type,
                            prompt=msg.prompt)
        if self.speak_questions and msg.prompt:
            self.say(msg.prompt)
        remaining = to_seconds(msg.expires_at) - time.time() if msg.expires_at.sec else self.answer_timeout
        self.listen(ANSWERING, max(1.0, min(self.answer_timeout, remaining)))

    def handle_answer(self, text):
        q = self.question
        if q is None:
            return
        selected = []
        if q.question_type == DialogueContext.YES_NO:
            answer = answers.judge_yes_no(text, q.prompt, self.router)
            if answer is None:
                return self.reask("예 또는 아니요로 말씀해 주세요.")
            answer_type = answer
        elif q.question_type == DialogueContext.ITEM_SELECTION:
            selected = answers.select_items(text, list(q.candidate_item_ids), self.id_map)
            if not selected and answers.short_answer(text) != "NO":
                return self.reask("어떤 물품인지 다시 말씀해 주세요.")
            answer_type = SubmitAnswer.Request.ITEMS
        else:
            answer_type = SubmitAnswer.Request.TEXT
        self.submit_answer(q, answer_type, text, selected)

    def reask(self, text):
        self.tries += 1
        if self.tries >= self.max_tries:
            self.get_logger().warn("답변을 이해하지 못해 제출하지 않습니다.")
            self.end_turn()
            return
        self.say(text)
        self.listen(ANSWERING, self.answer_timeout)

    def submit_answer(self, q, answer_type, text, selected):
        if not self.answer_client.wait_for_service(timeout_sec=self.service_timeout):
            self.say("작업 관리자에 연결할 수 없어요.")
            self.end_turn()
            return
        request = SubmitAnswer.Request(
            request_id=f"answer-{uuid.uuid4()}", session_id=q.session_id, task_id=q.task_id,
            question_id=q.question_id, answer_type=answer_type, transcript=text,
            selected_item_ids=selected, answered_at=wall_time())
        response = wait_future(self.answer_client.call_async(request), self.service_timeout)
        ok = response is not None and response.status.success
        self.get_logger().info(f"SubmitAnswer {answer_type} {selected or ''} -> "
                               f"{'OK' if ok else (response.status.message if response else 'timeout')}")
        self.publish_status("answer_submitted", question_id=q.question_id, answer_type=answer_type,
                            selected=selected, ok=ok)
        self.end_turn()

    def destroy_node(self):
        self.stopping.set()
        super().destroy_node()


def main(args=None):
    import numpy
    rclpy.init(args=args)
    if int(numpy.__version__.split(".")[0]) >= 2:
        rclpy.logging.get_logger("dialogue_node").warn(
            f"numpy {numpy.__version__} ({numpy.__file__}) 가 로드됐어요. ROS 2 Jazzy는 numpy 1.x 기준이라 "
            "~/.local 패키지가 섞였을 수 있어요. PYTHONNOUSERSITE=1 로 실행하세요.")
    node = DialogueNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:   # second Ctrl+C / SIGINT from ros2 launch during cleanup
            pass


if __name__ == "__main__":
    main()
