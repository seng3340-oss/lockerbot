"""One on-site Lockerbot check-in or return, using the trained local models."""

import argparse
from contextlib import nullcontext
from datetime import datetime, timedelta, timezone
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import subprocess
import sys
import time
from uuid import uuid4


ROOT = Path(__file__).resolve().parents[1]
for _p in (str(ROOT), str(ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
if __name__ == "__main__":
    sys.modules.setdefault("lab_entry", sys.modules[__name__])
    sys.modules.setdefault("scripts.lab_entry", sys.modules[__name__])
# Everything the demo needs lives in this repository (set up once with `bash scripts/lockerbot.sh setup`).
TRACKER = ROOT / "scripts/card_tracker"  # track_card*.py: robot services, hand-eye, card pose
VOICE = ROOT / "scripts/voice"  # wake word, Korean STT, GPT intent
LAB_CONFIG = ROOT / "config/lab"  # taught poses and drawer floors of the lab cell
PERCEPTION_CONFIG = ROOT / "ws_cobot2/src/lockerbot_perception/config"
FACE_MODELS = ROOT / "training/face_recognition_test/models"
CARD_WEIGHTS = ROOT / "training/card_model_release/models/EXP03_YOLO26n.pt"  # PR #15 final model (YOLO26n-seg)
ITEM_WEIGHTS = ROOT / "training/object_train/runs/segment/dummy_object_v2/weights/best.pt"
DIALOG = None  # lab_dialog.Dialog while a voice conversation is active (main() sets it)
ITEMS = ("candy_can", "car_key", "ear_phone_case", "lip_balm")
SAFE = [-50.75, 5.41, 75.59, -2.23, 97.93, -48.84]
DRAWERS = {
    1: (
        [-66.92, 25.95, 92.85, -24.86, 73.41, 30.85],
        [-52.69, 36.07, 76.46, -20.53, 84.16, 40.44],
        [-52.69, 36.0, 76.35, -20.52, 84.33, 40.38],
    ),
    2: (
        [-66.93, 21.68, 86.09, -23.93, 83.45, 26.2],
        [-52.7, 32.66, 69.29, -20.48, 94.08, 36.73],
        [-52.7, 32.53, 68.83, -20.5, 94.62, 36.52],
    ),
}
WRIST_MARGIN_DEG = 8.  # v5와 같은 손목 여유
CARD_FOLLOW_STAGE_MM = 100.  # 카드 따라가기에서 손목 특이점 때문에 경로가 거부되면 카드 앞 이만큼 물러난 점까지만 따라간다
MAX_CARD_APPROACH_TURN_DEG = 140.  # 카드 접근 MoveJ에서 허용하는 최대 관절 회전
CARD_FINAL_JOINT_SPEED_DEG_S = 12.  # 카드 진입·인출 관절 이동 속도
# 서랍 중앙(교시점) 기준 칸 위치(BASE mm). X는 서랍이 열리는 방향, Y는 서랍 폭 방향. 물품 수에 따라 겹치지 않게 나눈다.
DRAWER_SLOT_OFFSETS = {
    1: ((0., 0.),),
    2: ((0., -35.), (0., 35.)),
    3: ((-35., -35.), (-35., 35.), (35., 0.)),
    4: ((-35., -35.), (-35., 35.), (35., -35.), (35., 35.)),
}
ITEM_OPENING_MARGIN_MM = 22.  # 물품 폭에 더하는 RG2 벌림 여유(좌우 합계)
RG2_MAX_OPENING_MM = 110.
TRAY_ITEM_MAX_HEIGHT_MM = 100.  # 트레이에 놓인 물품(가장 높은 사탕캔 약 40 mm)의 윗면은 테이블 위 이 높이를 넘지 않는다
RG2_IDLE_OPENING = 550  # 0.1 mm units, for empty-gripper travel
ITEM_GRASP_DEPTH_MIN_MM = 12.  # 윗면에서 내려가 잡는 깊이 범위(높이의 절반을 이 안으로 제한)
ITEM_GRASP_DEPTH_MAX_MM = 30.
ITEM_EXTRA_GRASP_DEPTH_MM = 15.
ITEM_TABLE_CLEARANCE_MM = 6.  # 손끝이 테이블 위 이 높이 아래로 내려가지 않음
NEIGHBOR_WARNING_MM = 60.  # 물품 중심 간 거리가 이보다 가까우면 경고
CARD_REACH_MM = 25.  # 손끝(grip TCP)을 J6 쪽으로 짧게 본 것과 같게, 카드 쪽으로 더 깊이 들어가는 거리
CARD_MIN_HEIGHT_ABOVE_TABLE_MM = 20.  # 집을 변(카드 가장자리)이 테이블 위 이 높이 미만이면 '너무 낮음'. 아래 손가락(두께 13 mm)이 테이블에 닿지 않을 여유(이전 25)
CARD_PRESENT_SECONDS = 3.  # 카드를 기울여 고정할 시간(v5 카운트다운)
TRAY_POINTS = ("tray_scan", "tray_pick_axis", "tray_corner_a", "tray_corner_b")
CARD_POINTS = ("card_drop_above", "card_drop_release")
DRAWER_POINTS = ("drawer_center_above", "drawer_center_place")
TEACH_POINTS = CARD_POINTS + TRAY_POINTS + DRAWER_POINTS
MODEL_ANCHOR_LEVEL = 2  # cabinet_positions()/REFERENCE_UPPER_GRIP 이 2층 닫힌 손잡이 기준
DRAWER_VIEW_POINTS = ("drawer_view_1", "drawer_view_2")  # 열린 서랍 안쪽 관측 자세(--teach-floor 가 사용)
SPACE_FILE = LAB_CONFIG / "lab-drawer-space.json"
PLACE_GAP_MM = -3.  # 놓을 때 목표: 물품 바닥이 서랍 바닥 위 이 높이(음수 = 바닥보다 아래까지 내려가 보고, 닿으면 그 자리에서 놓는다). 이전 +2 에서 5 mm 낮춤
# 서랍 바닥 평면은 RealSense 교시값이라 실제보다 약 10 mm 높게 읽힌다(lab_departure.DRAWER_FLOOR_OFFSET_MM 와 같은 실측).
# 그 평면 기준으로 놓으면 목표가 바닥 위에 있어 외력이 걸리지 않고 공중에서 떨어졌다. 외력으로 바닥을 감지하며 놓을 때(place_gap 음수)는
# 이만큼 더 내려가 보고, 닿으면 PLACE_CONTACT_FORCE_N 에서 멈춰 놓는다. 외력을 못 읽으면 더 내려가지 않는다.
DRAWER_PLACE_EXTRA_DOWN_MM = 10.
PLACE_CONTACT_FORCE_N = 5.  # 내려가다 수직 외력이 이만큼 변하면 바닥에 닿은 것으로 보고 멈춰 놓는다
PLACE_HOVER_MM = 12.  # 이 높이까지는 보통 속도, 그 아래는 천천히 내려 놓는다
PLACE_FINAL_SPEED_MM_S = 8.
PLACE_SETTLE_SECONDS = 0.6  # 내려놓은 뒤 손가락을 열기 전/후 안정 시간
# RG2 파지력(N). 드라이버는 처음에 최대 40 N 이라 너무 세다. 접촉 힘으로 닫고, 잡혔다고 보면 조금만 더 준다.
# 'i'/'d' 명령이 2.5 N 씩 올리고 내린다. (닫기 전 힘, 잡은 뒤 최종 힘)
GRIP_FORCE_N = {"car_key": (20., 30.)}  # 차키는 무거워 더 단단히
GRIP_FORCE_DEFAULT_N = (12.5, 20.)
CARD_GRIP_FORCE_N = 40.  # 카드는 실물에서 검증된 기본(최대)을 그대로 쓴다
GRIP_FORCE_STEP_N = 2.5
GRIP_MAX_FORCE_N = 40.
GRIP_CONTACT_SECONDS = 0.8
# 카드 꽂이(교시 펜던트 좌표): 놓기 전 상공으로 관절 이동 → 곧게 내려 꽂기 → 조금만 열어 놓기 → 곧게 올라가기
CARD_INSERT_SPEED_MM_S = 15.
CARD_RETREAT_SPEED_MM_S = 25.
CARD_APPROACH_CLEARANCE_MM = 50.  # 꽂이로 갈 때 놓기 전 자세보다 이만큼 더 높은 곳을 거쳐 내려온다(카드가 꽂이에 부딪히지 않게)
CARD_APPROACH_SPEED_MM_S = 30.
CARD_RELEASE_OPENING = 450  # 0.1 mm 단위(45 mm). 카드 두께보다 충분히 열되 옆 꽂이에는 닿지 않게
CARD_RELEASE_SETTLE_SECONDS = 0.8
# 벽 밀기(이전 수납 방식, --wall-push로 선택): 닫은 그리퍼를 미는 방향으로 기울여 '살짝' 옆에서 천천히 민다
PUSH_TILT_DEG = 20.  # 툴 Z를 미는 방향으로 기울이는 각도
PUSH_SPEED_MM_S = 8.
PUSH_STROKE_MM = 15.  # 한 번에 이 거리씩 끊어서 밀고, 저항이 있으면 멈춘다
PUSH_CLEAR_Z_MM = 40.  # 접근·후퇴 높이
PUSH_CONTACT_FRACTION = 0.3  # 물품 높이의 이 비율 높이에서 민다(무게중심 아래, 이전 0.4 는 닿지 않았음)
PUSH_CONTACT_MIN_MM = 5.  # 물품 집기가 내려가는 가장 낮은 손끝 높이(6 mm)와 비슷하게
PUSH_CONTACT_MAX_MM = 18.
PUSH_GRIP_FORCE_N = 10.  # 닫은 상태(잡는 것이 없음) 힘
DRAWER_ZONE_MARGIN_MM = 40.  # 서랍 바닥 영역에서 이만큼 바깥까지, 바닥 위 DRAWER_ZONE_MIN_Z_MM 이상이면 '서랍 위 작업 구역'
DRAWER_ZONE_MIN_Z_MM = 30.
PRESS_FORCE_N = 3.  # 벽쪽 물품을 위에서 누를 때: 수직 외력이 이만큼 변하면 닿은 것으로 보고 멈춘다(2층 서랍 보호)
PRESS_FLOOR_GUARD_MM = 3.  # 누르는 손끝은 서랍 바닥 위 이 높이까지 닿는 곳을 찾으며 내려간다(그 아래로는 안 감)
PRESS_MIN_CONTACT_MM = 6.  # 바닥 위 이 높이보다 낮은 접촉은 물품이 아니라 바닥으로 보고 끌지 않는다
PRESS_SPEED_MM_S = 5.
GUARDED_STALL_SECONDS = 1.5  # a watched move whose position has not changed for this long has stopped
GUARDED_ARRIVE_MM = 1.5
PRESS_LIFT_SPEED_MM_S = 30.  # straight up after a press stage went wrong (the slow 5 mm/s is only for coming down onto the item)
SLIDE_SPEED_MM_S = 8.
SLIDE_STROKE_MM = 10.  # 끌기를 이 거리씩 끊어 외력을 확인한다
SLIDE_EXTRA_DOWN_N = 10.  # 접촉한 상태를 기준으로 끌기 중 추가 수직 외력이 이 값을 넘으면 멈춘다
CARD_PULL_MM = 85.  # 꽂이에서 카드를 뽑을 때 카드 방향으로 드는 거리(이전 70 mm + 앞줄 출입증 간섭 회피 15 mm)
CARD_PULL_CLEAR_EXTRA_MM = 15.  # 퇴근 카드 뽑기 복귀점(approach)을 기본보다 이만큼 더 높여 앞줄 출입증 위를 지나가게 한다
CARD_TRAY_CLEAR_MM = 60.  # 트레이 위 카드 놓기 접근 높이(카드 아래 끝 기준)
PUSH_FORCE_LIMIT_N = 10.  # 밀 때 외력(정지 상태 기준 변화)이 이 값을 넘으면 즉시 멈춘다(수직 한계는 70%)
PUSH_DESCENT_GUARD_MM = 10.  # 시작 높이 위 이 거리부터는 외력을 보면서 천천히 내려간다
MAX_PUSHES_PER_LEVEL = 3
PUSHABLE_LABELS = ("candy_can", "car_key", "ear_phone_case", "lip_balm")  # 캔디캔도 네모 통이라 굴러가지 않는다
PUSH_SIDE_DIRECTIONS = ((0., 1.), (0., -1.))  # 서랍은 BASE X 방향으로 열리므로(drawer(): ±155 mm) 밀기는 옆(±Y)으로만. X 로 밀면 그리퍼가 서랍에 닿는다
PLACE_ABOVE_MM = 70.  # 서랍 안 놓기 위 접근 높이
DRAWER_OBSERVE_SETTLE_SECONDS = 1.5


def configure_imports():
    for path in reversed((
        str(ROOT),
        str(ROOT / "scripts"),
        str(TRACKER),
        str(ROOT / "return_selection_dev"),
        str(ROOT / "ws_cobot2/src/lockerbot_storage"),
    )):
        if path not in sys.path:
            sys.path.insert(0, path)


class CardRetry(RuntimeError):
    """카드 따라가기를 멈추고 카드 관측 자세로 돌아왔다. 카드를 다시 보여 달라고 한 뒤 처음부터 다시 한다."""


CARD_RETRY_MAX = 3  # 카드를 다시 보여 달라고 하는 최대 횟수
CARD_RETRY_TEXT = {
    "NEAR_SINGULAR": "로봇 손목이 꺾이기 어려운 자세라 잠깐 돌아왔어요. 카드를 조금 다른 위치에 다시 보여 주세요.",
    "JOINT_LIMIT": "로봇 관절 한계에 가까워 잠깐 돌아왔어요. 카드를 조금 더 가까운 위치에 다시 보여 주세요.",
    "OUT_OF_RANGE": "카드가 로봇이 닿기 어려운 위치로 멀어져 잠깐 돌아왔어요. 카드를 다시 보여 주세요.",
}
CARD_RETRY_DEFAULT_TEXT = "카드를 놓쳤어요. 카드를 다시 보여 주세요."


def announce(text):
    if DIALOG is not None:
        DIALOG.say(text)
        return
    print(text, flush=True)
    try:
        subprocess.run(["spd-say", "-w", "-l", "ko", text], timeout=8, check=False)
    except (OSError, subprocess.TimeoutExpired):
        pass


def voice_worker():
    sys.path.insert(0, str(VOICE))
    import numpy as np
    from openwakeword.model import Model
    from voice_input import FRAME_BYTES, WAKE_MODEL

    from contextlib import closing
    import lab_mic

    wake = Model(wakeword_models=[str(WAKE_MODEL)], inference_framework="tflite")
    device, _, _ = lab_mic.resolve()  # VOICE_MIC_DEVICE (set by main from --mic), default: C270 if plugged in
    print("[마이크] Hello ROKEY 대기", file=sys.stderr)
    with closing(lab_mic.frames(FRAME_BYTES, device)) as stream:  # 16 kHz frames, C270 decimated from 48 kHz
        for raw, overflow in stream:
            if overflow:
                wake.reset()
                continue
            scores = wake.predict(np.frombuffer(raw, dtype="<i2"))
            if scores[WAKE_MODEL.stem] > 0.3:
                print("LOCKERBOT_WAKE=1", flush=True)
                return


def listen_for_wake_word(timeout):
    python = sys.executable
    try:
        result = subprocess.run([str(python), "-u", str(Path(__file__).resolve()), "--voice-worker", "wake"],
                                stdout=subprocess.PIPE, check=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Hello ROKEY 호출을 기다리는 시간이 지났습니다.") from exc
    if "LOCKERBOT_WAKE=1" not in result.stdout.splitlines():
        raise RuntimeError("호출어 결과를 읽지 못했습니다.")


class FaceNotRecognized(RuntimeError):
    """No usable face, or a face that is not in the database: the robot lowers its head and waits to be called again."""


def identify_user(face, args):
    """Face-database name -> user id. An unknown face is only accepted in the explicit test mode."""
    if face not in (None, "Unknown"):
        return face
    if face == "Unknown" and args.test_unknown_face:
        print(f"[교육장 테스트] 등록되지 않은 얼굴을 {args.test_user} 로 처리합니다.", flush=True)
        return args.test_user
    raise FaceNotRecognized(f"등록된 얼굴이 아닙니다. 관측: {face!r}")


def wait_for_registered_face(robot, vision, dialog, poses, args, inspect=None):
    """Wake word -> raise the head -> face check. When the face is not found or not registered the robot says so,
    lowers its head back to the waiting pose and waits for the wake word again instead of stopping."""
    from lab_entry_vision import LabVisionTimeout

    while True:
        print("[대기] 펜던트의 대기 자세 확인. 호출어를 기다립니다.", flush=True)
        panel = getattr(args, "web_panel", None)
        if panel:
            panel.update(phase="idle", drawer=panel.state["drawer"] if panel.state["drawer"] == "fault" else "idle" if panel.admin else "unavailable",
                         user=None, task=None, step=None, active_level=None)
            panel.listen("wake", None, inspect)
        else:
            listen_for_wake_word(120.)
        # the sentence is spoken while the head rises; the face check starts after both are done
        dialog.say_during("네, 부르셨어요? 고개를 들어 얼굴을 확인할게요. 카메라를 바라봐 주세요.",
                          lambda: robot.move_camera_view(poses["waiting"], poses["greeting"]))
        try:
            if panel:
                panel.update(phase="face")
            try:
                face = vision.get_face()
            except LabVisionTimeout as error:
                print(f"[얼굴 재확인] {error}", flush=True)
                dialog.say("카메라 중앙에 한 분만 서서 바라봐 주세요.", prewarm=False)
                face = vision.get_face()
            user = identify_user(face, args)
            if panel:
                panel.update(phase="intent", user=user)
            return user
        except (LabVisionTimeout, FaceNotRecognized) as error:
            print(f"[얼굴 확인 실패] {error}", flush=True)
            dialog.say_during("얼굴을 확인하지 못했어요. 고개를 숙이고 기다릴게요. 다시 불러 주세요.",
                              lambda: robot.move_camera_view(poses["greeting"], poses["waiting"]))


def new_dialog(args):
    import lab_dialog

    panel = getattr(args, "web_panel", None)
    if not panel:
        return lab_dialog.Dialog(VOICE, speak=not args.no_voice, typed=args.typed_input)

    class TabletDialog(lab_dialog.Dialog):
        def say(self, text, *, prewarm=True):
            notice = panel.say(text)
            super().say(text, prewarm=False)
            if not args.no_voice:
                panel.play_speech(notice, self.render_speech(text))

        def hear(self, timeout=20.):
            return panel.listen("reply", timeout)

    return TabletDialog(VOICE, speak=False)


# UNSUPPORTED_TASK_TEXT = {
#     "RETURN": "물품 반환", "NEED": "물품 반환",
# }
# 물품 반환(RETURN/NEED)은 출입 상태 변경 없이 RETRIEVE_ITEMS(단독 물품 반환) 흐름으로 처리한다.
UNSUPPORTED_TASK_TEXT = {}
ITEM_REQUEST_INTENTS = ("RETURN", "NEED")


def ready_local_mic(device, level):
    """Find the laptop microphone and set its capture level; fall back to the tablet mic when it is missing."""
    import sounddevice

    query = None if device == "default" else (int(device) if device.isdecimal() else device)
    try:
        name = sounddevice.query_devices(query, "input")["name"]
    except (ValueError, sounddevice.PortAudioError):
        print("\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n"
              f"[UI] 노트북 마이크 '{device}'를 찾지 못했어요. USB 연결을 확인하세요.\n"
              "[UI] 이번 실행은 태블릿 마이크로 듣습니다.\n"
              "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n", file=sys.stderr, flush=True)
        return None
    card = re.search(r"\(hw:(\d+),", name)
    if device != "default" and level >= 0 and card:
        done = subprocess.run(["amixer", "-q", "-c", card[1], "sset", "Mic", str(level)], check=False,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f"[UI] 마이크 감도 {level}/16" + ("" if done.returncode == 0 else " 설정 실패(현재 값 유지)"), flush=True)
    return device


def prepare_terminal_mic(args):
    """UI-less runs: pick the microphone once (C270 when plugged in) for the wake-word and listening subprocesses.

    The choice is handed down in VOICE_MIC_DEVICE / LOCKERBOT_MIC_GAIN (and PULSE_SOURCE in Docker); the C270's
    capture level is set like the tablet-UI path (PR #26, --ui-mic-level).
    """
    try:
        import lab_mic
    except ImportError as error:
        print(f"[마이크] 마이크 선택을 건너뜁니다: {error}", flush=True)
        return
    if args.mic is not None:
        os.environ["VOICE_MIC_DEVICE"] = args.mic
    try:
        device, what, name = lab_mic.resolve()
    except RuntimeError as error:
        print("\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n"
              f"[마이크] {error}\n[마이크] 이번 실행은 기본 마이크로 듣습니다.\n"
              "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n", file=sys.stderr, flush=True)
        device, what, name = None, "기본 마이크", None
    os.environ["VOICE_MIC_DEVICE"] = "default" if device is None else ("pulse" if device == "pulse" else name or str(device))
    os.environ["LOCKERBOT_MIC_GAIN"] = str(args.mic_gain)
    level = lab_mic.set_level(name, args.ui_mic_level)
    print(f"[마이크] {what}" + ("" if level is None else f" · 감도 {args.ui_mic_level}/16" + ("" if level else " 설정 실패"))
          + (f" · 증폭 x{args.mic_gain:g}" if args.mic_gain != 1. else ""), flush=True)


def operator(prompt):
    """Log each step without waiting for a confirmation keystroke."""
    print(f"[자동 진행] {prompt}", flush=True)


def load_teaching(path):
    return json.loads(path.read_text()) if path.exists() else {}


def model_teaching(robot, card_view, calibration, level=MODEL_ANCHOR_LEVEL, *, include_drawer_center=True,
                   include_card_drop=True):
    # 카드 상판·테이블 모델은 항상 2층 닫힌 손잡이(REFERENCE_UPPER_GRIP)에 맞춘 값이다. 물품 층 우선순위(--level)와 무관하다.
    if level != MODEL_ANCHOR_LEVEL:
        raise ValueError("모델 좌표의 기준 손잡이는 2층입니다.")
    from lab_model_layout import TABLE_CENTER, cabinet_positions, camera_centered_pose

    current, solution = robot.tcp()
    joints = robot.request("joints").pos
    flange = robot.flange()
    robot.validate_view_target(joints, current)
    closed_handle = robot.request("view_fk", pos=DRAWERS[level][0], ref=0).conv_posx
    if len(closed_handle) != 6 or not all(math.isfinite(value) for value in closed_handle):
        raise RuntimeError("2층 닫힌 손잡이의 순기구학 값을 읽지 못했습니다.")
    teaching = cabinet_positions(closed_handle)
    for distance in (420., 380., 460., 340., 500.):
        try:
            pose = camera_centered_pose(TABLE_CENTER, card_view, current, flange, calibration, distance)
            target = robot.camera_target_joints(pose, joints, solution)
        except (ValueError, RuntimeError):
            continue
        teaching["tray_scan"] = {"tcp": pose, "joints": target.tolist()}
        break
    else:
        raise RuntimeError("카드 관측 방향을 유지하며 테이블 중앙을 볼 수 있는 IK 자세가 없습니다.")
    for name in (*(CARD_POINTS if include_card_drop else ()), *(DRAWER_POINTS if include_drawer_center else ())):
        pose = teaching[name]["tcp"]
        target = robot.camera_target_joints(pose, joints, solution)
        teaching[name]["joints"] = target.tolist()
    print(f"[모델 기준 · BASE mm] 2층 닫힌 손잡이 FK: {list(closed_handle)[:3]}", flush=True)
    for name in ("tray_scan", *(("card_drop_release",) if include_card_drop else ()),
                 *(("drawer_center_place",) if include_drawer_center else ())):
        print(f"[모델 기준 · 확인 필요] {name}: {[round(v, 1) for v in teaching[name]['tcp']]}", flush=True)
    return teaching


def require_vertical_teaching(teaching, names, *, level=None):
    from scipy.spatial.transform import Rotation

    poses = []
    for name in names:
        point = teaching.get(name, {})
        if not point or (level is not None and point.get("level") != level):
            raise RuntimeError(f"{name} 교시 자세가 없습니다. --teach {name}으로 저장하세요.")
        pose = point.get("tcp", [])
        if len(pose) != 6 or any(not math.isfinite(value) for value in pose):
            raise RuntimeError(f"{name}의 grip 자세에는 유한한 값 6개가 필요합니다.")
        poses.append(pose)
    above, release = poses
    orientation_above, orientation_release = Rotation.from_euler(
        "ZYZ", [above[3:], release[3:]], degrees=True)
    if (math.dist(above[:2], release[:2]) > 3. or above[2] - release[2] < 10.
            or math.degrees((orientation_above.inv() * orientation_release).magnitude()) > 2.):
        raise RuntimeError(f"{names[0]}와 {names[1]}의 수직 경로를 다시 교시하세요. "
                           "같은 XY·그리퍼 방향에서 접근점을 10 mm 이상 높게 잡으세요.")
    if level is not None and orientation_release.apply([0., 0., 1.])[2] > -0.98:
        raise RuntimeError("서랍 중앙 적치 자세는 그리퍼가 아래로 향하도록 교시하세요.")
    return above, release


def tray_ceiling(teaching):
    """BASE Z above which a tray scan detection cannot be an item lying on the tray."""
    return min(teaching[name]["tcp"][2] for name in ("tray_corner_a", "tray_corner_b")) + TRAY_ITEM_MAX_HEIGHT_MM


def scan_with_retries(vision, robot, calibration, attempts=4, *, max_z_mm=None, require_axis=True):
    """이동 직후에는 깊이 영상이 불안정할 수 있어, 잠시 안정시킨 뒤 일시적 실패만 다시 시도한다."""
    from lab_entry_vision import LabVisionError, LabVisionTimeout

    time.sleep(1.5)  # 도착 직후 자동 노출·깊이 안정화
    for attempt in range(1, attempts + 1):
        try:
            kwargs = {"finger_opening_mm": RG2_IDLE_OPENING / 10., "max_base_z_mm": max_z_mm}
            if not require_axis:
                kwargs["require_axis"] = False
            return vision.scan_items(robot, calibration, **kwargs)
        except (LabVisionError, LabVisionTimeout) as error:
            if attempt == attempts:
                raise
            print(f"[스캔 재시도 {attempt}/{attempts - 1}] {error}", flush=True)
            time.sleep(1.)


def face_settings(args):
    # 팀 얼굴 DB(InsightFace)는 training/face_recognition_test/ 에 둔다. 모델 폴더(models/)에 둔 경우도 찾는다.
    for folder in (args.face_models.parent, args.face_models):
        for backend in ("insightface", "sface"):
            database = folder / f"face_db_{backend}.npz"
            if database.is_file():
                return {"db": database, "model_dir": args.face_models, "backend": backend,
                        "empty_db": args.test_unknown_face, "cpu": True,
                        "camera": getattr(args, "face_camera", None)}
    return {"db": args.face_models.parent / "face_db_insightface.npz", "model_dir": args.face_models,
            "backend": "insightface", "empty_db": args.test_unknown_face, "cpu": True,
            "camera": getattr(args, "face_camera", None)}


def teach_point(args):
    from track_card import Robot
    from dsr_msgs2.srv import GetCurrentPosj, GetCurrentTcp, GetRobotState

    robot = Robot(args.prefix, allow_motion=False)
    try:
        for key, service, suffix in (
            ("tcp_name", GetCurrentTcp, "tcp/get_current_tcp"),
            ("state", GetRobotState, "system/get_robot_state"),
            ("joints", GetCurrentPosj, "aux_control/get_current_posj"),
        ):
            client = robot.node.create_client(service, f"{args.prefix}/{suffix}")
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError(f"상태 조회 서비스 없음: {client.srv_name}")
            robot.client[key] = client, service
        if robot.request("tcp_name").info != "grip" or robot.request("state").robot_state != 1:
            raise RuntimeError("펜던트에서 grip TCP를 활성화하고 직접교시를 해제한 대기 상태로 두세요.")
        level = int(args.teach[-1]) if args.teach in DRAWER_VIEW_POINTS else args.level
        save_teach_point(robot, args.teaching, args.teach, level)
    finally:
        robot.close()


def save_teach_point(robot, path, name, level):
    pose, _ = robot.tcp()
    points = load_teaching(path)
    points[name] = {"tcp": pose, "joints": list(robot.request("joints").pos)}
    if name.startswith("drawer_"):
        points[name]["level"] = level
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(points, indent=2) + "\n")
    temporary.replace(path)
    print(f"[교시 저장] {name}: {pose} → {path}", flush=True)


def open_robot(args):
    """HandoverRobot with the same start checks as run(): standby, grip TCP, flange axes."""
    from track_card import angular_error
    from track_card_v5 import HandoverRobot

    robot = HandoverRobot(args.prefix)
    try:
        robot.require_standby()
        robot.select_grip_tcp()  # grip 이 아니면 grip 으로 지정하고 확인한다(드라이버를 새로 켜면 풀린다)
        current, _ = robot.tcp()
        if angular_error(robot.flange(), current) > 2.:
            raise RuntimeError("활성 grip TCP의 회전축이 저장된 v5 조건과 다릅니다.")
    except BaseException:
        robot.close()
        raise
    return robot


def drawer_view_pose(teaching, level):
    """Taught open-drawer observation pose (from --teach drawer_view_<층>) or a guidance error."""
    import numpy as np

    entry = teaching.get(f"drawer_view_{level}")
    command = f"bash scripts/run_lockerbot_lab.sh --teach drawer_view_{level}"
    if not entry or entry.get("level") != level:
        raise RuntimeError(f"{level}층 서랍 관측 자세가 교시되지 않았습니다. 서랍을 연 뒤 안쪽이 보이도록 팔을 직접교시하고 "
                           f"교시를 해제한 다음  {command}  를 실행하세요(서랍 열기: --drawer-cycle open --level {level} --drawer-io controller).")
    for key in ("tcp", "joints"):
        values = np.asarray(entry.get(key, ()), dtype=float)
        if values.shape != (6,) or not np.isfinite(values).all():
            raise RuntimeError(f"{level}층 관측 자세의 {key} 값이 올바르지 않습니다. {command} 로 다시 교시하세요.")
    return entry


def teach_floor(args):
    """Open each drawer, go to its taught observation pose and record four clicked floor corners."""
    import lab_drawer_space as space

    levels = (args.floor_level,) if args.floor_level else space.LEVELS
    teaching = load_teaching(args.teaching)
    views = {level: drawer_view_pose(teaching, level) for level in levels}  # 팔을 움직이기 전에 모두 확인
    from lab_entry_vision import FloorTeachAborted, LabVision
    from track_card import load_calibration

    calibration = load_calibration(args.calibration)
    robot = None
    vision = LabVision(face_settings(args), args.card_weights, args.item_weights, load_face=False, preview=False)
    try:
        robot = open_robot(args)
        motion = LabMotion(robot, teaching, args.drawer_io)
        for level in levels:
            print(f"[바닥 교시] {level}층: 서랍을 열고 교시한 관측 자세로 이동합니다.", flush=True)
            motion.drawer(level, True)
            motion.joint(f"{level}층 서랍 관측 자세", views[level]["joints"])
            time.sleep(DRAWER_OBSERVE_SETTLE_SECONDS)
            print("[바닥 교시] 영상에서 바닥 모서리 네 점을 둘레 순서대로 클릭하세요. 클릭은 좌표 기록만 하고 팔은 움직이지 않습니다.", flush=True)
            try:
                result = vision.pick_floor_corners(robot, calibration, level)
            except FloorTeachAborted as error:
                print(f"[바닥 교시] {error} 서랍을 닫습니다.", flush=True)
                motion.drawer(level, False)
                raise
            record = space.floor_record(level, result["corners"], result["pixels"], result["flange"],
                                        views[level]["joints"], views[level]["tcp"], result["image_size"], args.calibration)
            space.save_floor(args.space_file, record)
            print(f"[바닥 교시 저장] {level}층 평면 오차 {record['plane']['rms_mm']:.1f} mm, 바닥 z {record['floor_z_mm']:.1f} mm "
                  f"→ {args.space_file}", flush=True)
            motion.drawer(level, False)
        print("[바닥 교시] 완료. 이제 --execute --drawer-plan 으로 전체 흐름을 시험할 수 있습니다.", flush=True)
    finally:
        vision.close()
        if robot is not None:
            robot.close()


UNKNOWN_BIN_FILE = LAB_CONFIG / "unknown-object-bin.json"
UNKNOWN_BIN_MAX_TILT_DEG = 5.0       # the gripper must hang straight down at each corner
UNKNOWN_BIN_MAX_HEIGHT_SPREAD_MM = 10.0
UNKNOWN_BIN_MIN_EDGE_MM = 60.0
ALIGN_SPEED_MM_S = 20.0
ALIGN_MAX_TILT_DEG = 45.0            # larger corrections are left to the operator (big wrist motions)


def _read_key(prompt):
    """One key without Enter (Enter itself returns "\\n")."""
    import termios
    import tty

    print(prompt, end="", flush=True)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        key = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    print(flush=True)
    return "\n" if key in ("\r", "\n") else key.lower()


def tool_tilt_deg(pose):
    """Angle between the TCP z axis and straight down (BASE -Z)."""
    from scipy.spatial.transform import Rotation

    tool_z = Rotation.from_euler("ZYZ", pose[3:], degrees=True).apply([0., 0., 1.])
    return math.degrees(math.acos(max(-1., min(1., -float(tool_z[2])))))


def vertical_pose(pose):
    """Same TCP position, tool z straight down, tool x kept as close as possible to its current heading."""
    import warnings

    import numpy as np
    from scipy.spatial.transform import Rotation

    rotation = Rotation.from_euler("ZYZ", pose[3:], degrees=True).as_matrix()
    x = rotation[:, 0].copy()
    x[2] = 0.
    if np.linalg.norm(x) < 1e-3:
        x = np.cross(rotation[:, 1], [0., 0., -1.])
        x[2] = 0.
    x /= np.linalg.norm(x)
    z = np.array([0., 0., -1.])
    y = np.cross(z, x)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        angles = Rotation.from_matrix(np.column_stack((x, y, z))).as_euler("ZYZ", degrees=True)
    return [*map(float, pose[:3]), *map(float, angles)]


def wait_for_standby(robot, seconds=5.0):
    """The controller needs a moment after a mode change before it reports STANDBY (1)."""
    deadline = time.monotonic() + seconds
    while robot.request("state").robot_state != 1:
        if time.monotonic() > deadline:
            raise RuntimeError("로봇이 5초 안에 대기 상태가 되지 않았습니다. 직접교시 버튼에서 손을 뗐는지 확인하세요.")
        time.sleep(0.2)


def align_tool_vertical(robot):
    """Turn the grip TCP straight down without translating it."""
    if robot.request("tcp_name").info != "grip":
        print("  펜던트에서 grip TCP를 선택한 뒤 다시 v를 누르세요.", flush=True)
        return
    robot.request("manual", robot_mode=1)
    wait_for_standby(robot)
    current, _ = robot.tcp()
    tilt = tool_tilt_deg(current)
    if tilt < 0.5:
        print(f"  이미 수직입니다(기울기 {tilt:.1f}°).", flush=True)
        return
    if tilt > ALIGN_MAX_TILT_DEG:
        print(f"  기울기 {tilt:.0f}°는 자동 정렬 범위({ALIGN_MAX_TILT_DEG:.0f}°)를 넘습니다. 직접교시로 대략 세운 뒤 다시 v를 누르세요.",
              flush=True)
        return
    target = vertical_pose(current)
    print("  제자리 수직 회전 경로를 검사합니다.", flush=True)
    try:
        if not robot.check_path(current, target, deadline=time.monotonic() + 10.):
            print("  경로 검사 시간이 초과됐습니다. 직접교시로 조정하세요.", flush=True)
            return
    except RuntimeError as error:
        print(f"  수직 정렬 경로를 사용할 수 없습니다. {error} 직접교시로 조정하세요.", flush=True)
        return
    print(f"  현재 위치에서 수직으로 맞춥니다(기울기 {tilt:.1f}° → 0°).", flush=True)
    robot.move(target, speed_mm_s=ALIGN_SPEED_MM_S)
    after, _ = robot.tcp()
    print(f"  정렬 완료: 기울기 {tool_tilt_deg(after):.2f}°. 다시 직접교시로 손끝을 모서리에 내려 주세요.", flush=True)


def unknown_bin_geometry(corners_mm):
    """Plane fit and rectangle check of four taught corners (BASE mm, in walking order around the plate)."""
    import numpy as np

    pts = np.asarray(corners_mm, dtype=float)
    centre = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - centre)
    normal = vt[2] if vt[2][2] > 0 else -vt[2]
    rms = float(np.sqrt(np.mean(((pts - centre) @ normal) ** 2)))
    edges = [float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])) for i in range(4)]
    angles = []
    for i in range(4):
        a, b = pts[i - 1] - pts[i], pts[(i + 1) % 4] - pts[i]
        angles.append(math.degrees(math.acos(max(-1., min(1., float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b))))))))
    xy = pts[:, :2]
    cross = [float(np.cross(xy[(i + 1) % 4] - xy[i], xy[(i + 2) % 4] - xy[(i + 1) % 4])) for i in range(4)]
    convex = all(c > 0 for c in cross) or all(c < 0 for c in cross)
    long_edge = pts[1] - pts[0] if edges[0] >= edges[1] else pts[2] - pts[1]
    return {
        "centre_mm": [round(float(v), 2) for v in centre],
        "plane_normal": [round(float(v), 5) for v in normal],
        "plane_rms_mm": round(rms, 2),
        "height_spread_mm": round(float(pts[:, 2].max() - pts[:, 2].min()), 2),
        "edges_mm": [round(e, 1) for e in edges],
        "corner_angles_deg": [round(a, 1) for a in angles],
        "size_mm": [round((edges[0] + edges[2]) / 2, 1), round((edges[1] + edges[3]) / 2, 1)],
        "long_axis_yaw_deg": round(math.degrees(math.atan2(long_edge[1], long_edge[0])) % 180., 1),
        "convex_in_order": convex,
    }


def teach_unknown_bin(args):
    """Record the four corners of the unknown-object bin (perforated plate on the drawer table) by direct teaching."""
    from dsr_msgs2.srv import GetRobotMode

    if not sys.stdin.isatty():
        raise RuntimeError("엔터를 입력할 수 있는 터미널에서 실행하세요.")
    from track_card_v5 import HandoverRobot

    robot = HandoverRobot(args.prefix)
    previous_mode = None
    switched = False
    corners = []
    try:
        path_prefix = robot.client["manual"][0].srv_name.rsplit("/", 1)[0]
        client = robot.node.create_client(GetRobotMode, f"{path_prefix}/get_robot_mode")
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError("현재 로봇 모드를 조회할 수 없습니다.")
        robot.client["view_mode"] = client, GetRobotMode
        previous_mode = robot.request("view_mode").robot_mode
        if previous_mode not in (0, 1):
            raise RuntimeError(f"직접교시로 바꿀 수 없는 로봇 모드입니다: {previous_mode}")
        robot.require_standby()
        active_tcp = robot.request("tcp_name").info
        if active_tcp != "grip":
            raise RuntimeError(f"활성 TCP가 '{active_tcp or '(없음)'}'입니다. 티칭 펜던트에서 TCP를 grip으로 선택한 뒤 다시 실행하세요. "
                               "(TCP 선택은 명령으로 바꾸지 않습니다)")
        robot.request("manual", robot_mode=0)
        switched = True
        print("[미확인 물체 보관함 교시] 수동 모드로 바꿨습니다. 팔은 이 명령이 움직이지 않습니다.\n"
              "  · 그리퍼를 닫고 수직(손끝이 바로 아래)으로 세운 채, 콕핏/펜던트의 직접교시 버튼으로 옮기세요.\n"
              "  · 손끝을 타공판 모서리 윗면에 살짝 닿게 두고, 버튼을 놓고 손을 뺀 뒤 엔터를 누르세요.\n"
              "  · 네 모서리를 둘레를 따라 한 방향(시계 또는 반시계) 순서로 기록합니다.\n"
              "  · 키: 엔터=기록 · v=제자리 수직 정렬(판에 닿기 전에 사용) · r=직전 점 지우기 · q=취소", flush=True)
        while len(corners) < 4:
            answer = _read_key(f"[모서리 {len(corners) + 1}/4] 엔터=기록 · v=수직 정렬 · r=지우기 · q=취소 > ")
            if answer == "q":
                raise RuntimeError("보관함 교시를 취소했습니다. 저장하지 않았습니다.")
            if answer == "r":
                if corners:
                    corners.pop()
                    print(f"[다시] 모서리 {len(corners) + 1}부터 다시 기록합니다.", flush=True)
                continue
            if answer == "v":
                if robot.request("state").robot_state == 4:
                    print("  직접교시 버튼을 놓은 뒤 v를 누르세요.", flush=True)
                    continue
                try:
                    align_tool_vertical(robot)
                except Exception as error:
                    print(f"  [수직 정렬 실패] {error}\n  → 움직이지 않았습니다. 직접교시로 대략 세운 뒤 다시 v, 또는 직접 맞춰 엔터.", flush=True)
                finally:
                    try:
                        robot.request("manual", robot_mode=0)
                    except Exception as error:
                        print(f"  [주의] 직접교시 모드로 돌리지 못했습니다: {error}. 펜던트에서 모드를 확인하세요.", flush=True)
                continue
            if answer != "\n":
                continue
            if robot.request("state").robot_state == 4:
                print("  직접교시 버튼이 눌린 상태입니다. 버튼을 놓고 로봇이 멈춘 뒤 다시 엔터를 누르세요.", flush=True)
                continue
            if robot.request("tcp_name").info != "grip":
                raise RuntimeError("활성 TCP가 grip이 아닙니다. 펜던트에서 grip을 선택한 뒤 다시 실행하세요.")
            pose, _ = robot.tcp()
            tilt = tool_tilt_deg(pose)
            if tilt > UNKNOWN_BIN_MAX_TILT_DEG:
                print(f"  그리퍼가 수직에서 {tilt:.1f}° 기울어져 있습니다({UNKNOWN_BIN_MAX_TILT_DEG:.0f}° 이내로). "
                      "v를 눌러 수직으로 맞추거나 직접교시로 세운 뒤 다시 엔터를 누르세요.", flush=True)
                continue
            corners.append({"tcp": [round(float(v), 3) for v in pose], "joints": [round(float(v), 3) for v in robot.request("joints").pos],
                            "tilt_deg": round(tilt, 2)})
            print(f"  모서리 {len(corners)} 저장: X {pose[0]:.1f}, Y {pose[1]:.1f}, Z {pose[2]:.1f} mm "
                  f"(기울기 {tilt:.1f}°). 잘못 찍었으면 r 입력 후 엔터로 이 점을 지우고 다시 기록.", flush=True)
    finally:
        if switched and previous_mode == 1:
            try:
                robot.request("manual", robot_mode=1)
                print("[미확인 물체 보관함 교시] 자동 모드로 되돌렸습니다.", flush=True)
            except Exception as error:
                print(f"[주의] 자동 모드로 되돌리지 못했습니다: {error}. 펜던트에서 모드를 확인하세요.", flush=True)
        robot.close()

    geometry = unknown_bin_geometry([c["tcp"][:3] for c in corners])
    problems = []
    if not geometry["convex_in_order"]:
        problems.append("네 점이 둘레 순서가 아닙니다(대각선으로 건너뛰었는지 확인)")
    if geometry["height_spread_mm"] > UNKNOWN_BIN_MAX_HEIGHT_SPREAD_MM:
        problems.append(f"모서리 높이 차가 {geometry['height_spread_mm']} mm로 큽니다(손끝이 판에서 떴는지 확인)")
    if min(geometry["edges_mm"]) < UNKNOWN_BIN_MIN_EDGE_MM:
        problems.append(f"가장 짧은 변이 {min(geometry['edges_mm'])} mm로 너무 짧습니다")
    if any(abs(a - 90.) > 15. for a in geometry["corner_angles_deg"]):
        problems.append(f"모서리 각도 {geometry['corner_angles_deg']}가 직사각형과 많이 다릅니다")
    record = {
        "schema_version": 1,
        "name": "unknown_object_bin",
        "description": "Perforated plate on the drawer table that receives unknown objects. Corners are the active "
                       "grip TCP (BASE, mm / ZYZ deg) with the closed finger tips touching the plate top.",
        "taught_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "tcp_name": "grip",
        "corners": corners,
        "corners_base_mm": [c["tcp"][:3] for c in corners],
        "geometry": geometry,
        "warnings": problems,
    }
    path = args.unknown_bin_file
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(record, indent=2, ensure_ascii=False) + "\n")
    temporary.replace(path)
    print(f"[미확인 물체 보관함 저장] {path}\n"
          f"  크기 {geometry['size_mm'][0]} x {geometry['size_mm'][1]} mm · 중심 {geometry['centre_mm']} mm · "
          f"긴 변 방향 {geometry['long_axis_yaw_deg']}° · 평면 오차 {geometry['plane_rms_mm']} mm · "
          f"높이 차 {geometry['height_spread_mm']} mm", flush=True)
    for problem in problems:
        print(f"[확인 필요] {problem}. 다시 교시하려면 같은 명령을 실행하세요.", flush=True)


def drawer_cycle(args):
    """Open or close one drawer with the proven drawer routine (for teaching the observation pose)."""
    robot = open_robot(args)
    try:
        LabMotion(robot, load_teaching(args.teaching), args.drawer_io).drawer(args.level, args.drawer_cycle == "open")
        print(f"[서랍] {args.level}층 {'열기' if args.drawer_cycle == 'open' else '닫기'} 완료.", flush=True)
    finally:
        robot.close()


def confirm_drawer_view(robot, path, level, read_choice):
    previous_mode = None
    while True:
        choice = read_choice(f"[{level}층] 바닥 모서리 네 곳이 보이면 YES, 자세를 조정하려면 NO, 종료는 Q: ")
        if choice == "Q":
            raise RuntimeError("관측 자세 확인을 취소했습니다. 열린 서랍과 펜던트 모드를 확인하세요.")
        if choice == "NO":
            if previous_mode is None:
                from dsr_msgs2.srv import GetRobotMode

                robot.require_standby()
                if "view_mode" not in robot.client:
                    path_prefix = robot.client["manual"][0].srv_name.rsplit("/", 1)[0]
                    client = robot.node.create_client(GetRobotMode, f"{path_prefix}/get_robot_mode")
                    if not client.wait_for_service(timeout_sec=3):
                        raise RuntimeError("현재 로봇 모드를 조회할 수 없습니다.")
                    robot.client["view_mode"] = client, GetRobotMode
                previous_mode = robot.request("view_mode").robot_mode
                if previous_mode not in (0, 1):
                    raise RuntimeError(f"관측 자세를 조정할 수 없는 로봇 모드입니다: {previous_mode}")
                robot.request("manual", robot_mode=0)
            print("[직접교시] 펜던트/콕핏의 직접교시 버튼을 사용해 자세를 조정하세요. "
                  "버튼을 놓고 손을 뺀 뒤 화면을 확인하고 YES를 입력하세요.", flush=True)
            continue
        if choice != "YES":
            continue
        state = robot.request("state").robot_state
        if state == 4:
            print("[직접교시] 버튼을 놓고 로봇이 정지한 뒤 다시 YES를 입력하세요.", flush=True)
            continue
        robot.require_standby()
        if robot.request("tcp_name").info != "grip":
            raise RuntimeError("grip TCP를 선택한 뒤 다시 시작하세요.")
        if previous_mode == 1:
            robot.request("manual", robot_mode=previous_mode)
            robot.require_standby()
        save_teach_point(robot, path, f"drawer_view_{level}", level)
        return


def review_drawer_views(args):
    import select

    import cv2
    from lab_card_geometry import RealSenseSource
    from lab_entry_vision import CAMERA_SIZE
    from lab_model_layout import cabinet_positions
    from track_card_v4 import stop_if_needed

    if not sys.stdin.isatty():
        raise RuntimeError("YES/NO를 입력할 수 있는 터미널에서 실행하세요.")
    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        raise RuntimeError("RealSense 미리보기를 열 수 있는 데스크톱 터미널에서 실행하세요.")
    levels = (args.floor_level,) if args.floor_level else (1, 2)
    robot = open_robot(args)
    camera = None
    window = "Lockerbot - Drawer view"
    window_open = False
    try:
        motion = LabMotion(robot, {}, args.drawer_io)
        handle = robot.request("view_fk", pos=DRAWERS[MODEL_ANCHOR_LEVEL][0], ref=0).conv_posx
        if len(handle) != 6 or not all(math.isfinite(value) for value in handle):
            raise RuntimeError("2층 닫힌 손잡이의 순기구학 값을 읽지 못했습니다.")
        target = cabinet_positions(handle)["drawer_center_above"]["tcp"]
        camera = RealSenseSource(width=CAMERA_SIZE[0], height=CAMERA_SIZE[1])
        cv2.namedWindow(window)
        window_open = True
        for level in levels:
            print(f"[{level}층] 기존 서랍 위 테스트 목표(grip TCP): {[round(v, 1) for v in target]}", flush=True)
            if input(f"[{level}층] 서랍이 닫혀 있고 이동 경로가 비었으면 YES: ").strip().upper() != "YES":
                return
            motion.drawer(level, True)
            current, _ = robot.tcp()
            robot.move_camera_view(current, target)

            def read_choice(prompt):
                print(prompt, end="", flush=True)
                while True:
                    frame, _ = camera.read()
                    if frame is not None:
                        cv2.putText(frame, f"Drawer {level} / answer in terminal", (16, 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
                        cv2.imshow(window, frame)
                    cv2.waitKey(1)
                    if select.select([sys.stdin], [], [], 0)[0]:
                        return input().strip().upper()

            confirm_drawer_view(robot, args.teaching, level, read_choice)
            if input(f"[{level}층] 손을 뺐고 서랍을 닫는 경로가 비었으면 YES: ").strip().upper() != "YES":
                print(f"[{level}층] 서랍을 열린 상태로 둡니다.", flush=True)
                return
            motion.drawer(level, False)
        print("[관측 자세 교시] 완료. --teach-floor로 바닥 모서리를 기록하세요.", flush=True)
    except (RuntimeError, KeyboardInterrupt, EOFError):
        print("[관측 중단] 서랍은 자동 복귀하지 않습니다. 열린 서랍과 펜던트 모드를 확인하세요.", flush=True)
        stop_if_needed(robot)
        raise
    finally:
        try:
            try:
                if window_open:
                    cv2.destroyWindow(window)
            finally:
                if camera is not None:
                    camera.release()
        finally:
            robot.close()


def tcp_for_contact(point, angles, correction):
    from scipy.spatial.transform import Rotation

    axis = Rotation.from_euler("ZYZ", angles, degrees=True).apply([0., 0., 1.])
    return [*(float(value - correction * direction) for value, direction in zip(point, axis)), *angles]


def item_grasp_depth(top_z, table_z, correction):
    height = top_z - table_z
    base_depth = max(-correction, min(max(height / 2., ITEM_GRASP_DEPTH_MIN_MM), ITEM_GRASP_DEPTH_MAX_MM))
    return max(0., min(base_depth + ITEM_EXTRA_GRASP_DEPTH_MM, height - ITEM_TABLE_CLEARANCE_MM))


def item_grasp_angles(short_axis_deg, taught_angles, period_deg=180.):
    """Point tool Z down and align its closing X axis with the BASE short axis.

    `period_deg` is 90 for a square item: the pads may close across either pair of sides, so the one nearer the taught
    closing direction is used (the wrist turns least) and the diagonal is never chosen."""
    if short_axis_deg is None:
        return taught_angles
    from scipy.spatial.transform import Rotation

    x, y, _ = Rotation.from_euler("ZYZ", taught_angles, degrees=True).apply([1., 0., 0.])
    reference = math.degrees(math.atan2(y, x))
    # Both signs of the closing axis grip identically (and, for a square, both pairs of sides). Use the nearest.
    closing = reference + math.remainder(short_axis_deg - reference, period_deg)
    return [math.remainder(closing - 180., 360.), 180., 0.]


class LabMotion:
    card_reach_mm = CARD_REACH_MM
    card_clear_mm = CARD_APPROACH_CLEARANCE_MM
    card_entry = "movej"
    soft_grip = True
    wall_push = False  # 기본 수납은 다음 층을 사용하고 기존 물품을 벽 쪽으로 밀지 않는다.
    pushable_labels = PUSHABLE_LABELS
    pending_push = None
    place_gap_mm = PLACE_GAP_MM  # 놓을 때 목표 높이(물품 바닥 기준). 음수면 외력으로 바닥 접촉을 감지해 멈춘다
    push_force_n = PUSH_FORCE_LIMIT_N  # 밀기 외력 한계
    _chained = False  # 직전 drawer() 가 Safe Point 없이 끝났다(다음 서랍으로 바로 이어짐)
    open_drawer_level = None  # 현재 열려 있는 서랍 층(1/2) 또는 None
    last_failures = ()  # 직전 반환/보관 중 실패한 항목 목록
    card_holder = None  # lab_card_holder.CardHolder: 교시한 카드 꽂이 자세. None 이면 수납함 상판에 놓는 예전 동작
    card_user = None
    visit_card_holder_view = False
    _grip_tenths = None  # 드라이버가 기억하는 RG2 힘(0.1 N). 모르면 None
    # 카드 따라가기(card_tracker/card_follow.py): 손에 든 카드를 servol 로 멈추지 않고 따라가 카드 앞까지 간다.
    # 끄거나 조건이 안 맞으면(autonomous 모드 아님 등) 예전처럼 관측 자세에서 MoveJ 로 바로 간다.
    card_follow = False
    card_vision = None   # LabVision
    card_calibration = None
    card_label = None
    card_follow_params = None
    reacquire_card = None  # 카드를 다시 관측하는 함수(run 이 넣는다). None 이면 재시도하지 않는다
    say = None             # 음성 안내(run 이 넣는다)

    def __init__(self, robot, teaching, drawer_io):
        self.robot, self.teaching, self.drawer_io = robot, teaching, drawer_io
        if drawer_io == "controller":
            from dsr_msgs2.srv import SetCtrlBoxDigitalOutput
            service, suffix = SetCtrlBoxDigitalOutput, "set_ctrl_box_digital_output"
        else:
            from dsr_msgs2.srv import SetToolDigitalOutput
            service, suffix = SetToolDigitalOutput, "set_tool_digital_output"
        path = robot.client["state"][0].srv_name.removesuffix("/system/get_robot_state")
        client = robot.node.create_client(service, f"{path}/io/{suffix}")
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError(f"서랍 그리퍼 출력 서비스 없음: {client.srv_name}")
        robot.client["drawer_out"] = client, service

    def set_grip_force(self, force_n):
        """RG2 파지력을 force_n 근처로 맞춘다(2.5 N 단위). 열려 있을 때만 호출한다: 'i'/'d'는 현재 폭 명령을 다시 보낸다."""
        target = int(round(min(force_n, GRIP_MAX_FORCE_N) / GRIP_FORCE_STEP_N)) * 25
        if self._grip_tenths is None:
            for _ in range(int(GRIP_MAX_FORCE_N / GRIP_FORCE_STEP_N)):  # 바닥(0 N)까지 내려 기준을 만든다
                self.robot.gripper("d")
            self._grip_tenths = 0
        while self._grip_tenths > target:
            self.robot.gripper("d")
            self._grip_tenths -= 25
        while self._grip_tenths < target:
            self.robot.gripper("i")
            self._grip_tenths += 25

    def open_for_item(self, opening, label):
        """물품 폭에 맞춰 열고, 닫을 때 쓸 접촉 힘을 미리 맞춘다."""
        self.robot.gripper(str(opening))
        if self.soft_grip:
            self.set_grip_force(GRIP_FORCE_N.get(label, GRIP_FORCE_DEFAULT_N)[0])

    def grip_item(self, label):
        """접촉 힘으로 닫고, 잡혔다고 보면 힘을 조금만 더 올린다(세게 쥐지 않는다)."""
        self.robot.gripper("c")
        time.sleep(GRIP_CONTACT_SECONDS if self.soft_grip else 1.)
        if not self.soft_grip:
            return
        contact, final = GRIP_FORCE_N.get(label, GRIP_FORCE_DEFAULT_N)
        for _ in range(int(round((final - contact) / GRIP_FORCE_STEP_N))):
            self.robot.gripper("i")  # 닫힌 상태에서 힘만 올린다
            self._grip_tenths += 25
            time.sleep(0.2)
        print(f"[파지력] {label}: {contact:g} N 접촉 → {final:g} N", flush=True)
        time.sleep(0.4)

    def joint(self, label, target):
        from track_card_v5 import view_joint_angles

        self.robot.require_standby()
        target = view_joint_angles(target).tolist()
        print(f"[MoveJ] {label} {target}", flush=True)
        self.robot.request("view_movej", timeout=65., pos=target, vel=18., acc=22., mode=0, sync_type=0)
        self.robot.require_standby()
        actual = self.robot.request("joints").pos
        if max(abs(math.remainder(a - b, 360.)) for a, b in zip(actual, target)) > 2.:
            raise RuntimeError(f"{label}: 관절 도착 불일치")

    def taught(self, name):
        self.joint(name, self.teaching[name]["joints"])

    def line(self, target, *, speed=35.):
        from track_card_v4 import verify_move_arrival

        start, _ = self.robot.tcp()
        if not self.robot.check_segments(start, (target,), time.monotonic() + 12.):
            raise RuntimeError("직선 이동 전 역기구학 검사 시간이 지났습니다.")
        self.robot.move(target, speed_mm_s=speed)
        verify_move_arrival(self.robot, target)

    def pulse(self, pin):
        self.robot.require_standby()
        self.robot.request("drawer_out", index=pin, value=1)
        try:
            time.sleep(1.)
        finally:
            self.robot.request("drawer_out", index=pin, value=0)
        time.sleep(1.)

    def drawer(self, level, opening, *, chain_next=False):
        """Open or close one drawer. Between two drawers (close one, open the other) the arm goes straight from one
        handle to the other: `chain_next` skips the Safe Point at the end, and the following call skips the one at the
        start. Coming from anywhere else the Safe Point is still the way in and out."""
        panel = getattr(self, "web_panel", None)
        show_step = panel is not None and panel.state["phase"] == "working"
        if show_step:
            panel.update(step="drawer_open" if opening else "drawer_close", active_level=level)
        closed_grasp, open_grasp, lift = DRAWERS[level]
        chained, self._chained = self._chained, False
        if not chained:
            self.joint("서랍 Safe Point", SAFE)
        self.joint("서랍 손잡이 교시 자세", closed_grasp if opening else open_grasp)
        self.pulse(1)
        if opening:
            self.open_drawer_level = level
        operator(f"{level}층 손잡이가 확실히 파지됐고 이동 경로가 비어 있습니다.")
        if not opening:
            self.joint("서랍 닫기 전 UP", lift)
        start, _ = self.robot.tcp()
        delta = 155. if opening else -155.
        self.line([start[0] + delta, *start[1:]])
        self.pulse(2)
        if not opening:
            self.open_drawer_level = None
        if chain_next:
            self._chained = True  # the next drawer() starts from here
        else:
            self.joint("서랍 Safe Point", SAFE)
        if show_step:
            panel.update(step="store", active_level=level)

    def retreat_to_safe(self, floor=None):
        """Safely lift straight up out of an open drawer or tray zone, move to SAFE, and open the gripper."""
        import numpy as np
        from track_card_v4 import stop_if_needed

        self._chained = False
        try:
            stop_if_needed(self.robot)
        except Exception:  # noqa: BLE001
            pass
        self.robot.require_standby()
        current, _ = self.robot.tcp()
        if floor is not None and "corners_base_mm" in floor and "observe_tcp" in floor:
            corners = np.asarray(floor["corners_base_mm"], dtype=float)
            low = corners[:, :2].min(axis=0) - DRAWER_ZONE_MARGIN_MM - 20.
            high = corners[:, :2].max(axis=0) + DRAWER_ZONE_MARGIN_MM + 20.
            clear_z = float(floor["observe_tcp"][2])
            if np.all(np.asarray(current[:2]) >= low) and np.all(np.asarray(current[:2]) <= high) and current[2] < clear_z:
                self.line([current[0], current[1], clear_z, *current[3:]], speed=PRESS_LIFT_SPEED_MM_S)
        elif "tray_corner_a" in self.teaching and "tray_corner_b" in self.teaching:
            tray_z = min(self.teaching[k]["tcp"][2] for k in ("tray_corner_a", "tray_corner_b"))
            if current[2] < tray_z + 70.:
                self.line([current[0], current[1], tray_z + 80., *current[3:]], speed=PRESS_LIFT_SPEED_MM_S)
        self.joint("서랍 Safe Point", SAFE)
        self.robot.gripper(str(RG2_IDLE_OPENING))

    def recover_open_drawer(self, floors=None):
        """Close any drawer left open after an interrupted operation."""
        level = self.open_drawer_level
        if level is None:
            self._chained = False
            return
        floor = (floors or {}).get(level)
        try:
            self.retreat_to_safe(floor)
            self.drawer(level, False)
        except Exception as error:  # noqa: BLE001
            print(f"[서랍 복구 실패] {level}층 서랍 자동 닫기 실패: {error}", flush=True)

    def choose_card_route(self, tracker, view, plan, correction):
        """과회전·테이블 접촉 없는 카드 접근 자세를 고른다. 이동 명령은 보내지 않는다.

        RG2는 접근축 기준 180° 대칭이라 손가락 앞뒤를 바꾼 자세도 같은 집기다. 두 방향의
        MoveJ 목표 관절을 비교해 회전이 작고 팔·그리퍼가 테이블에서 충분히 뜬 쪽을 쓴다.
        """
        import numpy as np
        from scipy.spatial.transform import Rotation
        from lab_arm_clearance import path_problem

        poses = (plan.pre_grasp, plan.grasp, plan.lift)
        flipped_rotation = Rotation.from_euler("ZYZ", poses[1][3:], degrees=True) * Rotation.from_euler("z", 180, degrees=True)
        flipped_angles = flipped_rotation.as_euler("ZYZ", degrees=True).tolist()
        candidates = (("기본 손가락 방향", poses),
                      ("손가락 앞뒤 반대", [[*pose[:3], *flipped_angles] for pose in poses]))
        joints = np.asarray(tracker.request("joints").pos, dtype=float)
        _, solution = tracker.tcp()
        best, reasons = None, []
        for label, candidate in candidates:
            corrected = [tcp_for_contact(pose[:3], pose[3:], correction) for pose in candidate]
            targets = []
            try:
                targets.append(np.asarray(tracker.camera_target_joints(corrected[0], joints, solution), dtype=float))
            except RuntimeError as error:  # PathRejected 포함
                reasons.append(f"{label}: {error}")
            # 컨트롤러가 알려 주는 다른 IK 구성도 비교한다(어깨·팔꿈치는 크게 바꾸지 않는 해만).
            for sol_space in range(8):
                try:
                    answer = tracker.request("ik", pos=corrected[0], sol_space=sol_space, ref=0)
                    angles = np.asarray(answer.conv_posj, dtype=float).copy() if answer is not None else None
                except (RuntimeError, AttributeError, TypeError, ValueError):
                    continue
                if angles is None or angles.shape != (6,) or not np.isfinite(angles).all():
                    continue
                for axis in (3, 5):  # J4·J6는 현재 각도와 이어지는 등가 각으로 맞춘다
                    angles[axis] = joints[axis] + math.remainder(angles[axis] - joints[axis], 360.)
                if np.any(np.abs(angles) > [360., 360., 150., 360., 360., 360.]):
                    continue
                if np.max(np.abs(angles[:3] - joints[:3])) > 60.:
                    continue
                try:
                    tracker.validate_view_target(angles, corrected[0])
                except RuntimeError:
                    continue
                targets.append(angles)
            for target in targets:
                turn = float(np.max(np.abs(target - joints)))
                problem = path_problem(joints, target)
                if turn > MAX_CARD_APPROACH_TURN_DEG:
                    problem = problem or f"관절 최대 회전 {turn:.0f}°가 권장 {MAX_CARD_APPROACH_TURN_DEG:.0f}°보다 큽니다"
                if problem:
                    reasons.append(f"{label}: {problem}")
                # 문제가 없는 후보를 먼저, 그다음 회전이 작은 후보를 고른다.
                rank = (problem is not None, turn)
                if best is None or rank < best[0]:
                    best = (rank, label, corrected, target, problem)
        if best is None:
            raise RuntimeError("카드 접근 자세의 IK 해를 찾지 못했습니다. 카드 위치를 바꿔 다시 보여 주세요. "
                               + " | ".join(dict.fromkeys(reasons))[:700])
        if best[4]:
            # 요청에 따라 이동을 막지 않는다: 컨트롤러의 외력·충돌 감지와 비상정지에 맡긴다.
            print(f"[경고] 보수적 기준을 넘지만 카드를 집으러 이동합니다: {best[4]}", flush=True)
        best = (best[0][1], best[1], best[2], best[3])
        # move_camera_view 가 이 관절 목표를 그대로 쓰도록 등록한다(없으면 자체 선택).
        tracker.view_joints[tuple(best[2][0])] = best[3].tolist()
        print(f"[카드 접근] {best[1]} 선택, 관절 최대 회전 {best[0]:.0f}°, "
              f"관절 목표 {[round(v, 1) for v in best[3].tolist()]}", flush=True)
        return best[2]

    def joint_pose(self, tracker, pose, label):
        """TCP 목표를 관절 이동(MoveJ)으로 천천히 간다.

        카드 앞에서는 손목이 J5≈0(특이점) 근처라 MoveL이 중간에 서고 경로를 벗어난다(실측: J5 7.5°에서 정지).
        거리가 100 mm 안팎이라 관절 보간으로 가도 손끝 경로 차이는 작고, 특이점 감속·정지가 없다.
        """
        import numpy as np
        from track_card_v4 import verify_move_arrival

        tracker.require_standby()
        joints = np.asarray(tracker.request("joints").pos, dtype=float)
        _, solution = tracker.tcp()
        target = np.asarray(tracker.camera_target_joints(pose, joints, solution), dtype=float)
        turn = float(np.max(np.abs(target - joints)))
        print(f"[MoveJ] {label}. 최대 관절 회전 {turn:.1f}°", flush=True)
        tracker.request("view_movej", timeout=max(15., turn / CARD_FINAL_JOINT_SPEED_DEG_S + 10.),
                        pos=target.tolist(), vel=CARD_FINAL_JOINT_SPEED_DEG_S, acc=30.,
                        time=0., radius=0., mode=0, blend_type=0, sync_type=0)
        verify_move_arrival(tracker, pose)

    def set_singularity_mode(self, mode):
        """Doosan motion/set_singularity_handling: 0 AVOID(자동 회피, 경로 이탈 가능), 1 TASK_STOP, 2 VAR_VEL(가변 속도)."""
        from dsr_msgs2.srv import SetSingularityHandling

        path = self.robot.client["state"][0].srv_name.removesuffix("/system/get_robot_state")
        client = self.robot.node.create_client(SetSingularityHandling, f"{path}/motion/set_singularity_handling")
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError(f"특이점 처리 서비스 없음: {client.srv_name}")
        future = client.call_async(SetSingularityHandling.Request(mode=mode))
        self.robot.rclpy.spin_until_future_complete(self.robot.node, future, timeout_sec=5.)
        if not future.done() or not future.result().success:
            raise RuntimeError(f"특이점 처리 모드 {mode} 설정에 실패했습니다.")

    def enter_card(self, tracker, approach, grasp, retreat, settle_seconds):
        """카드 진입 → RG2 닫기 → 들기 → 접근점 복귀. 기본은 저속 MoveJ, --card-entry movel 이면 가변 속도 MoveL."""
        if self.card_entry == "movel":
            from track_card_v5 import STRAIGHT_GRASP_SPEED_MM_S, move_with_recovery

            print("[집기] 특이점 가변 속도(DR_VAR_VEL) 모드로 저속 MoveL 진입.", flush=True)
            self.set_singularity_mode(2)
            try:
                move_with_recovery(tracker, grasp, STRAIGHT_GRASP_SPEED_MM_S, (approach,))
                self.robot.gripper("c")
                time.sleep(settle_seconds)
                move_with_recovery(tracker, retreat, STRAIGHT_GRASP_SPEED_MM_S, (approach,))
                move_with_recovery(tracker, approach, STRAIGHT_GRASP_SPEED_MM_S, (approach,))
            finally:
                try:
                    self.set_singularity_mode(0)
                except RuntimeError as error:
                    print(f"[경고] 특이점 처리 모드를 기본(AVOID)으로 되돌리지 못했습니다: {error}", flush=True)
            return
        print("[집기] 카드 앞 손목 특이점을 피해 저속 MoveJ로 진입.", flush=True)
        self.joint_pose(tracker, grasp, "카드 집기점 진입")
        self.robot.gripper("c")
        time.sleep(settle_seconds)
        self.joint_pose(tracker, retreat, "카드 들기")
        self.joint_pose(tracker, approach, "접근점 복귀")

    def card_via_tray(self, next_pose):
        """카드를 집은 자리에서 꽂이로 바로 가지 않고, 트레이 위 높은 곳을 한 번 거친다.

        집은 위치에 따라 바로 가면 카드나 그리퍼가 서랍·테이블 틀을 스칠 수 있다. 경유점은 트레이(테이블 중앙)를
        보는 자세(tray_scan)의 높이·위치에, 방향은 다음에 갈 꽂이 접근 자세와 같게(카드가 곧게 매달린 채) 한다.
        tray_scan 이 없으면(모델 좌표를 쓰지 않는 실행) 건너뛴다.
        """
        point = self.teaching.get("tray_scan", {}).get("tcp")
        if not point:
            print("[카드] 트레이 위 경유점(tray_scan)이 없어 꽂이로 바로 갑니다.", flush=True)
            return
        current, _ = self.robot.tcp()
        via = [float(point[0]), float(point[1]), max(float(point[2]), float(current[2]), float(next_pose[2])),
               *[float(v) for v in next_pose[3:]]]
        print(f"[카드] 트레이 위 {[round(v, 1) for v in via[:3]]} 를 거쳐 꽂이로 갑니다.", flush=True)
        self.robot.move_camera_view(current, via)

    def insert_card(self, slot):
        """교시 펜던트로 측정한 카드 꽂이 자세로 카드를 실제로 꽂는다(그리퍼는 카드를 쥔 채 닫혀 있음)."""
        print(f"[카드] 파지 완료. {slot.name} 카드 꽂이에 꽂습니다.", flush=True)
        pre = list(slot.pre_place.posx)
        raised = [*pre[:2], pre[2] + self.card_clear_mm, *pre[3:]]
        # 꽂이 옆을 스치며 접근하지 않도록, 교시한 놓기 전 자세보다 높은 곳까지 먼저 가서 곧게 내려온다.
        current, _ = self.robot.tcp()
        print(f"[카드] {slot.name} 꽂이 위 {self.card_clear_mm:.0f} mm 높은 곳을 거쳐 접근합니다.", flush=True)
        self.robot.move_camera_view(current, raised)
        self.line(pre, speed=CARD_APPROACH_SPEED_MM_S)
        self.line(list(slot.place.posx), speed=CARD_INSERT_SPEED_MM_S)  # 곧게 내려 꽂기
        time.sleep(0.5)
        self.robot.gripper(str(CARD_RELEASE_OPENING))
        time.sleep(CARD_RELEASE_SETTLE_SECONDS)
        self.line(pre, speed=CARD_RETREAT_SPEED_MM_S)  # 곧게 올라가기
        self.line(raised, speed=CARD_APPROACH_SPEED_MM_S)
        self.robot.gripper(str(RG2_IDLE_OPENING))
        print(f"[카드] {slot.name} 카드 꽂이에 꽂았습니다.", flush=True)
        if self.visit_card_holder_view:
            self.joint("카드 꽂이 관측 자세", list(self.card_holder.view.posj))

    def card_retry_view(self):
        """태블릿이 있으면 카드를 다시 찾는 동안 카메라 화면으로 바꿨다가 작업 화면으로 되돌린다."""
        panel = getattr(self, "web_panel", None)
        return panel.card_search() if panel else nullcontext()

    def store_badge(self, tracker, view, target, correction):
        # 집기 순서는 scripts/card_tracker/track_card_v5.py 의 execute_card_grasp 와 같다:
        # MoveJ 접근 → 직선 구간 IK 사전 검사 → 저속 MoveJ 진입(특이점 회피) → RG2 닫기 → 들기 → 접근점 복귀.
        # 달라지는 점은 마지막에 카드를 홀더가 아니라 수납함 고정 상판에 놓는 것뿐이다.
        slot = self.card_holder.slot(self.card_user) if self.card_holder is not None else None
        above = release = None
        if slot is None:
            above, release = require_vertical_teaching(self.teaching, CARD_POINTS)
        for attempt in range(1, CARD_RETRY_MAX + 1):
            try:
                self.grab_card(tracker, view, target)
                break
            except CardRetry as retry:
                if attempt == CARD_RETRY_MAX or self.reacquire_card is None:
                    raise RuntimeError(f"카드를 {attempt}번 시도했지만 집지 못했습니다({retry}).") from retry
                # 카메라 화면을 먼저 띄운 채 안내하고 다시 찾는다. 안내가 끝나길 기다렸다가 화면을 바꾸면
                # 사용자는 무슨 일인지 모른 채 작업 화면만 보게 된다.
                with self.card_retry_view():
                    (self.say or announce)(CARD_RETRY_TEXT.get(str(retry), CARD_RETRY_DEFAULT_TEXT))
                    print(f"[카드] 다시 시도 {attempt + 1}/{CARD_RETRY_MAX} ({retry})", flush=True)
                    target = self.reacquire_card()
                view, _ = tracker.tcp()
        if slot is not None:
            self.card_via_tray(list(slot.pre_place.posx))
            self.insert_card(slot)
            return
        print("[카드] 파지 완료. 수납함 고정 상판으로 이동합니다.", flush=True)
        self.taught("card_drop_above")
        self.line(release, speed=25.)
        self.robot.gripper(str(RG2_IDLE_OPENING))
        time.sleep(1.)
        self.line(above, speed=25.)
        print("[카드] 수납함 고정 상판 위에 놓았습니다.", flush=True)

    def grab_card(self, tracker, view, target, *, lift_mm=None):
        """v5 카드 집기: MoveJ 접근(카드 따라가기) → 저속 진입 → RG2 닫기 → 들기 → 접근점 복귀(카드를 쥔 채 끝남).

        lift_mm: 카드 방향(손끝 +Z 반대)으로 드는 거리. None 이면 v5 기본(LIFT_MM). 꽂이에서 뽑을 때(퇴근)는 더 길게 주고,
        그때는 멈춰 있는 카드라 따라가기(servol)를 쓰지 않는다.
        """
        import numpy as np
        from track_card_v5 import GRIPPER_SETTLE_SECONDS, make_approach_plan

        plan = make_approach_plan(view, target)
        if plan is None:
            raise RuntimeError("카드 집기점이 v5 접근 범위 밖입니다.")
        # v5는 접촉 보정 없이 계획 자세를 그대로 쓴다(correction 0).
        if self.soft_grip:
            self.robot.gripper(str(RG2_IDLE_OPENING))
            self.set_grip_force(CARD_GRIP_FORCE_N)  # 카드는 검증된 최대 힘(이전 물품 파지로 낮아진 힘을 되돌린다)
        approach, grasp, retreat = self.choose_card_route(tracker, view, plan, 0.)
        start = view
        if self.card_follow and lift_mm is None:  # 손에 든 카드만 따라간다. 꽂이의 카드는 멈춰 있다
            followed = self.follow_card(tracker, view, target, plan, approach)
            if followed is not None:
                approach, grasp, retreat = followed
                start, _ = tracker.tcp()
        if lift_mm is not None:
            from scipy.spatial.transform import Rotation
            axis = Rotation.from_euler("ZYZ", grasp[3:], degrees=True).apply([0., 0., 1.])  # 카드 안쪽 방향
            retreat = [*(float(v) for v in (np.asarray(grasp[:3]) - axis * lift_mm)), *grasp[3:]]
            if CARD_PULL_CLEAR_EXTRA_MM:
                approach = [*(float(v) for v in (np.asarray(approach[:3]) - axis * CARD_PULL_CLEAR_EXTRA_MM)), *approach[3:]]
        if self.card_reach_mm:
            # grip TCP를 J6 쪽으로 card_reach_mm 짧게 잡은 것과 같다: 접근점은 그대로 두고 진입점과 들기점만 더 깊이.
            from scipy.spatial.transform import Rotation
            axis = Rotation.from_euler("ZYZ", grasp[3:], degrees=True).apply([0., 0., 1.])
            grasp = [*(float(v) for v in (grasp[:3] + axis * self.card_reach_mm)), *grasp[3:]]
            retreat = [*(float(v) for v in (retreat[:3] + axis * self.card_reach_mm)), *retreat[3:]]
            print(f"[집기] 손끝을 카드 쪽으로 {self.card_reach_mm:g} mm 더 깊이 넣습니다.", flush=True)
        self.robot.gripper(str(RG2_IDLE_OPENING))
        tracker.move_camera_view(start, approach)
        try:
            checked = tracker.check_segments(approach, (grasp, retreat, approach),
                                             deadline=time.monotonic() + 8., wrist_margin_deg=WRIST_MARGIN_DEG)
            if not checked:
                print("[경고] 최종 직선 경로 사전 검사 시간이 초과됐지만 집기를 계속합니다.", flush=True)
        except RuntimeError as error:  # PathRejected 포함. 이동 중 오류는 move_with_recovery 가 처리한다.
            print(f"[경고] 최종 직선 경로 사전 검사에 걸렸지만 집기를 계속합니다: {error}", flush=True)
        self.enter_card(tracker, approach, grasp, retreat, GRIPPER_SETTLE_SECONDS)

    def follow_card(self, tracker, view, target, plan, approach):
        """손에 든 카드를 servol 로 따라가 카드 앞 근처까지 간다. 반환: 멈춘 자리에서 다시 고른 (접근, 진입, 들기) 자세.

        None 이면 따라가기를 쓰지 않은 것이다(모드·경로 조건) → 호출한 쪽이 예전 방식으로 간다.
        따라가다 중단되면(카드를 놓침 등) 카드 관측 자세로 돌아가 RuntimeError.
        카드를 정면 가운데에 들면 집기 자세가 손목 특이점(J5≈0) 근처라 손목까지 돌리는 경로가 거부된다(실측).
        그때만 손목은 관측 자세 그대로 두고 카드 앞 100 mm 물러난 점까지 따라간 뒤, 손목은 기존 MoveJ 로 돌린다.
        """
        from dataclasses import replace

        import numpy as np
        import card_follow as cf
        from track_card_v2 import PathRejected

        try:
            mode = cf.robot_mode(tracker)
        except RuntimeError as error:
            print(f"[카드 따라가기] 로봇 모드를 확인하지 못해 예전 방식으로 갑니다: {error}", flush=True)
            return None
        if mode != 1:
            print("[카드 따라가기] autonomous 모드가 아니라 servol 이 반영되지 않습니다. 예전 방식으로 갑니다.", flush=True)
            return None
        params = self.card_follow_params or cf.Params()

        def preflight(p):
            if p.stage_mm > 0:
                inward = np.asarray(target.inward, dtype=float)
                end = cf.pose_from(np.asarray(plan.pre_grasp[:3]) - inward * p.stage_mm, cf.to_rotation(view))
            else:
                end = approach
            if not tracker.check_segments(view, (end,), deadline=time.monotonic() + 8., wrist_margin_deg=WRIST_MARGIN_DEG):
                raise PathRejected("경로 사전 검사 시간이 초과됐습니다.")

        try:
            preflight(params)
        except PathRejected as error:
            print(f"[카드 따라가기] 손목까지 돌리는 경로 거부({error}). 손목은 고정하고 앞까지만 따라갑니다.", flush=True)
            params = replace(params, stage_mm=CARD_FOLLOW_STAGE_MM)
            try:
                preflight(params)
            except PathRejected as error2:
                print(f"[카드 따라가기] 이 경로도 거부({error2}). 예전 방식으로 갑니다.", flush=True)
                return None

        stream = cf.ServolStream(tracker)
        perception = self.card_vision.follow_perception(self.card_label)
        log = cf.RunLog(Path.home() / ".local/state/lockerbot/card_follow")
        perception.start()
        try:
            result = cf.follow(stream, perception, view, target, self.card_calibration, params, cf.RealClock(), log,
                               initial_rotation=cf.to_rotation(approach))
        finally:
            perception.stop()
            log.close()
            stream.end()
        print(f"[카드 따라가기] {result.outcome} | 수락 {result.accepted} | 최대 못 본 시간 {result.max_lost_s:.2f}s"
              f" | 남은 거리 {result.final_error_mm:.1f} mm | 기록 {log.path}", flush=True)
        if result.outcome != "ARRIVED":
            # 특이점 근처(NEAR_SINGULAR: 계속 가면 보호 정지)·카드 놓침 등: 서보를 끄는 대신 카드 관측 자세로 돌아가
            # 카드를 다시 보여 달라고 하고 처음부터 다시 한다(store_badge 가 재시도).
            current, _ = tracker.tcp()
            with self.card_retry_view():  # 손이 관측 자세로 돌아오는 동안에도 카메라 화면을 보여 준다
                tracker.move_camera_view(current, view)
            raise CardRetry(result.outcome)
        return self.choose_card_route(tracker, view, result.plan, 0.)

    def store_items(self, detections, level, correction, record):
        # The taught corners bound the real tray in BASE XY. Unrelated
        # detections visible elsewhere in the camera frame never become picks.
        corners = [self.teaching[name]["tcp"] for name in ("tray_corner_a", "tray_corner_b")]
        angles = self.teaching["tray_pick_axis"]["tcp"][3:]
        low, high = [min(c[i] for c in corners) for i in range(2)], [max(c[i] for c in corners) for i in range(2)]
        bottom = min(c[2] for c in corners)
        inside = [item for item in detections
                  if low[0] <= item.xyz[0] <= high[0] and low[1] <= item.xyz[1] <= high[1]]
        if not inside:
            if detections:
                print("[트레이] 관측 결과가 트레이 영역 밖에 있어 제외했습니다.", flush=True)
            announce("테이블의 시험 영역에서 보관할 물품이 확인되지 않았어요.")
            return
        if len(inside) > len(DRAWER_SLOT_OFFSETS):
            raise RuntimeError(f"서랍에 한 번에 넣을 수 있는 물품은 최대 {len(DRAWER_SLOT_OFFSETS)}개입니다. 서랍은 열지 않았습니다.")
        lift = 50. if len(inside) == 1 else 80.  # 여러 개일 때는 이웃 물품 위로 충분히 들어 올린다
        picks = []
        for item in inside:
            label, xyz = item.label, item.xyz
            if label not in ITEMS:
                raise RuntimeError("트레이에 지원하지 않는 물품이 있습니다.")
            if not bottom - 8. <= xyz[2] <= bottom + 130.:
                raise RuntimeError(f"{label}의 깊이 또는 높이를 재확인해 주세요.")
            # RG2 numeric width commands use tenths of a millimetre.
            if not math.isfinite(item.width_mm) or not 0. < item.width_mm <= RG2_MAX_OPENING_MM - ITEM_OPENING_MARGIN_MM:
                raise RuntimeError(f"{label}: 파지 폭과 양쪽 여유를 포함하면 RG2의 110 mm 벌림 범위를 사용할 수 없습니다.")
            opening = math.ceil((item.width_mm + ITEM_OPENING_MARGIN_MM) * 10.)
            grasp_angles = item_grasp_angles(item.short_axis_deg, angles, item.axis_period_deg)
            depth = item_grasp_depth(xyz[2], bottom, correction)
            pick = tcp_for_contact(xyz, grasp_angles, -depth)
            print(f"[물품 파지 깊이] {label} · 윗면에서 {depth:.1f} mm · 목표 Z {pick[2]:.1f} mm", flush=True)
            picks.append((label, item, opening, pick, [pick[0], pick[1], xyz[2] + lift, *pick[3:]]))
        above_place, place = require_vertical_teaching(self.teaching, DRAWER_POINTS, level=level)
        for first in range(len(picks)):
            for second in range(first + 1, len(picks)):
                gap = math.dist(picks[first][3][:2], picks[second][3][:2])
                if gap < NEIGHBOR_WARNING_MM:
                    print(f"[경고] {picks[first][0]}와 {picks[second][0]}가 {gap:.0f} mm로 가깝습니다. "
                          "그리퍼가 이웃 물품에 닿을 수 있어 그대로 진행합니다.", flush=True)
        slots = DRAWER_SLOT_OFFSETS[len(picks)]
        for (label, item, opening, _, _), (dx, dy) in zip(picks, slots):
            direction = "교시 방향" if item.short_axis_deg is None else f"BASE {item.short_axis_deg:.1f}°"
            print(f"[물품 파지] {label} · 파지 폭 {item.width_mm:.1f} mm · 닫힘 축 {direction} · "
                  f"RG2 벌림 {opening / 10:.1f} mm · 서랍 칸 ({dx:+.0f}, {dy:+.0f}) mm", flush=True)
        operator(f"{[pick[0] for pick in picks]} {len(picks)}개와 서랍 {level}층의 빈 칸, 이동 경로를 확인했습니다.")
        self.drawer(level, True)
        drawer_closed = False
        placed_labels, failed_labels = [], []
        try:
            for (label, item, opening, pick, above), (dx, dy) in zip(picks, slots):
                try:
                    self.taught("tray_scan")
                    current, _ = self.robot.tcp()
                    self.robot.move_camera_view(current, above)
                    self.open_for_item(opening, label)
                    time.sleep(1.)
                    self.line(pick, speed=25.)
                    self.grip_item(label)
                    operator(f"{label} 물품이 그리퍼에 정상적으로 잡혔습니다.")
                    self.line(above)
                    self.joint("서랍 Safe Point", SAFE)
                    self.taught("drawer_center_above")
                    slot_above = [above_place[0] + dx, above_place[1] + dy, *above_place[2:]]
                    slot_place = [place[0] + dx, place[1] + dy, *place[2:]]
                    if dx or dy:
                        self.line(slot_above, speed=40.)
                    self.line(slot_place, speed=25.)
                    self.robot.gripper(str(opening))
                    time.sleep(1.)
                    self.line(slot_above)
                    self.robot.gripper(str(RG2_IDLE_OPENING))
                    operator(f"{label} 물품이 서랍 안 ({dx:+.0f}, {dy:+.0f}) mm 칸에 놓였습니다.")
                    placed_labels.append(label)
                except Exception as error:  # noqa: BLE001
                    print(f"[보관 실패] {label}: {error}", flush=True)
                    failed_labels.append(label)
                    try:
                        self.retreat_to_safe()
                    except Exception as rec_error:  # noqa: BLE001
                        print(f"[보관 복구 실패] {label}: {rec_error}", flush=True)
            operator("서랍이 닫히는 경로가 비었습니다.")
            self.drawer(level, False)
            drawer_closed = True
        finally:
            if not drawer_closed:
                try:
                    self.retreat_to_safe()
                except Exception:  # noqa: BLE001
                    pass
                try:
                    self.drawer(level, False)
                except Exception as close_err:  # noqa: BLE001
                    print(f"[서랍 복구 실패] {level}층 닫기 실패: {close_err}", flush=True)
        for label in placed_labels:
            record(label, "BELONGING", f"drawer:main:level:{level}")
        self.last_failures = tuple(failed_labels)
        return failed_labels


    def pose_reachable(self, pose):
        """True if the controller has an in-range IK solution for this TCP pose (no motion)."""
        import numpy as np

        limit = np.array([360., 360., 150., 360., 360., 360.])
        for sol_space in range(8):
            try:
                answer = self.robot.request("ik", pos=pose, sol_space=sol_space, ref=0)
                angles = np.asarray(answer.conv_posj, dtype=float) if answer is not None else None
            except (RuntimeError, AttributeError, TypeError, ValueError):
                continue
            if angles is not None and angles.shape == (6,) and np.isfinite(angles).all() and np.all(np.abs(angles) <= limit):
                return True
        return False

    def save_occupancy_image(self, level, floor, occupancy, tag="observed"):
        """빈 자리 판단 근거를 눈으로 확인하는 PNG(초록=여유, 빨강=점유/미지, 노랑=바닥 사각형). 실패해도 진행에 영향 없음."""
        import cv2
        import numpy as np

        try:
            grid = occupancy.grid
            image = np.zeros((grid.height, grid.width, 3), np.uint8)
            image[occupancy.quad > 0] = (60, 160, 60)
            image[occupancy.occupied] = (40, 40, 220)
            image = cv2.resize(image, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
            corners = np.round(grid.to_px(np.asarray(floor["corners_base_mm"])[:, :2]) * 4).astype(np.int32)
            cv2.polylines(image, [corners.reshape(-1, 1, 2)], True, (0, 255, 255), 2)
            folder = Path.home() / ".local/state/lockerbot"
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / f"drawer_{level}F_{tag}.png"
            cv2.imwrite(str(path), cv2.flip(image, 0))
            print(f"[서랍 계획] 점유 지도 저장: {path} (빨강=점유·미지, 초록=여유, 위아래 반전=BASE +Y가 위)", flush=True)
        except (OSError, ValueError, cv2.error) as error:
            print(f"[서랍 계획] 점유 지도 저장 실패(무시): {error}", flush=True)

    def save_observation(self, level, observation):
        """서랍 관측 원자료(깊이 점·물품 윤곽·종류)를 저장한다. 같은 상황을 오프라인에서 다시 계획해 볼 수 있다."""
        import numpy as np

        try:
            folder = Path.home() / ".local/state/lockerbot"
            folder.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(folder / f"drawer_{level}F_observation.npz", points=np.asarray(observation.points, dtype=np.float32),
                                polygons=np.array([np.asarray(p, dtype=float) for p in observation.item_polygons], dtype=object),
                                labels=np.array(observation.item_labels, dtype=str), unprojected=observation.unprojected)
        except (OSError, ValueError) as error:
            print(f"[서랍 계획] 관측 원자료 저장 실패(무시): {error}", flush=True)

    def prepare_picks(self, detections, correction):
        """Items inside the taught table area -> pick data (shared by default and planned storing)."""
        corners = [self.teaching[name]["tcp"] for name in ("tray_corner_a", "tray_corner_b")]
        angles = self.teaching["tray_pick_axis"]["tcp"][3:]
        low, high = [min(c[i] for c in corners) for i in range(2)], [max(c[i] for c in corners) for i in range(2)]
        bottom = min(c[2] for c in corners)
        inside = [item for item in detections
                  if low[0] <= item.xyz[0] <= high[0] and low[1] <= item.xyz[1] <= high[1]]
        picks = []
        for item in inside:
            label, xyz = item.label, item.xyz
            if label not in ITEMS:
                raise RuntimeError("트레이에 지원하지 않는 물품이 있습니다.")
            if not bottom - 8. <= xyz[2] <= bottom + 130.:
                raise RuntimeError(f"{label}의 깊이 또는 높이를 재확인해 주세요.")
            if not math.isfinite(item.width_mm) or not 0. < item.width_mm <= RG2_MAX_OPENING_MM - ITEM_OPENING_MARGIN_MM:
                raise RuntimeError(f"{label}: 파지 폭과 양쪽 여유를 포함하면 RG2의 110 mm 벌림 범위를 사용할 수 없습니다.")
            if len(item.footprint) < 3:
                raise RuntimeError(f"{label}: 바닥 투영 윤곽을 얻지 못해 서랍 자리를 검증할 수 없습니다. 물품을 화면 안쪽으로 옮겨 다시 스캔하세요.")
            opening = math.ceil((item.width_mm + ITEM_OPENING_MARGIN_MM) * 10.)
            grasp_angles = item_grasp_angles(item.short_axis_deg, angles, item.axis_period_deg)
            depth = item_grasp_depth(xyz[2], bottom, correction)
            pick = tcp_for_contact(xyz, grasp_angles, -depth)
            print(f"[물품 파지 깊이] {label} · 윗면에서 {depth:.1f} mm · 목표 Z {pick[2]:.1f} mm", flush=True)
            picks.append({"item": item, "label": label, "opening": opening, "pick": pick,
                          "above": [pick[0], pick[1], xyz[2] + 80., *pick[3:]],
                          "hold_offset": pick[2] - bottom, "angles": grasp_angles})
        return picks, bool(detections)

    # ------------------------------------------------------------------ wall push
    def push_poses(self, floor, push):
        """Hover / start / end TCP poses of a push: closed gripper tilted toward the push direction."""
        import numpy as np
        from scipy.spatial.transform import Rotation
        import lab_drawer_space as space

        plane = space.floor_plane(floor)
        direction = np.asarray(push.direction, dtype=float)
        # pad faces point along the push direction (closing axis parallel to it), then lean the tool forward
        closing = math.degrees(math.atan2(direction[1], direction[0]))
        base = Rotation.from_euler("ZYZ", [math.remainder(closing - 180., 360.), 180., 0.], degrees=True)
        lean = Rotation.from_rotvec(np.array([-direction[1], direction[0], 0.]) * -math.radians(PUSH_TILT_DEG))
        angles = (lean * base).as_euler("ZYZ", degrees=True).tolist()
        contact_height = space.contact_height_mm(push.height_mm)

        def pose(xy, lift=0.):
            return [float(xy[0]), float(xy[1]), plane[0] * xy[0] + plane[1] * xy[1] + plane[2] + contact_height + lift, *angles]
        return {"hover": pose(push.start_xy, PUSH_CLEAR_Z_MM), "start": pose(push.start_xy), "end": pose(push.end_xy),
                "lift": pose(push.end_xy, PUSH_CLEAR_Z_MM)}

    def push_reachable(self, floor, push):
        return all(self.pose_reachable(pose) for pose in self.push_poses(floor, push).values())

    # ------------------------------------------------------------------ external force guard
    def tool_force(self):
        """External force [Fx, Fy, Fz] (BASE frame, N) estimated by the controller from the joint torque sensors."""
        if "tool_force" not in self.robot.client:
            from dsr_msgs2.srv import GetToolForce

            posx_client = self.robot.client["tcp"][0]
            prefix = posx_client.srv_name.rsplit("aux_control/", 1)[0]  # e.g. /dsr01/
            client = self.robot.node.create_client(GetToolForce, prefix + "aux_control/get_tool_force")
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError(f"외력 서비스에 연결하지 못했습니다: {client.srv_name}")
            self.robot.client["tool_force"] = client, GetToolForce
        force = [float(value) for value in self.robot.request("tool_force", timeout=1.0, ref=0).tool_force[:3]]
        if len(force) < 3 or not all(math.isfinite(value) for value in force):
            raise RuntimeError("외력 값이 유효하지 않습니다.")
        return force

    def calibrate_force(self, monitor):
        """Average the force at rest in the pushing posture (tool weight, cable pull) as the baseline."""
        from lab_push_force import BASELINE_SAMPLES

        time.sleep(0.5)
        samples = []
        for _ in range(BASELINE_SAMPLES):
            samples.append(self.tool_force())
            time.sleep(0.05)
        monitor.calibrate(samples)

    def stop_motion(self):
        from track_card_v4 import MOVING, QUICK_STOP

        try:
            self.robot.request("move_stop", timeout=1.0, stop_mode=QUICK_STOP)
        except RuntimeError as error:
            print(f"[정지 요청 실패] {error}", flush=True)
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            try:
                if self.robot.request("state", timeout=0.8).robot_state != MOVING:
                    return
            except RuntimeError:
                return
            time.sleep(0.05)

    def guarded_line(self, target, *, speed, monitor):
        """MoveL that is started asynchronously and watched: the external force is read every cycle and the move
        is stopped the moment it passes the monitor's limit (PushForceExceeded)."""
        from lab_push_force import PushForceExceeded
        from track_card_v2 import ACCELERATION, ROTATION_SPEED
        from track_card_v4 import MOVING, verify_move_arrival

        start, _ = self.robot.tcp()
        if not self.robot.check_segments(start, (target,), time.monotonic() + 12.):
            raise RuntimeError("직선 이동 전 역기구학 검사 시간이 지났습니다.")
        limit = time.monotonic() + math.dist(start[:3], target[:3]) / speed + 8.
        print(f"[MoveL] 외력 감시 이동 {speed:.0f} mm/s(한계 수평 {monitor.limit_xy:g} N · 수직 {monitor.limit_z:g} N).", flush=True)
        self.robot.request("move", timeout=5., pos=list(target), vel=[speed, ROTATION_SPEED], acc=list(ACCELERATION),
                           radius=0., ref=0, mode=0, blend_type=0, sync_type=1)
        began, seen_moving, idle_reads, last_state = time.monotonic(), False, 0, None
        history = []  # (time, tcp xyz): the robot's own position, not just its state flag, says whether it is still moving
        try:
            while True:
                reason = monitor.update(self.tool_force())
                if reason:
                    raise PushForceExceeded(reason)
                state = last_state = self.robot.request("state", timeout=0.8).robot_state
                now = time.monotonic()
                tcp = self.robot.tcp()[0]
                history = [(t, p) for t, p in history if now - t <= GUARDED_STALL_SECONDS] + [(now, tcp[:3])]
                if state == MOVING:
                    seen_moving, idle_reads = True, 0
                else:
                    idle_reads += 1
                if math.dist(tcp[:3], target[:3]) <= GUARDED_ARRIVE_MM and idle_reads >= 2:
                    break  # arrived
                stalled = (now - began > GUARDED_STALL_SECONDS and now - history[0][0] >= GUARDED_STALL_SECONDS * 0.9
                           and math.dist(history[0][1], tcp[:3]) < 0.3)
                if idle_reads >= 3 and stalled:
                    break  # no longer moving and not at the target: stopped short
                if now > limit:
                    raise RuntimeError("외력 감시 이동이 제시간에 끝나지 않아 정지했습니다.")
                time.sleep(0.03)
        except BaseException:
            self.stop_motion()
            raise
        try:
            verify_move_arrival(self.robot, target)
        except RuntimeError as error:
            from lab_push_force import MoveStoppedShort

            self.stop_motion()  # never leave a half-finished move running without the force watch
            stopped_at = self.robot.tcp()[0]
            if math.dist(stopped_at[:3], target[:3]) > 2.:
                raise MoveStoppedShort(f"{error} (로봇 상태 {last_state}, 이동 시작 후 {time.monotonic() - began:.1f}초, "
                                       f"수직 외력 최대 {monitor.peak_z:.1f} N)") from error  # stopped on its own
            raise MoveStoppedShort(f"{error} (로봇 상태 {last_state}, 이동 시작 후 {time.monotonic() - began:.1f}초, "
                                       f"수직 외력 최대 {monitor.peak_z:.1f} N)") from error  # stopped on its own
            raise

    def in_drawer_zone(self, floor, tcp):
        """True when the tool is already above the open drawer (e.g. at its observation pose): no detour is needed."""
        import numpy as np
        import lab_drawer_space as space

        corners = np.asarray(floor["corners_base_mm"], dtype=float)
        low, high = corners[:, :2].min(axis=0) - DRAWER_ZONE_MARGIN_MM, corners[:, :2].max(axis=0) + DRAWER_ZONE_MARGIN_MM
        a, b, c = space.floor_plane(floor)
        return bool(np.all(np.asarray(tcp[:2]) >= low) and np.all(np.asarray(tcp[:2]) <= high)
                    and tcp[2] >= a * tcp[0] + b * tcp[1] + c + DRAWER_ZONE_MIN_Z_MM)

    def execute_push(self, floor, push):
        """Nudge one item toward the wall: closed gripper, tilted, slow short strokes, then straight up.

        The external force on the tool is watched the whole time (descent and every stroke); a push that
        presses harder than push_force_n stops at once. Returns False when the force cannot be read, in which
        case nothing is touched.
        """
        import numpy as np
        from lab_push_force import ForceMonitor, PushForceExceeded

        poses = self.push_poses(floor, push)
        print(f"[밀기] {push.label}를 {tuple(round(v, 2) for v in push.direction)} 방향으로 {push.distance_mm:.0f} mm 밉니다"
              f"(기울기 {PUSH_TILT_DEG:g}°, 접촉 높이 {poses['start'][2]:.0f} mm, 외력 한계 {self.push_force_n:g} N).", flush=True)
        monitor = ForceMonitor(self.push_force_n)
        if self.soft_grip:
            self.robot.gripper(str(RG2_IDLE_OPENING))
            self.set_grip_force(PUSH_GRIP_FORCE_N)
        self.robot.gripper("c")
        time.sleep(1.)
        current, _ = self.robot.tcp()
        if not self.in_drawer_zone(floor, current):  # from the drawer's observation pose there is nothing to detour around
            self.joint("서랍 Safe Point", SAFE)
            current, _ = self.robot.tcp()
        self.robot.move_camera_view(current, poses["hover"])
        try:
            self.calibrate_force(monitor)
        except (ValueError, RuntimeError) as error:
            print(f"[밀기 취소] {error} 외력을 확인할 수 없어 밀지 않습니다.", flush=True)
            self.robot.gripper(str(RG2_IDLE_OPENING))
            return False
        start, end = np.asarray(poses["start"][:3]), np.asarray(poses["end"][:3])
        above = [*poses["start"][:2], poses["start"][2] + PUSH_DESCENT_GUARD_MM, *poses["start"][3:]]
        steps = max(1, int(math.ceil(push.distance_mm / PUSH_STROKE_MM)))
        try:
            self.line(above, speed=30.)
            self.guarded_line(poses["start"], speed=PUSH_SPEED_MM_S, monitor=monitor)  # 바닥을 누르지 않게 외력 보며 하강
            for index in range(1, steps + 1):
                waypoint = [*(start + (end - start) * index / steps).tolist(), *poses["start"][3:]]
                self.guarded_line(waypoint, speed=PUSH_SPEED_MM_S, monitor=monitor)
        except PushForceExceeded as error:
            print(f"[밀기 중단] {error}", flush=True)
        except RuntimeError as error:  # the item resisted: stop here, the caller looks again
            print(f"[밀기 중단] {error}", flush=True)
        current, _ = self.robot.tcp()
        self.line([*current[:2], current[2] + PUSH_CLEAR_Z_MM, *current[3:]], speed=30.)
        self.robot.gripper(str(RG2_IDLE_OPENING))
        print(f"[밀기] 최대 외력 수평 {monitor.peak_xy:.1f} N · 수직 {monitor.peak_z:.1f} N"
              + ("" if monitor.touched else " — 접촉이 감지되지 않았습니다(물품 위로 지나갔을 수 있음. 접촉 높이는 PUSH_CONTACT_* 상수)."),
              flush=True)
        return True

    def lower_to_place(self, target, extra_down_mm=0.):
        """Slow final descent of a placement. With a negative place gap the target is below the floor estimate, so the
        external force is watched and the descent stops (and the item is released) the moment the floor is touched.
        extra_down_mm: how far `target` was already lowered below the gap for a floor estimate that reads high.
        Without a usable force reading both are cut back to 0 (never press into the floor blindly)."""
        from lab_push_force import DOWN_FORCE_RATIO, ForceMonitor, MoveStoppedShort, PushForceExceeded

        if self.place_gap_mm >= 0.:
            self.line(target, speed=PLACE_FINAL_SPEED_MM_S)
            return
        monitor = ForceMonitor(PLACE_CONTACT_FORCE_N / DOWN_FORCE_RATIO)  # vertical limit = PLACE_CONTACT_FORCE_N
        try:
            self.calibrate_force(monitor)
        except (ValueError, RuntimeError) as error:
            print(f"[놓기] 외력을 읽지 못해({error}) 바닥 위 0 mm 까지만 내려갑니다.", flush=True)
            self.line([*target[:2], target[2] - self.place_gap_mm + extra_down_mm, *target[3:]], speed=PLACE_FINAL_SPEED_MM_S)
            return
        try:
            self.guarded_line(target, speed=PLACE_FINAL_SPEED_MM_S, monitor=monitor)
            print(f"[놓기] 목표 높이까지 내려갔습니다(최대 수직 외력 {monitor.peak_z:.1f} N).", flush=True)
        except (PushForceExceeded, MoveStoppedShort):
            print(f"[놓기] 바닥에 닿아 그 자리에서 놓습니다(수직 외력 {monitor.peak_z:.1f} N).", flush=True)

    def press_slide(self, floor, slide, top_z, angles, floor_offset=0.):
        """Take room for the fingers: press the item's top with the closed, vertical gripper and drag it toward the
        middle of the drawer (it slides with the fingertips by friction).

        1) above the top-face centre (depth outline centre), 2) slow descent watched by the force sensor until it
        touches (vertical change PRESS_FORCE_N), searching down to PRESS_FLOOR_GUARD_MM above the floor: the camera
        top was up to ~10 mm too high on the real robot, so stopping a few mm below it never reached the item. No
        contact, or a contact lower than PRESS_MIN_CONTACT_MM above the floor (the floor, not the item), means nothing
        is dragged, 3) drag in SLIDE_STROKE_MM strokes at the contact height itself (easing off 1.5 mm first left the
        fingertips floating above the item, so nothing moved), stopping on a sideways jam or harder pressing,
        4) straight up. Raises on any failed stage.
        """
        import numpy as np
        import lab_drawer_space as space
        from lab_push_force import ForceMonitor, PushForceExceeded, SlideRecovered

        a, b, c = space.floor_plane(floor)
        sx, sy = slide.start_xy
        floor_z = a * sx + b * sy + c + floor_offset
        bottom = floor_z + PRESS_FLOOR_GUARD_MM
        if bottom >= top_z:
            raise RuntimeError(f"{slide.label}: 물품이 너무 낮아 위에서 누를 수 없습니다.")
        above = [sx, sy, top_z + 20., *angles]
        lowest = [sx, sy, bottom, *angles]
        ex, ey = slide.end_xy
        if not all(self.pose_reachable(p) for p in (above, lowest, [ex, ey, bottom, *angles])):
            raise RuntimeError(f"{slide.label}: 누르기·끌기 자세에 도달할 수 없습니다.")
        print(f"[누르고 끌기] {slide.label}: 윗면 Z {top_z:.1f} mm 를 위에서 눌러 {slide.direction} 방향으로 "
              f"{slide.distance_mm:.0f} mm 끕니다(접촉 {PRESS_FORCE_N:g} N, 닿을 때까지 최저 Z {bottom:.1f} mm = 바닥 + "
              f"{PRESS_FLOOR_GUARD_MM:g} mm).", flush=True)
        if self.soft_grip:
            self.robot.gripper(str(RG2_IDLE_OPENING))
            self.set_grip_force(PUSH_GRIP_FORCE_N)
        self.robot.gripper("c")
        time.sleep(1.)
        current, _ = self.robot.tcp()
        if not self.in_drawer_zone(floor, current):
            self.joint("서랍 Safe Point", SAFE)
            current, _ = self.robot.tcp()
        self.robot.move_camera_view(current, above)
        try:
            press = ForceMonitor(PRESS_FORCE_N / 0.7)  # vertical limit = PRESS_FORCE_N
            self.calibrate_force(press)
            try:
                self.guarded_line(lowest, speed=PRESS_SPEED_MM_S, monitor=press)
            except PushForceExceeded:
                if press.peak_z <= press.limit_z or press.peak_xy > press.limit_xy:
                    raise
            else:
                raise RuntimeError(f"누르기 목표까지 물품 윗면 접촉을 확인하지 못했습니다(수직 {press.peak_z:.1f} N).")
            contact, _ = self.robot.tcp()
            if not bottom - 2. <= contact[2] <= top_z + 2.:
                raise RuntimeError(f"물품 윗면 높이 범위 밖에서 접촉했습니다(Z {contact[2]:.1f} mm).")
            if contact[2] < floor_z + PRESS_MIN_CONTACT_MM:
                raise RuntimeError(f"바닥 바로 위(Z {contact[2]:.1f} mm, 바닥 {floor_z:.1f} mm)에서 닿았습니다. "
                                   "물품이 아니라 바닥일 수 있어 끌지 않습니다.")
            # Drag right where it touched, without lifting: easing off 1.5 mm left the fingertips floating above the
            # item on the real robot and nothing was dragged.
            drag_z = contact[2]
            print(f"[누르고 끌기] 윗면에 닿았습니다(Z {contact[2]:.1f} mm, 수직 {press.peak_z:.1f} N). "
                  "들어 올리지 않고 그 높이로 끕니다.", flush=True)
            drag = ForceMonitor(PUSH_FORCE_LIMIT_N, down_ratio=SLIDE_EXTRA_DOWN_N / PUSH_FORCE_LIMIT_N)
            self.calibrate_force(drag)  # baseline includes the press: only extra resistance counts
            start = np.asarray(contact[:2])
            end = np.array(slide.end_xy) + (start - np.array(slide.start_xy))
            steps = max(1, int(math.ceil(slide.distance_mm / SLIDE_STROKE_MM)))
            for index in range(1, steps + 1):
                xy = start + (end - start) * index / steps
                self.guarded_line([*xy.tolist(), drag_z, *angles], speed=SLIDE_SPEED_MM_S, monitor=drag)
            current, _ = self.robot.tcp()
            self.line([*current[:2], max(current[2], top_z) + 30., *current[3:]], speed=30.)
            self.robot.gripper(str(RG2_IDLE_OPENING))
        except Exception as error:
            try:
                self.recover_press_slide(floor, slide, top_z, bottom, angles)
            except Exception as recovery_error:
                raise RuntimeError(f"{error} · 서랍 자동 닫기 보류: {recovery_error}") from recovery_error
            raise SlideRecovered(str(error)) from error

    def recover_press_slide(self, floor, slide, top_z, bottom, angles):
        # Leave the drawer vertically before moving to its handle.
        import numpy as np
        from track_card import angular_error

        self.robot.require_standby()
        current, _ = self.robot.tcp()
        start = np.asarray(slide.start_xy, dtype=float)
        travel = np.asarray(slide.end_xy, dtype=float) - start
        fraction = np.clip((np.asarray(current[:2]) - start) @ travel / (travel @ travel), 0., 1.)
        nearest = start + fraction * travel
        if (math.dist(current[:2], nearest) > 3. or current[2] < bottom - 2.
                or angular_error(current, [*current[:3], *angles]) > 1.):
            raise RuntimeError("끌기 경로 안에서 정지한 자세를 확인할 수 없습니다.")
        clear_z = max(current[2], top_z + 80., floor["observe_tcp"][2])
        if clear_z > current[2]:
            self.line([*current[:2], clear_z, *current[3:]], speed=PRESS_LIFT_SPEED_MM_S)
        self.joint("서랍 Safe Point", SAFE)
        self.robot.gripper(str(RG2_IDLE_OPENING))
        time.sleep(1.)
        self.robot.require_standby()
        print("[누르고 끌기 복구] 안전 자세에서 그리퍼를 기본 폭으로 열었습니다.", flush=True)

    def card_to_tray(self, slot_xy, rotation_deg, tray_z, *, via_tray_scan=True):
        """Lower the hanging card (gripped by its top edge) onto the tray and let it go; the card tips over flat.

        Called right after grab_card (the card hangs below the fingertips along the tool Z). The tool is turned straight
        down keeping its closing direction; the descent is watched and stops when the card's lower edge touches.
        """
        import numpy as np
        from scipy.spatial.transform import Rotation
        from lab_push_force import ForceMonitor, PushForceExceeded
        from lab_card_geometry import CARD_LONG_MM
        from track_card_v3 import BITE_MM

        current, _ = self.robot.tcp()
        x_axis = Rotation.from_euler("ZYZ", current[3:], degrees=True).apply([1., 0., 0.])
        closing = math.degrees(math.atan2(x_axis[1], x_axis[0])) + rotation_deg
        angles = [math.remainder(closing - 180., 360.), 180., 0.]
        hang = CARD_LONG_MM - BITE_MM - self.card_reach_mm  # card below the fingertips
        contact_z = tray_z + hang
        hover = [*slot_xy, contact_z + CARD_TRAY_CLEAR_MM, *angles]
        lowest = [*slot_xy, contact_z - 8., *angles]
        if not all(self.pose_reachable(p) for p in (hover, lowest)):
            raise RuntimeError("트레이 위 카드 놓기 자세에 도달할 수 없습니다.")
        print(f"[카드] 트레이 ({slot_xy[0]:.0f}, {slot_xy[1]:.0f}) 에 내려놓습니다(카드 아래 끝 = 손끝 아래 {hang:.0f} mm).", flush=True)
        if via_tray_scan:
            self.taught("tray_scan")
        self.robot.move_camera_view(self.robot.tcp()[0], hover)
        monitor = ForceMonitor(PLACE_CONTACT_FORCE_N / 0.7)
        try:
            self.calibrate_force(monitor)
            self.guarded_line(lowest, speed=PLACE_FINAL_SPEED_MM_S, monitor=monitor)
        except PushForceExceeded:
            print(f"[카드] 트레이에 닿아 놓습니다(수직 {monitor.peak_z:.1f} N).", flush=True)
        except (ValueError, RuntimeError) as error:
            print(f"[카드] 외력을 읽지 못해({error}) 예상 접촉 높이까지만 내려갑니다.", flush=True)
            self.line([*slot_xy, contact_z + 2., *angles], speed=PLACE_FINAL_SPEED_MM_S)
        time.sleep(PLACE_SETTLE_SECONDS)
        self.robot.gripper(str(CARD_RELEASE_OPENING))
        time.sleep(CARD_RELEASE_SETTLE_SECONDS)
        current, _ = self.robot.tcp()
        self.line([*current[:2], current[2] + CARD_TRAY_CLEAR_MM, *current[3:]], speed=30.)
        self.robot.gripper(str(RG2_IDLE_OPENING))
        return angles

    def report_push_result(self, space, occupancy):
        """After a push: how far the item really moved, compared with the plan, and how far it still is from the wall."""
        import numpy as np

        pending, self.pending_push = self.pending_push, None
        if pending is None:
            return
        push, before, label = pending
        direction = np.asarray(push.direction, dtype=float)
        expected = before + direction * push.distance_mm
        same = [o for o in occupancy.objects if o.label == label]
        if not same:
            print(f"[밀기 확인] {label}를 다시 찾지 못했습니다.", flush=True)
            return
        middle = lambda o: o.polygon.mean(axis=0) if o.center is None else np.asarray(o.center, dtype=float)
        obj = min(same, key=lambda o: float(np.linalg.norm(middle(o) - expected)))
        shift = middle(obj) - before
        along, side = float(shift @ direction), float(shift @ np.array([-direction[1], direction[0]]))
        gap = space.wall_gap_mm(occupancy, obj.polygon, direction)
        print(f"[밀기 확인] {label}: 계획 {push.distance_mm:.0f} mm → 실제 {along:.0f} mm(옆 {side:+.0f} mm). "
              f"벽 쪽으로 아직 {gap:.0f} mm 남음(계획 여유 {space.WALL_MARGIN_MM:g} mm).", flush=True)

    def store_items_planned(self, detections, level_order, floors, vision, calibration, correction, record):
        """Plan every placement from the taught drawer floor BEFORE lifting anything.

        Per level (preferred first): open, look from the taught observation pose, plan outline +
        wall/neighbour clearance + RG2 finger release space for the remaining items, place only
        what fits, close. Items that fit on no level are never picked.
        Reserve short-side retrieval space and keep every item's long axis parallel to BASE X.
        Advance to the next drawer instead of packing an item against a wall to make room.
        """
        import numpy as np
        from scipy.spatial.transform import Rotation
        import lab_drawer_space as space

        picks, saw_something = self.prepare_picks(detections, correction)
        if not picks:
            if saw_something:
                print("[트레이] 관측 결과가 트레이 영역 밖에 있어 제외했습니다.", flush=True)
            announce("테이블의 시험 영역에서 보관할 물품이 확인되지 않았어요.")
            return
        self.last_failures = ()
        remaining, rejected, failed_moves = list(picks), {}, []
        for level in level_order:
            if not remaining:
                break
            floor = floors[level]
            plane = space.floor_plane(floor)
            print(f"[서랍 계획] {level}층을 열어 안쪽을 관측합니다. 대상 {[p['label'] for p in remaining]}", flush=True)
            self.drawer(level, True)
            drawer_closed = False
            placed_here, failed_here, pushes_here, todo = [], [], 0, list(remaining)
            try:
                while todo:
                    self.joint(f"{level}층 서랍 관측 자세", floor["observe_joints"])
                    time.sleep(DRAWER_OBSERVE_SETTLE_SECONDS)
                    observation = vision.observe_drawer(self.robot, calibration, floor)
                    # 서랍에는 학습된 물품만 들어간다: 깊이가 없는 곳(반사)은 빈 곳, 막힘은 측정된 높이와 탐지 윤곽뿐
                    occupancy = space.build_occupancy(floor, observation, unknown_blocks=False)
                    occupancy.push_directions = PUSH_SIDE_DIRECTIONS
                    if not self.wall_push:
                        occupancy.item_clearance_mm = 20.
                        for existing in occupancy.objects:
                            space.reserve_retrieval(occupancy, existing.polygon)
                    print(f"[서랍 계획] {level}층: {occupancy.detail}", flush=True)
                    self.save_occupancy_image(level, floor, occupancy)
                    self.save_observation(level, observation)
                    for obj in occupancy.objects:
                        if obj.mask_polygon is not None:
                            shift = obj.polygon.mean(axis=0) - obj.mask_polygon.mean(axis=0)
                            print(f"[서랍 계획] {obj.label} 윤곽을 깊이 기준으로 보정: 중심 {shift[0]:+.1f}, {shift[1]:+.1f} mm, "
                                  f"가로·세로 {np.ptp(obj.mask_polygon, axis=0)[0]:.0f}×{np.ptp(obj.mask_polygon, axis=0)[1]:.0f} → "
                                  f"{np.ptp(obj.polygon, axis=0)[0]:.0f}×{np.ptp(obj.polygon, axis=0)[1]:.0f} mm", flush=True)
                    self.report_push_result(space, occupancy)
                    current_picks = list(todo)
                    if not occupancy.trusted:
                        for pick in current_picks:
                            rejected[pick["label"]] = f"{level}층: 서랍 안쪽 깊이를 충분히 관측하지 못해(가림·반사) 빈 자리를 확인할 수 없습니다."
                            print(f"[서랍 계획] {pick['label']} {level}층 불가: {rejected[pick['label']]}", flush=True)
                        break

                    extra_down = DRAWER_PLACE_EXTRA_DOWN_MM if self.place_gap_mm < 0. else 0.  # only with the force watch

                    def place_pose(index, placement, *, above=False):
                        pick = current_picks[index]
                        x, y = placement.xy
                        z = plane[0] * x + plane[1] * y + plane[2] + pick["hold_offset"] + self.place_gap_mm
                        angle = math.remainder(pick["angles"][0] + placement.rotation_deg, 360.)
                        return [x, y, z + (PLACE_ABOVE_MM if above else -extra_down), angle, 180., 0.]

                    if not self.wall_push:
                        scan_joints = np.asarray(self.teaching["tray_scan"]["joints"], dtype=float)
                        safe_joints = np.asarray(SAFE, dtype=float)
                        _, solution = self.robot.tcp()

                    def placement_wrist_travel(index, placement):
                        above = place_pose(index, placement, above=True)
                        target = place_pose(index, placement)
                        if not all(self.pose_reachable(pose) for pose in (above, target)):
                            return None
                        try:
                            approach = self.robot.camera_target_joints(above, safe_joints, solution)
                            release = self.robot.camera_target_joints(target, approach, solution)
                        except (RuntimeError, ValueError):
                            return None
                        return abs(release[5] - approach[5]) + abs(approach[5] - scan_joints[5])

                    shapes = []
                    for pick in current_picks:
                        item = pick["item"]
                        outline = np.asarray(item.footprint, dtype=float)
                        x_axis = Rotation.from_euler("ZYZ", pick["angles"], degrees=True).apply([1., 0., 0.])
                        closing = math.degrees(math.atan2(x_axis[1], x_axis[0]))
                        alignment = space.long_axis_to_x(outline)
                        rotations = None if self.wall_push else (alignment, alignment + 180.)
                        shapes.append(space.ItemShape(pick["label"], outline, pick["opening"] / 10., closing,
                                                      item.width_mm, rotations))

                    def reachable(index, placement):
                        return all(self.pose_reachable(place_pose(index, placement, above=above)) for above in (False, True))

                    if self.wall_push and pushes_here < MAX_PUSHES_PER_LEVEL:
                        steps, failed = space.plan_items_with_push(
                            occupancy, shapes, pushable_labels=self.pushable_labels, accept=reachable,
                            accept_push=lambda push: self.push_reachable(floor, push))
                    else:
                        if self.wall_push:
                            placed_plan, failed = space.plan_items(occupancy, shapes, accept=reachable)
                        else:
                            placed_plan, failed = space.plan_items(occupancy, shapes, rotation_cost=placement_wrist_travel)
                        steps = [("place", index, placement) for index, placement in placed_plan.items()]
                    if any(step[0] == "place" for step in steps):
                        self.save_occupancy_image(level, floor, occupancy, tag="plan")
                    for index, reason in failed.items():
                        rejected[current_picks[index]["label"]] = f"{level}층: {reason}"
                        print(f"[서랍 계획] {current_picks[index]['label']} {level}층 불가: {reason}", flush=True)
                        print(f"[서랍 계획]   필요한 공간 — {space.describe_shape(shapes[index])}", flush=True)
                    for step in steps:
                        if step[0] == "push":
                            print(f"[서랍 계획] {step[1].label}를 {step[1].distance_mm:.0f} mm 벽 쪽으로 밀어 자리를 만듭니다.", flush=True)
                            continue
                        _, index, placement = step
                        print(f"[서랍 계획] {current_picks[index]['label']} → {level}층 "
                              f"({placement.xy[0]:.0f}, {placement.xy[1]:.0f}) mm, "
                              f"회전 {placement.rotation_deg:+.0f}°, 여유 {placement.clearance_mm:.0f} mm", flush=True)
                    if steps:
                        operator(f"{level}층에 {len(steps)}개를 놓습니다. 이동 경로를 확인했습니다.")
                    pushed = False
                    for step in steps:
                        if step[0] == "push":
                            push = step[1]
                            moved = occupancy.objects[push.object_index]
                            center = moved.polygon.mean(axis=0) if moved.center is None else np.asarray(moved.center, dtype=float)
                            self.pending_push = (push, center, moved.label)
                            if self.execute_push(floor, push) is False:
                                print("[서랍 계획] 외력을 읽을 수 없어 벽 밀기를 끄고 다시 계획합니다.", flush=True)
                                self.wall_push = False
                            pushes_here += 1
                            pushed = True
                            break
                        _, index, placement = step
                        pick = current_picks[index]
                        slot_above, slot_place = place_pose(index, placement, above=True), place_pose(index, placement)
                        try:
                            self.taught("tray_scan")
                            current, _ = self.robot.tcp()
                            self.robot.move_camera_view(current, pick["above"])
                            self.open_for_item(pick["opening"], pick["label"])
                            time.sleep(1.)
                            self.line(pick["pick"], speed=25.)
                            self.grip_item(pick["label"])
                            operator(f"{pick['label']} 물품이 그리퍼에 정상적으로 잡혔습니다.")
                            self.line(pick["above"])
                            self.joint("서랍 Safe Point", SAFE)
                            current, _ = self.robot.tcp()
                            self.robot.move_camera_view(current, slot_above)
                            # 살포시 놓기: 접근은 보통 속도로 놓을 높이 위 PLACE_HOVER_MM 까지, 마지막은 천천히 내려 바닥 위 PLACE_GAP_MM 에서 놓는다.
                            # the fast approach still ends PLACE_HOVER_MM above the camera floor mark: the extra drop is all slow and force-watched
                            hover = [*slot_place[:2], slot_place[2] + extra_down + PLACE_HOVER_MM, *slot_place[3:]]
                            print(f"[놓기] {pick['label']}: 물품 바닥 = 카메라 서랍 바닥 위 {self.place_gap_mm - extra_down:g} mm 목표"
                                  f"(바닥이 높게 읽혀 {extra_down:g} mm 더 내려가며 외력 {PLACE_CONTACT_FORCE_N:g} N 에서 멈춤), "
                                  f"손끝 Z {slot_place[2]:.1f} mm, 그 위 {extra_down + PLACE_HOVER_MM:g} mm 까지 보통 속도 후 "
                                  f"{PLACE_FINAL_SPEED_MM_S:g} mm/s 로 하강.", flush=True)
                            self.line(hover, speed=35.)
                            self.lower_to_place(slot_place, extra_down)
                            time.sleep(PLACE_SETTLE_SECONDS)
                            # 계획은 이 벌림 폭의 손가락 스윕 기준이다. 전체 개방("o")은 이웃·벽에 닿을 수 있어 쓰지 않는다.
                            self.robot.gripper(str(pick["opening"]))
                            time.sleep(PLACE_SETTLE_SECONDS)
                            self.line(slot_above)
                            self.robot.gripper(str(RG2_IDLE_OPENING))
                            placed_here.append(pick)
                        except Exception as error:  # noqa: BLE001
                            print(f"[보관 실패] {pick['label']}: {error}", flush=True)
                            failed_here.append(pick)
                            failed_moves.append(pick["label"])
                            try:
                                self.retreat_to_safe(floor)
                            except Exception as rec_error:  # noqa: BLE001
                                print(f"[보관 복구 실패] {pick['label']}: {rec_error}", flush=True)
                    todo = [pick for pick in current_picks if not any(pick is done for done in (*placed_here, *failed_here))]
                    if not pushed:
                        break
                leftover = [pick for pick in remaining if not any(pick is done for done in (*placed_here, *failed_here))]
                if leftover and level != level_order[-1]:  # the next level's drawer opens right after this one closes
                    self.drawer(level, False, chain_next=True)
                else:
                    self.drawer(level, False)
                drawer_closed = True
            finally:
                for pick in placed_here:
                    record(pick["label"], "BELONGING", f"drawer:main:level:{level}")
                if not drawer_closed:
                    try:
                        self.retreat_to_safe(floor)
                    except Exception:  # noqa: BLE001
                        pass
                    try:
                        self.drawer(level, False)
                    except Exception as close_err:  # noqa: BLE001
                        print(f"[서랍 복구 실패] {level}층 닫기 실패: {close_err}", flush=True)
            remaining = leftover
        unplaced = [*failed_moves, *(pick["label"] for pick in remaining)]
        self.last_failures = tuple(unplaced)
        if remaining:
            labels = [pick["label"] for pick in remaining]
            print(f"[서랍 계획] 두 층 모두 적합한 자리를 찾지 못해 집지 않은 물품: {labels}", flush=True)
            for label in labels:
                print(f"  - {label}: {rejected.get(label, '확인 불가')}", flush=True)
            announce("서랍에 둘 자리가 없는 물품은 집지 않았어요.")
        return unplaced

def open_storage(path, user_id, display_name):
    from lockerbot_storage import Storage

    storage = Storage(path)
    storage.initialize()
    try:
        storage.register_user(user_id, display_name)
    except sqlite3.IntegrityError:
        pass
    return storage


def record_store(storage, user_id, label, kind, location):
    """STORE result for one of this user's items. A belonging's item_id is per user (jihwan_car_key): every member can
    own a car key; its name stays the vision class (car_key). A card's class is already per user (soeun_card)."""
    item_id = label if kind == "ACCESS_CARD" else f"{user_id}_{label}"
    rows = {row["item_id"]: row for row in storage.list_items(user_id)}
    if item_id not in rows:
        storage.register_item(item_id, user_id, label, kind)
        rows = {row["item_id"]: row for row in storage.list_items(user_id)}
    storage.record_item_result(user_id, item_id, "STORE", outcome="SUCCESS",
                               target_location=location, event_id=str(uuid4()),
                               occurred_at=datetime.now(timezone.utc),
                               expected_updated_at=rows[item_id]["updated_at"])


def inspect_drawer(panel, motion, args, restore_waiting, level, action, item_id=None):
    from track_card_v4 import stop_if_needed

    try:
        if level == "unknown":
            if action == "inspect":
                from scripts.lab_hand_teleop import InspectCameraConfig
                from scripts.lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path
                from scripts.lab_unknown_inspect import UnknownInspectController

                calibration = getattr(motion, "card_calibration", None)
                if calibration is None:
                    configure_imports()
                    from track_card import load_calibration

                    calibration = load_calibration(args.calibration)
                cfg = InspectCameraConfig.load(
                    getattr(args, "inspect_config", None),
                    device_override=getattr(args, "inspect_camera", None),
                    hand_camera_override=getattr(args, "hand_camera", None),
                )
                store = UnknownBinStore(unknown_bin_store_path(getattr(args, "db", None)))
                controller = UnknownInspectController(
                    motion.robot, calibration, cfg, store, panel, restore_waiting=restore_waiting,
                )
                controller.run(item_id)
                return
            if action == "open":
                from scripts.lab_unknown_scan import compute_unknown_bin_camera_view

                calibration = getattr(motion, "card_calibration", None)
                if calibration is None:
                    configure_imports()
                    from track_card import load_calibration

                    calibration = load_calibration(args.calibration)
                _, goal_joints = compute_unknown_bin_camera_view(motion.robot, calibration)
                motion.joint("미인증 물체 보관함 상공 카메라 관측 자세", goal_joints)
                panel.update(drawer="viewing")
            else:
                restore_waiting()
                panel.update(drawer="idle", level=None)
            return
        if action == "open":
            view = drawer_view_pose(load_teaching(args.teaching), level)
            motion.drawer(level, True)
            motion.joint(f"{level}층 서랍 관측 자세", view["joints"])
            panel.update(drawer="viewing")
        else:
            motion.drawer(level, False)
            restore_waiting()
            panel.update(drawer="idle", level=None)
    except Exception as error:
        print(f"[서랍 점검] {error}", file=sys.stderr, flush=True)
        panel.update(drawer="fault")
        try:
            stop_if_needed(motion.robot)
        finally:
            raise


def _restore_cycle_to_waiting(robot, motion, poses, floors, dialog, panel, *, speech=None):
    """Ensure any open drawer is closed and return the arm to poses['waiting'] for the next wake-word cycle."""
    from lab_stage_observation.entry import recovery_blocked
    if recovery_blocked(motion):
        return getattr(motion, "tray_result", None)
    from track_card_v4 import stop_if_needed
    from track_card_v5 import prepare_handover

    try:
        stop_if_needed(robot)
    except Exception:  # noqa: BLE001
        pass
    try:
        motion.recover_open_drawer(floors)
    except Exception as error:  # noqa: BLE001
        print(f"[사이클 복구] 서랍 원복 오류: {error}", flush=True)

    def go_waiting():
        prepare_handover(robot, poses, opening=str(RG2_IDLE_OPENING))
        robot.require_path_start(poses["waiting"])

    try:
        if speech:
            dialog.say_during(speech, go_waiting)
        else:
            go_waiting()
    except Exception as error:  # noqa: BLE001
        print(f"[사이클 복구] 대기 자세 복귀 재시도: {error}", flush=True)
        if speech:
            try:
                dialog.say(speech)
            except Exception:  # noqa: BLE001
                pass
        try:
            go_waiting()
        except Exception as final_err:  # noqa: BLE001
            print(f"[사이클 복구] 대기 자세 이동 실패: {final_err}", flush=True)
    if panel:
        panel.update(phase="done", step=None, active_level=None, return_after=5)


def run_session(args, robot, vision, dialog, poses, motion, teaching, calibration, holder, floors, panel, tell):
    from lockerbot_return_selection.entry import EntryRequest, validate_entry
    from lockerbot_return_selection.selection import AuthenticatedSession
    from lab_departure import ITEM_NAMES, resolve_item_request, run_departure, with_object_particle
    import lab_card_holder
    import lab_dialog
    import lab_world

    from lab_stage_observation.entry import recovery_blocked
    if recovery_blocked(motion):
        return getattr(motion, "tray_result", None)
    motion.last_failures = ()
    if panel:
        from track_card_v5 import prepare_handover

        def restore_waiting():
            prepare_handover(robot, poses, opening=str(RG2_IDLE_OPENING))
            robot.require_path_start(poses["waiting"])

        def inspect(*command):
            inspect_drawer(panel, motion, args, restore_waiting, *command)

        user = wait_for_registered_face(robot, vision, dialog, poses, args, inspect)
    else:
        user = wait_for_registered_face(robot, vision, dialog, poses, args)
    display = lab_dialog.display_name(user)
    badge_class = f"{user}_card"
    vision.accept_any_card_as(badge_class if args.accept_any_card else None)
    dialog.say(f"안녕하세요, {display}님. 만나서 반가워요. 오늘은 어떤 일로 오셨나요?")
    intent = dialog.ask_task(
        display,
        resolve_arrival=lambda: lab_world.arrival_task(user, args.db),
        world_context=lab_world.world_context(user, args.db),
        answer_query=lambda qt, qi: lab_world.answer_query(user, args.db, qt, qi),
    )
    if intent is None:
        _restore_cycle_to_waiting(robot, motion, poses, floors, dialog, panel,
                                  speech="용건을 확인하지 못했어요. 처음 자세로 돌아가 기다릴게요. 다시 불러 주세요.")
        return
    if intent in ITEM_REQUEST_INTENTS:  # '립밤 줘', '입술이 건조해': 출입 상태 변경 없이 물품만 반환(RETRIEVE_ITEMS)
        storage = open_storage(args.db, user, display)
        intent = resolve_item_request(intent, storage, user, display, dialog)
        if intent is None:
            _restore_cycle_to_waiting(robot, motion, poses, floors, dialog, panel,
                                      speech="처음 자세로 돌아가 기다릴게요. 다시 불러 주세요.")
            return
    if intent in ("GO_OUT", "CHECK_OUT", "RETRIEVE_ITEMS"):
        if floors is None:  # 반환은 서랍 바닥 교시로 물품 위치를 다시 잡아야 한다
            import lab_drawer_space as space

            floors = space.load_space(args.space_file)
        if panel:
            # panel.update(task=intent)
            # 용건 확인(intent) 단계로 남아 있으면 태블릿이 작업 화면 대신 카메라만 보여 준다
            panel.update(task=intent, phase="working", step=None)
        session = AuthenticatedSession(str(uuid4()), user, datetime.now(timezone.utc) + timedelta(minutes=10), True)
        storage = open_storage(args.db, user, display)
        run_departure(storage, session, intent, dialog, motion, vision, calibration, floors,
                      correction=args.contact_z, holder=holder)
        closing_speech = (
            "처음 자세로 돌아가 기다릴게요. 다시 불러 주세요."
            if getattr(motion, "last_failures", ())
            else (
                f"{display}님, 다녀오세요." if intent == "GO_OUT"
                else f"{display}님, 오늘도 수고하셨어요." if intent == "CHECK_OUT"
                else f"{display}님, 물품 반환을 마쳤어요."
            )
        )
        _restore_cycle_to_waiting(robot, motion, poses, floors, dialog, panel, speech=closing_speech)
        return
    if intent in UNSUPPORTED_TASK_TEXT:
        _restore_cycle_to_waiting(
            robot, motion, poses, floors, dialog, panel,
            speech=f"{UNSUPPORTED_TASK_TEXT[intent]} 업무는 아직 이 시연에 연결되지 않았어요. 출근하실 때 다시 불러 주세요.",
        )
        print(f"[연결 대기] {intent}: 외출·퇴근 담당 로직이 이 지점에 연결됩니다(lab_entry.run).", flush=True)
        if panel:
            panel.update(phase="unsupported", step=None)
        return
    task = "CHECK_IN" if intent == "CHECK_IN" else "RETURN"
    if panel:
        panel.update(task=task)
    now = datetime.now(timezone.utc)
    session = AuthenticatedSession(str(uuid4()), user, now + timedelta(minutes=10), True)
    storage = open_storage(args.db, user, display)
    session_failures = []
    if task == "CHECK_IN":
        if holder is None:
            require_vertical_teaching(teaching, CARD_POINTS)
        else:
            try:
                holder.slot(user)
            except lab_card_holder.CardHolderError as error:
                print(f"[출입증 슬롯 오류] {error}", flush=True)
                _restore_cycle_to_waiting(robot, motion, poses, floors, dialog, panel,
                                          speech=f"{display}님의 카드 꽂이 자세가 등록되지 않아 출입증을 가져오지 못했어요.")
                return
            motion.card_user = user
        if panel:
            panel.update(phase="card")
        dialog.say(f"출근을 도와드릴게요. {display}님의 출입증을 카메라에 보여 주세요.")
        try:
            label = vision.get_badge()
        except Exception as error:  # noqa: BLE001
            print(f"[카드 인식 실패] {error}", flush=True)
            _restore_cycle_to_waiting(robot, motion, poses, floors, dialog, panel,
                                      speech="출입증을 확인하지 못했어요. 처음 자세로 돌아가 기다릴게요. 다시 불러 주세요.")
            return
        print(f"[카드 인식] {label}" + (" (교육장 테스트: 아무 카드나 수락)" if args.accept_any_card else ""), flush=True)
        if lab_dialog.card_owner(label) != user:
            _restore_cycle_to_waiting(
                robot, motion, poses, floors, dialog, panel,
                speech=f"이 출입증은 {lab_dialog.display_name(lab_dialog.card_owner(label))}님 것 같아요. "
                       f"{display}님의 출입증으로 다시 불러 주세요.",
            )
            return
        if panel:
            panel.update(phase="consent")
        approved = dialog.ask_yes_no(
            f"{display}님 출입증이 확인됐어요. 출입증과 맡기실 물품을 제가 보관해도 괜찮을까요?", display) is True
        if not approved:
            _restore_cycle_to_waiting(robot, motion, poses, floors, dialog, panel,
                                      speech="알겠어요. 보관 없이 처음 자세로 돌아갈게요.")
            return
        request = EntryRequest(session.session_id, str(uuid4()), task,
                               badge_item_id=badge_class, badge_owner_id=user, capture_approved=approved)
        validate_entry(request, session, now, {}, "tray:1")
        try:
            if panel:
                panel.update(phase="card_pose")
            motion.robot.move_camera_view(poses["greeting"], poses["card_view"])
            tell("카드를 로봇 방향으로 기울여 고정하고 손을 빼 주세요.")
            # v5와 같이 YES 없이 짧은 카운트다운 뒤 새 깊이 영상으로 바로 집는다.
            vision.show_card_preview(CARD_PRESENT_SECONDS, "Tilt the card toward the robot")
            table_z = min(teaching[name]["tcp"][2] for name in ("tray_corner_a", "tray_corner_b"))

            def reacquire_card():
                return vision.card_target(robot, calibration, label,
                                          min_edge_z_mm=table_z + CARD_MIN_HEIGHT_ABOVE_TABLE_MM)

            motion.card_label = label
            target = reacquire_card()
            motion.say = tell
            motion.reacquire_card = reacquire_card
            current, _ = robot.tcp()
            if panel:
                panel.update(phase="working", step="badge")
            motion.store_badge(robot, current, target, args.contact_z)
            record_store(storage, user, badge_class, "ACCESS_CARD",
                         f"badge-slot:{user}" if holder is not None else "cabinet-top:temporary")
        except Exception as error:  # noqa: BLE001
            print(f"[출입증 보관 실패] {error}", flush=True)
            session_failures.append("출입증")
            try:
                motion.retreat_to_safe()
            except Exception:  # noqa: BLE001
                pass
    else:
        validate_entry(EntryRequest(session.session_id, str(uuid4()), task),
                       session, now, {}, "tray:1")
    surface = "테이블 중앙" if args.model_layout else "트레이"
    if panel:
        panel.update(phase="working", step="scan")
    tell(f"맡길 물품이 있다면 {surface}에 놓아 주세요.")
    operator(f"{surface}에 물품을 배치했고 작업 공간에서 손을 뺐습니다.")
    try:
        save = lambda item_label, kind, location: record_store(storage, user, item_label, kind, location)
        if getattr(args, "active_stage_observation", False):
            from lab_stage_observation.entry import run_storage
            tray_result = run_storage(args, motion=motion, vision=vision, calibration=calibration,
                                      teaching=teaching, floors=floors, record=save, dialog=dialog)
            item_failures = tray_result.item_failures()
        else:
            motion.taught("tray_scan")
            detections = scan_with_retries(vision, robot, calibration, max_z_mm=tray_ceiling(teaching))
            print(f"[{surface} 스캔 · BASE mm] {detections}", flush=True)
            if panel and detections:
                panel.update(step="store")
            if args.drawer_plan:
                import lab_drawer_space as space

                level_order = (args.level, *(lv for lv in space.LEVELS if lv != args.level))
                item_failures = motion.store_items_planned(detections, level_order, floors, vision, calibration, args.contact_z, save) or []
            else:
                item_failures = motion.store_items(detections, args.level, args.contact_z, save) or []
        session_failures.extend(item_failures)
    except Exception as error:  # noqa: BLE001
        if recovery_blocked(motion):
            raise  # 능동 경로의 원예외를 보존하고 자동 서랍/복귀 동작을 추가하지 않는다.
        print(f"[물품 보관 실패] {error}", flush=True)
        session_failures.extend(getattr(motion, "last_failures", ()) or ["물품"])
        motion.recover_open_drawer(floors)

    if not recovery_blocked(motion) and not getattr(args, "no_unknown_scan", False) and getattr(vision, "_source", None) is not None:
        try:
            from scripts.lab_unknown_scan import run_integrated_unknown_storage

            run_integrated_unknown_storage(
                robot, vision, calibration, teaching,
                db_path=args.db, owner_id=user, owner_name=display, task=task,
                panel=panel, tell=tell,
            )
        except Exception as error:  # noqa: BLE001
            import traceback

            print(f"[미인증 물체 보관 실패] {error}", flush=True)
            traceback.print_exc()
            session_failures.append("미인증 물체")

    unique_failures = list(dict.fromkeys(session_failures))
    if "출입증" not in unique_failures:
        storage.record_attendance(user, task, event_id=str(uuid4()), occurred_at=datetime.now(timezone.utc))
    if recovery_blocked(motion):
        return getattr(motion, "tray_result", None)
    if unique_failures:
        failed_spoken = ", ".join(ITEM_NAMES.get(f, f) for f in unique_failures)
        _restore_cycle_to_waiting(
            robot, motion, poses, floors, dialog, panel,
            speech=f"{with_object_particle(failed_spoken)} 보관하지 못했어요. 처음 자세로 돌아가 기다릴게요.",
        )
        return tray_result if getattr(args, "active_stage_observation", False) else None
    _restore_cycle_to_waiting(
        robot, motion, poses, floors, dialog, panel,
        speech=f"{display}님, 모두 마쳤어요. 오늘도 좋은 하루 보내세요!",
    )
    return tray_result if getattr(args, "active_stage_observation", False) else None


def run(args):
    from lab_stage_observation.entry import prepare_entry, recovery_blocked, report_stopped
    prepare_entry(args)  # 카메라/로봇 생성과 준비 동작 이전의 명시 설정 검사.
    from lab_entry_vision import LabVision
    from track_card import angular_error, load_calibration
    from track_card_v4 import stop_if_needed
    from track_card_v5 import HandoverRobot, load_views, prepare_handover

    teaching = load_teaching(args.teaching)
    poses = load_views(args.poses)
    calibration = load_calibration(args.calibration)
    import lab_card_holder

    holder = None
    if not args.card_drop_top:  # 교시 펜던트로 측정한 카드 꽂이 자세. 파일이 잘못됐으면 로봇이 움직이기 전에 멈춘다
        holder = lab_card_holder.load_card_holder(args.card_holder_file)
    floors = None
    if args.drawer_plan:  # 로봇이 움직이기 전에 클릭으로 교시한 서랍 바닥을 확인한다
        import lab_drawer_space as space

        floors = space.load_space(args.space_file)
    vision = LabVision(face_settings(args), args.card_weights, args.item_weights,
                       any_card_as="pending" if args.accept_any_card else None,
                       preview=not args.no_preview)
    panel = getattr(args, "web_panel", None)
    if panel:
        vision.start_tablet(panel)
    dialog = new_dialog(args) if panel else (DIALOG or new_dialog(args))
    tell = dialog.say if panel else announce
    robot = None
    try:
        robot = HandoverRobot(args.prefix)
        robot.require_standby()
        robot.select_grip_tcp()  # grip 이 아니면 grip 으로 지정하고 확인한다(드라이버를 새로 켜면 풀린다)
        current, _ = robot.tcp()
        if angular_error(robot.flange(), current) > 2.:
            raise RuntimeError("활성 grip TCP의 회전축이 저장된 v5 조건과 다릅니다.")
        from lab_stage_observation.entry import live_preflight
        live_preflight(args, vision=vision, robot=robot, calibration=calibration, teaching=teaching)
        if args.card_view_dx or args.card_view_tilt:
            from lab_model_layout import shifted_card_view
            poses["card_view"] = shifted_card_view(poses["card_view"], current, robot.flange(), calibration,
                                                   dx_mm=args.card_view_dx, tilt_deg=args.card_view_tilt)
            print(f"[카드 관측 자세] +X {args.card_view_dx:g} mm, 수직 쪽 {args.card_view_tilt:g}° → "
                  f"{[round(v, 1) for v in poses['card_view']]}", flush=True)
        operator("시연 구역이 비어 있고 비상정지 담당자가 대기 중입니다. 확인 후 그리퍼를 열고 고개를 내린 대기 자세로 이동합니다.")
        # v5와 같은 시작 준비: RG2를 열고 저장한 대기 자세(고개 숙임)로 먼저 간다.
        # 이미 대기 자세면 이동하지 않는다. 모델 좌표는 이 자세의 관절 구성을 기준으로 계산한다.
        prepare_handover(robot, poses, opening=str(RG2_IDLE_OPENING))
        robot.require_path_start(poses["waiting"])
        if args.model_layout:
            teaching = model_teaching(robot, poses["card_view"], calibration, MODEL_ANCHOR_LEVEL,
                                      include_drawer_center=not args.drawer_plan, include_card_drop=holder is None)
            operator("표시된 모델 추정 좌표가 실제 고정 상판, 2층 서랍, 테이블과 맞고 이동 경로가 비어 있습니다.")
        if set(poses.get("joint_positions", ())) >= {"waiting", "greeting", "card_view"}:
            for name, joints in poses["joint_positions"].items():
                if name != "card_view" or not (args.card_view_dx or args.card_view_tilt):
                    robot.view_joints[tuple(poses[name])] = joints
        motion = LabMotion(robot, teaching, args.drawer_io)
        motion.web_panel = panel
        motion.card_reach_mm, motion.card_entry = args.card_reach_mm, args.card_entry
        motion.soft_grip = not args.no_soft_grip
        motion.wall_push = args.wall_push
        motion.card_holder, motion.visit_card_holder_view = holder, args.card_holder_view
        motion.card_follow = not args.no_card_follow
        motion.card_vision, motion.card_calibration = vision, calibration
        while True:
            try:
                session_result = run_session(args, robot, vision, dialog, poses, motion, teaching, calibration, holder, floors, panel, tell)
            except Exception as error:  # noqa: BLE001
                import traceback

                if recovery_blocked(motion):
                    raise
                print(f"[사이클 복구] 예외 발생 — 상태를 원복하고 호출어 대기로 돌아갑니다: {error}", file=sys.stderr, flush=True)
                traceback.print_exc()
                _restore_cycle_to_waiting(
                    robot, motion, poses, floors, dialog, panel,
                    speech="작업 중 문제가 생겨 상태를 정리하고 처음 자세로 돌아갈게요. 다시 불러 주세요.",
                )
            if recovery_blocked(motion):
                return report_stopped(motion, panel)  # 다음 사이클 준비 없이 상태/결과 전달.
            if getattr(args, "once", False):
                # 정상 복귀가 가능해도 부분 수납 결과를 CLI 성공(None)으로 바꾸지 않는다.
                return session_result if getattr(args, "active_stage_observation", False) else None
            time.sleep(5)
            if panel:
                panel.update(phase="starting", user=None, task=None, message="", speech="", step=None, active_level=None)
            prepare_handover(robot, poses, opening=str(RG2_IDLE_OPENING))
            robot.require_path_start(poses["waiting"])
    except BaseException:
        if robot is not None:
            try:
                stop_if_needed(robot)
            except RuntimeError as stop_error:
                print(f"[로봇 상태] {stop_error}", file=sys.stderr)
        if "motion" in locals() and recovery_blocked(motion):
            report_stopped(motion, panel)
        raise
    finally:
        try:
            vision.close()
        finally:
            if robot is not None:
                robot.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--layout-preview", action="store_true", help="가상 치수로 추정한 위치 출력. ROS 연결 없음")
    mode.add_argument("--observe", action="store_true", help="호출·얼굴·터미널 입력·카드 분류 확인")
    mode.add_argument("--teach", choices=(*TEACH_POINTS, *DRAWER_VIEW_POINTS))
    mode.add_argument("--teach-floor", action="store_true",
                      help="1층→2층 서랍을 열고 교시한 관측 자세에서 바닥 모서리 네 점을 영상 클릭으로 저장")
    mode.add_argument("--teach-unknown-bin", action="store_true",
                      help="직접교시로 서랍 테이블 위 미확인 물체 보관함(타공판) 네 모서리를 저장")
    mode.add_argument("--drawer-cycle", choices=("open", "close"),
                      help="--level 서랍을 기존 루틴으로 열기/닫기(관측 자세 교시 준비용)")
    mode.add_argument("--review-drawer-views", action="store_true",
                      help="1층→2층 순서로 기존 서랍 상공에서 RealSense로 보고 YES로 자세 저장, NO로 직접교시")
    mode.add_argument("--voice-worker", choices=("wake",), help=argparse.SUPPRESS)
    parser.add_argument("--once", action="store_true",
                        help="한 사이클만 실행하고 종료(기본은 대기 자세로 복귀해 다음 호출어를 계속 기다림)")
    parser.add_argument("--test-unknown-face", action="store_true",
                        help="교육장 시험 전용: 등록되지 않은 얼굴을 --test-user 로 처리(기본은 등록된 얼굴만 허용)")
    parser.add_argument("--test-user", default="jihwan", help="--test-unknown-face 일 때 사용할 사용자 ID")
    parser.add_argument("--ui", "-ui", action="store_true", help="실행 노트북에서 태블릿 웹 UI 제공(같은 Wi-Fi 태블릿 접속, HMI 포함)")
    parser.add_argument("--ui-host", default="0.0.0.0")
    parser.add_argument("--ui-port", type=int, default=8765)
    parser.add_argument("--ui-cert", type=Path)
    parser.add_argument("--ui-key", type=Path)
    parser.add_argument("--ui-mic", nargs="?", const="C270", default=None, metavar="DEVICE",
                        help="--ui 음성 입력. 기본은 실행 노트북에 꽂은 로지텍 C270. 다른 장치 이름·번호, 또는 tablet(태블릿 마이크)")
    parser.add_argument("--ui-mic-level", type=int, default=12, metavar="0-16",
                        help="C270 마이크 감도(ALSA Mic 단계). 손에 들고 말하는 시연 기준 12, -1이면 건드리지 않음")
    parser.add_argument("--ui-mic-gain", type=float, default=1., metavar="X",
                        help="--ui-mic 소리를 소프트웨어로 키우는 배수(기본 1, 장치 감도가 최대인데도 작을 때 2~3)")
    parser.add_argument("--mic", default=None, metavar="DEVICE",
                        help="UI 없이 실행할 때 마이크. 기본: 로지텍 C270이 꽂혀 있으면 C270, 없으면 기본 마이크. "
                             "장치 이름 일부·번호, 또는 default(기본 마이크)")
    parser.add_argument("--mic-gain", type=float, default=1., metavar="X",
                        help="--mic 소리를 소프트웨어로 키우는 배수(기본 1). 감도는 --ui-mic-level 과 같은 값을 씀")
    parser.add_argument("--ui-admin", action=argparse.BooleanOptionalAction, default=True,
                        help="실행 노트북의 /admin 에서 서랍 확인 버튼 허용(기본 켜짐, 끄려면 --no-ui-admin)")
    parser.add_argument("--no-voice", action="store_true", help="음성 안내(TTS) 끄기. 화면 출력만")
    parser.add_argument("--typed-input", action="store_true", help="마이크 대신 키보드로 대답 입력")
    parser.add_argument("--card-reach-mm", type=float, default=CARD_REACH_MM, metavar="MM",
                        help="카드 쪽으로 손끝을 더 깊이 넣는 거리. grip TCP z를 이만큼 줄인 것과 같음(기본 25)")
    parser.add_argument("--no-card-follow", action="store_true",
                        help="카드 따라가기(servol 연속 접근)를 끄고 예전처럼 관측 자세에서 MoveJ 로 바로 집으러 간다")
    parser.add_argument("--card-entry", choices=("movej", "movel"), default="movej",
                        help="카드 진입 방식: movej=저속 관절 이동(기본), movel=가변 속도 특이점 처리 + 직선")
    wall_push = parser.add_mutually_exclusive_group()
    wall_push.add_argument("--wall-push", action="store_true",
                           help="이전 수납 방식 사용. 공간이 부족하면 기존 물품을 벽 쪽으로 밀어 자리를 만듭니다.")
    wall_push.add_argument("--no-wall-push", dest="wall_push", action="store_false",
                           help="기본 수납 방식 사용. 공간이 부족하면 다음 층을 사용합니다.")
    parser.set_defaults(wall_push=False)
    parser.add_argument("--card-drop-top", action="store_true",
                        help="카드를 꽂이에 꽂지 않고 예전처럼 수납함 상판에 놓는다(card_drop_* 교시 또는 모델 좌표 사용)")
    parser.add_argument("--card-holder-file", type=Path, default=None,
                        help="교시 펜던트로 측정한 카드 꽂이 자세 YAML(기본 return_selection_dev/config/card_holder_poses.yaml)")
    parser.add_argument("--card-holder-view", action="store_true",
                        help="카드를 꽂은 뒤 카드 꽂이 관측 자세로 가서 4개 꽂이를 화면에 보여 준다")
    parser.add_argument("--no-soft-grip", action="store_true",
                        help="물품 파지력을 낮추지 않고 예전처럼 최대 힘으로 닫음")
    parser.add_argument("--no-preview", action="store_true", help="카드 인식 미리보기 창을 열지 않음")
    parser.add_argument("--accept-any-card", action="store_true",
                        help="교육장 시험 전용: 카드가 보이면 종류와 무관하게 인식된 사용자 본인 출입증으로 처리")
    parser.add_argument("--prefix", default="/dsr01/dsr_controller2")
    parser.add_argument("--drawer-io", choices=("controller", "tool"))
    parser.add_argument("--level", choices=(1, 2), type=int, default=2)
    parser.add_argument("--active-stage-observation", action="store_true",
                        help="출근/복귀 물품 관측을 능동 다시점으로 교체(현장 설정·runtime 주입 및 --drawer-plan 필요)")
    parser.add_argument("--tray-grasp-method", choices=("center_normal", "reflection"), default="center_normal",
                        help="능동 관측 수납의 명시적 A/B 파지 방식(기본 A); 자동 전환 없음")
    parser.add_argument("--stage-observation-config", type=Path,
                        help="현장에서 확인한 후보·적응 한계·그리퍼 장착 설정 JSON")
    parser.add_argument("--stage-observation-runtime", metavar="MODULE:FACTORY",
                        help="기존 객체를 빌리는 ActiveEntryRuntime 생성 함수; native는 원본 이동/정지 검사 재사용")
    parser.add_argument("--drawer-plan", action="store_true",
                        help="교시한 서랍 바닥과 물품 윤곽으로 빈 자리를 검증해 배치(기본 중앙 슬롯 대신). 먼저 --teach-floor 필요")
    parser.add_argument("--floor-level", choices=(1, 2), type=int, default=None,
                        help="--teach-floor 또는 --review-drawer-views 를 지정한 한 층에만 실행")
    parser.add_argument("--space-file", type=Path, default=SPACE_FILE, help="클릭으로 저장한 서랍 바닥 파일")
    parser.add_argument("--unknown-bin-file", type=Path, default=UNKNOWN_BIN_FILE,
                        help="직접교시로 저장한 미확인 물체 보관함 파일")
    parser.add_argument("--no-unknown-scan", action="store_true",
                        help="출근·복귀 시 기존 물품 보관 후 미확인 물체 3D 스캔·별도 보관을 실행하지 않음")
    parser.add_argument("--inspect-config", type=Path, default=LAB_CONFIG / "inspect-camera.json",
                        help="바닥 검사 카메라 및 손 제스처 살펴보기 설정 파일")
    parser.add_argument("--inspect-camera", default=None, metavar="DEVICE",
                        help="미인증 물체 살펴보기용 바닥 USB 카메라(번호, /dev/videoN, 또는 V4L2 장치 이름 일부)")
    parser.add_argument("--hand-camera", default=None, metavar="DEVICE",
                        help="관리자 손 관절 추적용 노트북 웹캠(기본 inspect-camera.json 의 hand_camera=0)")
    parser.add_argument("--model-layout", action="store_true", help="테이블 중앙과 가상 치수 기반 적치점 사용")
    parser.add_argument("--card-view-dx", type=float, default=60., metavar="MM",
                        help="카드 관측 카메라를 BASE +X로 옮기는 거리(기본 60)")
    parser.add_argument("--card-view-tilt", type=float, default=15., metavar="DEG",
                        help="카드 관측 카메라 광축을 수직에 가깝게 세우는 각도(기본 15, 0이면 원래 자세)")
    parser.add_argument("--contact-z", type=float, default=-10., metavar="MM")
    parser.add_argument("--teaching", type=Path, default=LAB_CONFIG / "lab-teaching.json")
    parser.add_argument("--db", type=Path, default=Path.home() / ".local/state/lockerbot/lab.sqlite3")
    parser.add_argument("--poses", type=Path, default=PERCEPTION_CONFIG / "handover_poses_v5.json")
    parser.add_argument("--calibration", type=Path, default=PERCEPTION_CONFIG / "handover_hand_eye.json")
    parser.add_argument("--face-models", type=Path, default=FACE_MODELS)
    parser.add_argument("--face-camera", default=None, metavar="DEVICE",
                        help="얼굴 인식만 별도 웹캠으로. 번호(0), /dev/videoN, 또는 장치 이름 일부(C270). "
                             "출입증·물품·서랍은 그대로 RealSense. 없으면 얼굴도 RealSense")
    parser.add_argument("--card-weights", type=Path, default=CARD_WEIGHTS)
    parser.add_argument("--item-weights", type=Path, default=ITEM_WEIGHTS)
    args = parser.parse_args()
    if not any((args.execute, args.layout_preview, args.observe, args.teach, args.teach_floor,
                args.drawer_cycle, args.review_drawer_views, args.voice_worker, args.teach_unknown_bin, args.active_stage_observation)):
        parser.print_help()
        return  # 기본 실행은 마이크/카메라/ROS/DB를 조회하거나 초기화하지 않는다.
    if args.active_stage_observation:
        if not args.execute:
            parser.error("--active-stage-observation은 --execute의 출근/복귀 수납 경로에서만 선택합니다.")
        try:
            from lab_stage_observation.entry import prepare_entry
            prepare_entry(args)
        except (ValueError, TypeError, OSError, ImportError, AttributeError) as error:
            parser.error(str(error))
    args.prefix = args.prefix.rstrip("/")
    args.ui = args.ui or args.ui_mic is not None
    if args.ui and args.ui_mic is None:
        args.ui_mic = "C270"  # 기본: 노트북에 꽂은 로지텍 C270을 손에 들고 말한다
    if args.ui_mic == "tablet":
        args.ui_mic = None
    if args.card_holder_file is None:
        import lab_card_holder

        args.card_holder_file = lab_card_holder.DEFAULT_PATH
    global DIALOG
    if args.voice_worker:
        voice_worker()
        return
    if not args.ui and not args.typed_input:
        prepare_terminal_mic(args)
    configure_imports()
    if args.execute or args.observe:
        DIALOG = new_dialog(args)
    if args.teach:
        teach_point(args)
        return
    if args.teach_unknown_bin:
        teach_unknown_bin(args)
        return
    if args.teach_floor or args.drawer_cycle or args.review_drawer_views:
        if args.drawer_io is None:
            parser.error("펜던트 배선에 맞춰 --drawer-io controller 또는 tool을 지정하세요.")
        if args.review_drawer_views:
            review_drawer_views(args)
        elif args.teach_floor:
            if not args.calibration.is_file():
                parser.error(f"파일을 찾을 수 없습니다. {args.calibration}")
            try:  # 카메라·로봇보다 먼저, 관측 자세가 없으면 교시 방법을 안내한다
                for level in ((args.floor_level,) if args.floor_level else (1, 2)):
                    drawer_view_pose(load_teaching(args.teaching), level)
            except RuntimeError as error:
                parser.error(str(error))
            import pyrealsense2 as rs

            if not rs.context().query_devices():
                parser.error("D435i가 감지되지 않습니다. USB 연결을 확인하세요.")
            teach_floor(args)
        else:
            drawer_cycle(args)
        return
    if args.layout_preview:
        from lab_model_layout import REFERENCE_UPPER_GRIP, TABLE_CENTER, cabinet_positions, camera_centered_pose
        from track_card import load_calibration
        from track_card_v5 import load_views

        teaching = cabinet_positions(REFERENCE_UPPER_GRIP)
        card = load_views(args.poses)["card_view"]
        teaching["table_scan_nominal"] = {"tcp": camera_centered_pose(
            TABLE_CENTER, card, [0., 0., 249.3, 0., 0., 0.], [0.] * 6,
            load_calibration(args.calibration), 420.)}
        print("가상 기준 미리보기 · BASE mm. 실물 위치는 닫힌 손잡이 FK와 활성 grip TCP로 다시 산출합니다.")
        print(json.dumps(teaching, ensure_ascii=False, indent=2))
        return
    for path in (args.poses, args.calibration, args.card_weights, args.item_weights,
                 VOICE / "hello_rokey_8332_32.tflite"):
        if not path.is_file():
            parser.error(f"파일을 찾을 수 없습니다. {path}")
    teaching = load_teaching(args.teaching)
    if args.execute and args.drawer_plan:  # 바닥 교시가 없으면 카메라·로봇 확인 전에 방법을 안내한다
        import lab_drawer_space as space

        try:
            space.load_space(args.space_file)
        except space.SpaceError as error:
            parser.error(str(error))
    import pyrealsense2 as rs

    devices = [d.get_info(rs.camera_info.name) for d in rs.context().query_devices()]
    missing = [name for name in TEACH_POINTS if name not in teaching]
    if not (args.execute or args.observe):
        print("[파일 검사] v5 자세, hand-eye, 카드·물품 가중치, 음성 환경 확인")
        print("[RealSense]", devices)
        print("[교시 미입력]", ", ".join(missing) or "없음")
        return
    if not devices:
        parser.error("D435i가 감지되지 않습니다. USB 연결을 확인하세요.")
    if args.observe:
        from lab_entry_vision import LabVision

        with LabVision(face_settings(args), args.card_weights, args.item_weights,
                       any_card_as="pending" if args.accept_any_card else None,
                       preview=not args.no_preview) as vision:
            import lab_dialog
            import lab_world

            listen_for_wake_word(120.)
            face = vision.get_face()
            print(f"[얼굴] {face!r}")
            user = identify_user(face, args)
            display = lab_dialog.display_name(user)
            vision.accept_any_card_as(f"{user}_card" if args.accept_any_card else None)
            dialog = DIALOG or new_dialog(args)
            dialog.say(f"안녕하세요, {display}님. 오늘은 어떤 일로 오셨나요?")
            intent = dialog.ask_task(
                display,
                resolve_arrival=lambda: lab_world.arrival_task(user, args.db),
                world_context=lab_world.world_context(user, args.db),
                answer_query=lambda qt, qi: lab_world.answer_query(user, args.db, qt, qi),
            )
            print(f"[용건] {intent}", flush=True)
            if intent == "CHECK_IN":
                dialog.say("출입증을 카메라에 보여 주세요.")
                label = vision.get_badge()
                print(f"[카드] {label} → {'일치' if lab_dialog.card_owner(label) == user else '불일치'}", flush=True)
        return
    if args.drawer_io is None:
        parser.error("펜던트 배선에 맞춰 --drawer-io controller 또는 tool을 지정하세요.")
    if not math.isfinite(args.contact_z) or not -20. <= args.contact_z <= 0.:
        parser.error("--contact-z는 grip 기준 -20~0 mm만 허용합니다.")
    if (not math.isfinite(args.card_view_dx) or not math.isfinite(args.card_view_tilt)
            or abs(args.card_view_dx) > 150. or not 0. <= args.card_view_tilt <= 30.):
        parser.error("--card-view-dx는 ±150 mm, --card-view-tilt는 0~30° 안에서 지정하세요.")
    if not math.isfinite(args.card_reach_mm) or not 0. <= args.card_reach_mm <= 60.:
        parser.error("--card-reach-mm는 0~60 mm 안에서 지정하세요.")
    if args.drawer_plan:
        import lab_drawer_space as space

        try:
            space.load_space(args.space_file)
        except space.SpaceError as error:
            parser.error(str(error))
    elif args.model_layout and args.level != 2:
        parser.error("모델 기반 실물 시험은 2층 서랍만 지원합니다.")
    import lab_card_holder

    use_holder = not args.card_drop_top
    if use_holder:  # 카드 꽂이 교시 파일이 잘못됐으면 카메라·로봇 확인 전에 알린다
        try:
            lab_card_holder.load_card_holder(args.card_holder_file)
        except lab_card_holder.CardHolderError as error:
            parser.error(str(error))
    required = [name for name in TEACH_POINTS
                if not (args.drawer_plan and name in DRAWER_POINTS) and not (use_holder and name in CARD_POINTS)]
    if not args.model_layout and [name for name in required if name not in teaching]:
        parser.error("실물 교시 누락: " + ", ".join(name for name in required if name not in teaching) + ". --teach로 먼저 기록하세요.")
    if not args.model_layout:
        if not use_holder:
            require_vertical_teaching(teaching, CARD_POINTS)
        if not args.drawer_plan:
            require_vertical_teaching(teaching, DRAWER_POINTS, level=args.level)
    if args.ui:
        from lab_web import Panel, serve

        sys.path.insert(0, str(VOICE))
        if args.ui_mic is not None:
            args.ui_mic = ready_local_mic(args.ui_mic, args.ui_mic_level)
        args.web_panel = Panel(args.db, admin=args.ui_admin, local_mic=args.ui_mic is not None)
        if args.ui_mic is not None:
            print(f"[UI] 노트북 마이크 사용: {args.web_panel.start_local_mic(args.ui_mic, args.ui_mic_gain)}", flush=True)
        else:
            print("[UI] 태블릿 마이크 사용: 태블릿에서 HTTPS로 접속해 '마이크 켜기'를 누르세요.", flush=True)
        with serve(args.web_panel, args.ui_host, args.ui_port, args.ui_cert, args.ui_key):
            try:
                result = run(args)
                if getattr(args, "active_stage_observation", False) and result is not None:
                    return result
            except (OSError, RuntimeError, ValueError) as error:
                if getattr(args, "active_stage_observation", False):
                    try:
                        args.web_panel.update(phase="error", listening=None, message=str(error))
                    except Exception:
                        pass  # 표시 오류가 원래 장비/관측 예외를 대체하지 않는다.
                    raise
                args.web_panel.update(phase="error", listening=None)
                args.web_panel.say("작업이 중단됐어요. 실행 노트북에서 상태를 확인해 주세요.")
                print(f"[UI] {error}", file=sys.stderr)
            while True:
                time.sleep(1)
    else:
        return run(args)


if __name__ == "__main__":
    # 직접 실행도 어댑터의 import lab_entry와 같은 본체/DIALOG를 공유한다.
    sys.modules.setdefault("lab_entry", sys.modules[__name__])
    try:
        from lab_stage_observation.entry import result_exit_code
        sys.exit(result_exit_code(main()))
    except EOFError:
        sys.exit("터미널 입력이 끊겨 시험을 종료합니다.")
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
