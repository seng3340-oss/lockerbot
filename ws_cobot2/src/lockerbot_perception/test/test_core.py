"""ROS/카메라/모델 없이 판단 로직 확인:  python3 -m pytest test/ -q"""
import math
import time

import cv2
import numpy as np
import pytest

from lockerbot_perception import adapters, core
from lockerbot_perception.vendor import card_seg

INTR = card_seg.Intrinsics(fx=910.0, fy=910.0, ppx=640.0, ppy=360.0)
W, H = 1280, 720


def card_info(center=(640, 360), angle=20.0, z=0.5, label="hojin_card", conf=0.9, size=(0.086, 0.054),
              tilt_deg=0.0):
    L, S = size[0] * INTR.fx / z, size[1] * INTR.fx / z
    pts = cv2.boxPoints((center, (L, S), angle)).astype(np.int32)
    mask = np.zeros((H, W), np.uint8)
    cv2.fillPoly(mask, [pts], 1)
    vv = np.mgrid[0:H, 0:W][0].astype(np.float32)
    t = math.tan(math.radians(tilt_deg))
    yy = (vv - INTR.ppy) / INTR.fy * z
    y0 = (center[1] - INTR.ppy) / INTR.fy * z
    depth = np.full((H, W), 1.2, np.float32)
    depth[mask > 0] = (z + t * (yy - y0))[mask > 0]
    x1, y1 = pts.min(axis=0)
    x2, y2 = pts.max(axis=0)
    info = card_seg.analyze_mask(mask, conf, [x1, y1, x2, y2], depth, INTR)
    info.extra.update(name=label, merged_from=1)
    return info


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Ctx(core.LoopCtx):
    def __init__(self, timeout=5.0, cancel_after=None):
        self.fb = []
        self._calls = 0
        self._cancel_after = cancel_after

        def cancelled():
            self._calls += 1
            return self._cancel_after is not None and self._calls > self._cancel_after

        super().__init__(deadline=time.monotonic() + timeout, is_cancelled=cancelled,
                         feedback=lambda *a: self.fb.append(a))


def frames(n=50):
    for _ in range(n):
        yield object()


def confirmer(k=3):
    return card_seg.DetectionConfirmation(k, 0.4, 0.5, 1)


# ---------------------------------------------------------------- goal 검사
def test_validate_detect_goal():
    ok = core.validate_detect_goal
    assert ok("SCAN_TRAY", "s", "t", "tray", [], 5.0) == ""
    assert ok("BADGE_GRASP", "s", "t", "", [], 5.0) == ""
    assert "mode" in ok("NOPE", "s", "t", "x", [], 5.0)
    assert "timeout" in ok("SCAN_TRAY", "s", "t", "tray", [], 0.0)
    assert "target_item_ids" in ok("FIND_ITEMS", "s", "t", "drawer:1", [], 5.0)
    assert "중복" in ok("FIND_ITEMS", "s", "t", "drawer:1", ["a", "a"], 5.0)
    assert "비워야" in ok("SCAN_TRAY", "s", "t", "tray", ["a"], 5.0)
    assert core.validate_identify_goal("FACE", "s", 3.0) == ""
    assert core.validate_identify_goal("FACE", "", 3.0) != ""


# ---------------------------------------------------------------- 자세
def test_grasp_orientation_axes():
    info = card_info(angle=30.0)
    q = core.grasp_orientation(info.normal, info.angle_deg)
    R = quat_to_R(q)
    assert abs(np.linalg.norm(q) - 1) < 1e-9
    assert R[:, 2] @ np.array([0, 0, 1]) > 0.99          # 정면 카드: 접근축 = 카메라 +Z
    ang = math.degrees(math.atan2(R[1, 0], R[0, 0]))       # x축 = 긴 변
    assert abs(((ang - 30.0) + 90) % 180 - 90) < 2.0


def test_card_pose_rules():
    rules = core.PoseRules()
    good = card_info()
    assert core.card_pose_check(good, rules) == ""
    d = core.to_detection(good, 1.0, "x", rules=rules, card=True)
    assert d.pose_valid and not d.occluded and abs(d.position[2] - 0.5) < 0.01
    tilted = card_info(tilt_deg=50.0)
    assert "기울기" in core.card_pose_check(tilted, rules)
    far = card_info(z=1.1)
    assert "거리" in core.card_pose_check(far, rules)
    big = card_info(size=(0.2, 0.12))
    assert "크기" in core.card_pose_check(big, rules)


# ---------------------------------------------------------------- BADGE_GRASP
def test_badge_grasp_ok_after_confirm_frames():
    ctx = Ctx()
    out = core.run_badge_grasp(frames(), lambda f: [card_info()], confirmer(3), ctx, core.PoseRules(),
                               core.ScanRules())
    assert out.code == core.Code.OK and len(out.items) == 1 and out.items[0].pose_valid
    assert len(ctx.fb) == 3


def test_badge_grasp_pose_invalid_and_not_found():
    rules, scan = core.PoseRules(), core.ScanRules(max_observe_s=0.2)
    out = core.run_badge_grasp(frames(5), lambda f: [card_info(tilt_deg=55)], confirmer(), Ctx(), rules, scan)
    assert out.code == core.Code.POSE_INVALID and not out.items[0].pose_valid and out.message
    out = core.run_badge_grasp(frames(5), lambda f: [], confirmer(), Ctx(), rules, scan)
    assert out.code == core.Code.NOT_FOUND and not out.items
    out = core.run_badge_grasp(iter(()), lambda f: [], confirmer(), Ctx(), rules, scan)
    assert out.code == core.Code.TIMEOUT


def test_cancel_raises():
    with pytest.raises(core.Cancelled):
        core.run_badge_grasp(frames(), lambda f: [], confirmer(), Ctx(cancel_after=2), core.PoseRules(),
                             core.ScanRules())


# ---------------------------------------------------------------- SCAN_TRAY / FIND_ITEMS
def items_frame(f):
    return [card_info((400, 360), 0, label="car_key"), card_info((900, 360), 0, label="lip_balm", conf=0.8)]


def test_scan_tray_empty_is_ok():
    out = core.run_item_scan(frames(), lambda f: [], confirmer(), Ctx(), core.ScanRules(), "SCAN_TRAY")
    assert out.code == core.Code.OK and out.items == [] and out.success


def test_scan_tray_items_have_empty_item_id():
    out = core.run_item_scan(frames(), items_frame, confirmer(), Ctx(), core.ScanRules(), "SCAN_TRAY")
    assert out.code == core.Code.OK and {d.label for d in out.items} == {"car_key", "lip_balm"}
    assert all(d.item_id == "" for d in out.items)


def test_find_items_ok_partial_notfound():
    labels = {"K1": "car_key", "L1": "lip_balm", "E1": "ear_phone_case"}
    scan = core.ScanRules(max_observe_s=0.3)
    out = core.run_item_scan(frames(), items_frame, confirmer(), Ctx(), scan, "FIND_ITEMS", ["K1", "L1"], labels)
    assert out.code == core.Code.OK and out.missing_item_ids == []
    assert {d.item_id for d in out.items} == {"K1", "L1"}
    out = core.run_item_scan(frames(), items_frame, confirmer(), Ctx(), scan, "FIND_ITEMS", ["K1", "E1"], labels)
    assert out.code == core.Code.PARTIAL_FAILURE and out.missing_item_ids == ["E1"] and len(out.items) == 2
    out = core.run_item_scan(frames(), items_frame, confirmer(), Ctx(), scan, "FIND_ITEMS", ["E1"], labels)
    assert out.code == core.Code.NOT_FOUND and out.missing_item_ids == ["E1"]
    out = core.run_item_scan(frames(), items_frame, confirmer(), Ctx(), scan, "FIND_ITEMS", ["X"], labels)
    assert out.code == core.Code.NOT_FOUND and "매핑" in out.message


def test_occlusion_by_nearer_object():
    a = core.Detection("a", "car_key", 0.9, (0, 0, 0.5), (0, 0, 0, 1), True, False, 0, [0, 0, 100, 100], 0.50)
    b = core.Detection("b", "lip_balm", 0.9, (0, 0, 0.45), (0, 0, 0, 1), True, False, 0, [50, 50, 150, 150], 0.45)
    core.mark_occlusions([a, b])
    assert a.occluded and not b.occluded


# ---------------------------------------------------------------- IdentifyUser
def test_face_confirm_and_unknown():
    users = {"hojin": ("U1", "호진")}
    hits = iter([core.FaceHit("hojin", 0.6, [])] * 10)
    out = core.run_face(frames(), lambda f: next(hits), Ctx(), users, 5, 5.0)
    assert out.code == core.Code.OK and out.user_id == "U1" and 0 <= out.confidence <= 1
    out = core.run_face(frames(20), lambda f: core.FaceHit("Unknown", 0.2, []), Ctx(), users, 5, 5.0)
    assert out.code == core.Code.NOT_RECOGNIZED and out.user_id == ""
    out = core.run_face(frames(20), lambda f: core.FaceHit("stranger", 0.9, []), Ctx(), users, 5, 5.0)
    assert out.code == core.Code.NOT_RECOGNIZED and "stranger" in out.message


def test_badge_owner():
    users = {"hojin_card": ("U1", "호진")}
    out = core.run_badge_owner(frames(), lambda f: [card_info()], confirmer(), Ctx(), users, 5.0)
    assert out.code == core.Code.OK and out.user_id == "U1"
    out = core.run_badge_owner(frames(10), lambda f: [card_info(label="x_card")], confirmer(), Ctx(), users, 5.0)
    assert out.code == core.Code.NOT_RECOGNIZED


# ---------------------------------------------------------------- mock 어댑터
def test_mock_pipeline():
    cam = adapters.BlankCamera(fps=1000)
    det = adapters.MockSegDetector(["hojin_card"])
    out = core.run_badge_grasp(adapters.frame_stream(cam), det.detect, confirmer(), Ctx(), core.PoseRules(),
                               core.ScanRules())
    assert out.code == core.Code.OK, out.message
