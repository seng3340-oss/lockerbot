"""Going out (GO_OUT) and leaving work (CHECK_OUT) for the lab demo, in the same style as the check-in flow.

Flow (from PR #19, rebuilt on the check-in code):
  * GO_OUT: the user picks belongings to take (yes/no per item). The access card stays in its holder.
  * CHECK_OUT: every stored belonging, then the access card.
  * Per drawer level: open -> look from the taught observation pose -> for each item: find it in the depth outlines,
    check that the RG2 pads have room, trying other grasp angles for a blocked candy can; if still blocked, press and drag it
    toward the middle (force watched), look again -> pick -> place on the tray (planned free spot, slow descent with
    floor contact) -> scan the tray to confirm -> record. Close the drawer (straight to the next level when needed).
  * CHECK_OUT card: card holder observation pose -> the check-in card vision (v5 grasp point and card axes) finds the
    user's own card -> it must agree with the taught card_pick pose -> grab, pull it out along the card, lay it on the
    tray.

Coordinates come from the depth outline of each item (lab_drawer_space.DrawerObject: centre, height), never from the
camera silhouette, and the grasp depth uses the same correction as check-in (--contact-z).
"""

from __future__ import annotations

from dataclasses import replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import time
from uuid import uuid4

import numpy as np

MAX_SLIDES_PER_ITEM = 3
CANDY_GRASP_STEP_DEG = 5
REFINE_MATCH_MM = 25.  # the close look must find the item within this of the drawer-wide estimate
REFINE_MAX_SHIFT_MM = 15.  # a larger correction than this means something is wrong: stop instead of picking
ALT_GRASP_WIDTH_FACTOR = 1.4  # another closing axis is tried only while the item is at most this much wider across it
SIDE_ALT_TOLERANCE_DEG = 10.
SHORT_AXIS_LABELS = ("lip_balm", "candy_can", "car_key")
RESCAN_SLIDE_MM = 25.  # cap each press-slide stroke and re-observe before dragging further
# 이어폰 케이스(모서리가 둥근 정사각형)는 윤곽에서 읽은 변 방향이 실제와 15°까지 어긋날 수 있다(12/4 2층: 실루엣 14°·깊이 20°,
# 벽에 3 mm 붙어 있었음). 55 mm 케이스를 20° 틀어진 방향으로 잡으면 손가락 방향 폭이 약 65 mm 라서 한쪽 여유 11 mm 가 5 mm 로
# 줄고 손끝이 케이스 윗면에 닿았다. 그래서 추정 방향 ±이 각도 안에서 가장 넓은 폭으로 벌린다(비전의 방향 안정 허용치와 같음).
SQUARE_AXIS_TOLERANCE_DEG = 15.
GRASP_LATERAL_SHIFT_MM = 0.  # constant shift of the pick point along the closing direction (tool +X), for a measured offset
DRAWER_EXTRA_GRASP_DEPTH_MM = 10.
TRAY_ITEM_CLEARANCE_MM = 20.  # tray: gap between items (drawers keep 8 mm). Absorbs the item sitting 1-2 cm off the
#   planned grasp point in the fingers, which the tray camera cannot see before the release
TRAY_CONFIRM_MM = 30.  # a scanned item this close to where it was placed confirms the placement
CARD_TAUGHT_TOLERANCE_MM = 25.  # the vision grasp point must be this close (XY) to the taught card_pick pose
DRAWER_FLOOR_OFFSET_MM = -10.  # the camera reads the drawer floor ~10 mm too high (check-in's placement drops from ~10 mm up):
#                              picks and presses use "camera floor + this" as the real floor
PROBE_FLOOR = False  # True: measure that offset by touching the floor once per drawer opening instead of the constant
FLOOR_PROBE_FORCE_N = 3.  # the closed fingertips touch the drawer floor: vertical force change that means contact
FLOOR_PROBE_DOWN_MM = 14.  # look this far below the camera's floor estimate; no contact by then -> stop
FLOOR_PROBE_ABOVE_MM = 40.
FLOOR_PROBE_FREE_RADIUS_MM = 24.  # the probe spot must have this much free floor around it
FLOOR_OFFSET_RANGE_MM = (-14., 4.)  # a believable difference between the touched floor and the camera estimate
PRESS_TILT_DEG = 10.  # press-and-drag: the gripper leans this much away from the wall (fingertips stay on the item)
PRESS_NEAR_WALL_MM = 15.  # a wall this close to the item's outline is one the gripper must lean away from
CARD_FALL_MM = 90.  # a released card tips over: keep this much tray room on both sides of the release point


class ItemMotionError(RuntimeError):
    """One item could not be returned. outcome: FAILED_UNCHANGED (not touched) or UNKNOWN (may have moved)."""

    def __init__(self, message, outcome, *, drawer_safe=False):
        super().__init__(message)
        self.outcome = outcome
        self.drawer_safe = drawer_safe


class GraspSpaceUnavailable(ItemMotionError):
    """The item did not move; another requested item may clear space."""


def now():
    return datetime.now(timezone.utc)


def drawer_level(location):
    match = re.fullmatch(r"drawer:(?:main:level:)?([12])", location or "")
    return int(match[1]) if match else None


# ----------------------------------------------------------------------------- what the user asked for
VOICE_IDS = {"lip": "lip_balm", "earphone": "ear_phone_case", "candy_can": "candy_can", "car_key": "car_key"}
ITEM_NAMES = {"candy_can": "사탕 통", "car_key": "차 키", "ear_phone_case": "이어폰 케이스", "lip_balm": "립밤",
              "access_card": "출입증", "출입증": "출입증"}
KEYWORDS = {"lip_balm": ("립밤", "입술"), "ear_phone_case": ("이어폰",), "candy_can": ("사탕",),
            "car_key": ("차키", "차 키", "자동차 키", "자동차키", "차 열쇠", "자동차 열쇠")}
_ONTOLOGY_PATH = Path(__file__).resolve().parents[1] / "ws_cobot2" / "src" / "lockerbot_voice" / "config" / "ontology.json"
_ONTOLOGY_CACHE = None


def _items_for_need(need):
    """Map an ontology purpose key (e.g. 'lip_care') to voice item keys (e.g. ['lip'])."""
    global _ONTOLOGY_CACHE
    if not need:
        return []
    if _ONTOLOGY_CACHE is None:
        try:
            _ONTOLOGY_CACHE = json.loads(_ONTOLOGY_PATH.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            _ONTOLOGY_CACHE = {"items": {}}
    return [key for key, item in _ONTOLOGY_CACHE.get("items", {}).items() if item.get("purpose") == need]


def resolve_item_request(intent, storage, user, display, dialog):
    """Resolve RETURN / NEED into RETRIEVE_ITEMS (or GO_OUT/CHECK_OUT if the user says so) without forcing departure.

    Returns 'RETRIEVE_ITEMS' / 'GO_OUT' / 'CHECK_OUT', or None when cancelled/unavailable/unclear.
    """
    task = getattr(dialog, "last_task", None) or {}
    parsed = task.get("parsed") or {}
    text = task.get("text") or ""

    if intent == "NEED":
        candidates = _items_for_need(parsed.get("need"))
        for key in parsed.get("include") or ():
            if key not in candidates:
                candidates.append(key)
        if not candidates:
            return dialog.ask_item(display) if hasattr(dialog, "ask_item") else None
        records = storage.list_items(user)
        stored = {r["name"] for r in records if r["kind"] == "BELONGING" and r["status"] == "STORED"}
        stored |= {r["item_id"] for r in records if r["kind"] == "BELONGING" and r["status"] == "STORED"}
        offer = next((key for key in candidates if VOICE_IDS.get(key, key) in stored), None)
        if offer is None:
            dialog.say("요청하신 물품 중 현재 보관 중이지 않은 물품이 있어요.")
            return None
        label = ITEM_NAMES.get(VOICE_IDS.get(offer, offer), offer)
        if dialog.ask_yes_no(f"맡겨 두신 {label}, 꺼내 드릴까요?", display) is True:
            dialog.last_task = {
                "text": text,
                "parsed": {**parsed, "intent": "RETURN", "scope": "ONLY", "include": [offer], "exclude": []},
            }
            return "RETRIEVE_ITEMS"
        dialog.say("알겠어요. 물품은 그대로 보관할게요.")
        return None

    has_target = (
        bool(parsed.get("include"))
        or bool(parsed.get("exclude"))
        or parsed.get("scope") == "ALL"
        or any(word in text for words in KEYWORDS.values() for word in words)
        or "출입증" in text
    )
    if has_target:
        return "RETRIEVE_ITEMS"
    return dialog.ask_item(display) if hasattr(dialog, "ask_item") else "RETRIEVE_ITEMS"


def with_object_particle(text: str) -> str:
    """Append '을' or '를' according to whether the last Korean syllable has a final consonant."""
    stripped = text.rstrip()
    if not stripped:
        return text
    code = ord(stripped[-1]) - 0xAC00
    has_batchim = 0 <= code <= 11171 and (code % 28) != 0
    return f"{stripped}{'을' if has_batchim else '를'}"


def requested_items(intent, task, stored):
    """Belonging labels to hand out, from the sentence that gave the task ('외출할게, 차키랑 립밤 줘').

    GO_OUT: only what was named (nothing named -> nothing, the user just goes out). 'X 빼고 다 줘' -> the rest.
    CHECK_OUT: everything stored, minus what was explicitly left ('립밤은 두고 갈게'). The card is not decided here.
    Returns (labels to hand out, named labels that are not stored).
    """
    stored = list(stored)
    parsed = (task or {}).get("parsed")
    text = (task or {}).get("text", "")
    if parsed:
        include = [VOICE_IDS[i] for i in parsed.get("include", []) if i in VOICE_IDS]
        exclude = [VOICE_IDS[i] for i in parsed.get("exclude", []) if i in VOICE_IDS]
        scope = parsed.get("scope", "DEFAULT")
    else:  # no LLM: item names in the sentence are the request
        include = [label for label, words in KEYWORDS.items() if any(w in text for w in words)]
        exclude, scope = [], "ONLY" if include else "DEFAULT"
    missing = [label for label in include if label not in stored]
    if scope == "NONE":
        chosen = []
    elif scope == "ALL" or (intent == "CHECK_OUT" and scope == "DEFAULT" and not include):
        chosen = [label for label in stored if label not in exclude]
    elif intent == "CHECK_OUT" and scope == "DEFAULT":
        chosen = [label for label in stored if label not in exclude]  # 퇴근은 이름을 말해도 전부(말한 것 포함)
    else:
        chosen = [label for label in stored if label in include and label not in exclude]
    return chosen, missing


# ----------------------------------------------------------------------------- pure planning helpers
def drawer_pick(floor, obj, teaching, correction, *, label=None, floor_offset=0., closing_deg=None):
    """Pick data for a drawer object from its depth outline: centre XY, top Z, RG2 opening and angles.

    floor_offset: touched floor height minus the camera's floor plane (mm, usually negative: the camera reads the
    floor too high). The pick height is relative to the TOUCHED floor, like check-in's is relative to the taught table.
    """
    import lab_drawer_space as space
    import lab_entry as lab

    center = np.asarray(obj.center, dtype=float)
    outline = np.asarray(obj.polygon, dtype=float)
    if closing_deg is None:
        if (label or obj.label) in SHORT_AXIS_LABELS:
            axis = 90. - space.long_axis_to_x(outline)
            side = np.array([math.cos(math.radians(axis)), math.sin(math.radians(axis))])
            width, period = float(np.ptp(outline @ side)), 180.
        else:
            width, axis, period = space.object_grasp(obj, label)
    else:
        axis, period = closing_deg, 180.
        radians = math.radians(axis)
        direction = np.array([math.cos(radians), math.sin(radians)])
        projected = (outline - center) @ direction
        low, high = projected.min(), projected.max()
        width = high - low
        center = center + ((low + high) / 2.) * direction
    angles = lab.item_grasp_angles(axis, teaching["tray_pick_axis"]["tcp"][3:], period)
    x_axis = _tool_x(angles)
    closing = math.degrees(math.atan2(x_axis[1], x_axis[0]))
    u = np.array([x_axis[0], x_axis[1]]) / math.hypot(x_axis[0], x_axis[1])
    # the fingers are symmetric about the middle of the item's extent ALONG the closing direction
    projected = (outline - center) @ u
    mid = (projected.max() + projected.min()) / 2.
    centroid_to_mid = float(mid)
    width = max(width, float(projected.max() - projected.min()))  # what the pads must really span along the closing axis
    from lab_entry_vision import SQUARE_LABELS

    axis_width = width  # along the estimated axis only: alternate_grasp compares other axes with this
    if (label or obj.label) in SQUARE_LABELS:  # the side direction of a rounded square is uncertain: open for the worst
        width = max(width, widest_extent(outline, closing, SQUARE_AXIS_TOLERANCE_DEG))
    if not math.isfinite(width) or not 0. < width <= lab.RG2_MAX_OPENING_MM - lab.ITEM_OPENING_MARGIN_MM:
        raise ItemMotionError(f"{obj.label}: 깊이 윤곽의 파지 폭 {width:.0f} mm 가 RG2 범위에 맞지 않습니다.", "FAILED_UNCHANGED")
    center = center + (mid + GRASP_LATERAL_SHIFT_MM) * u
    a, b, c = space.floor_plane(floor)
    cx, cy = (float(v) for v in center)
    plane = a * cx + b * cy + c
    bottom = plane + floor_offset  # the real floor (the camera reads it too high)
    top = plane + float(obj.height_mm)  # the item's top as the depth camera measured it: contact tests agree within 2 mm
    opening = math.ceil((width + lab.ITEM_OPENING_MARGIN_MM) * 10.)
    depth = lab.item_grasp_depth(top, bottom, correction)
    pick = lab.tcp_for_contact([cx, cy, top], angles, -depth)
    lower_pick = lab.tcp_for_contact([cx, cy, top], angles, -depth - DRAWER_EXTRA_GRASP_DEPTH_MM)
    return {"label": obj.label, "width": width, "axis_width": axis_width, "opening": opening, "angles": angles, "pick": pick,
            "above": [pick[0], pick[1], top + 80., *pick[3:]], "top": top, "bottom": bottom, "depth": depth,
            "hold_offset": pick[2] - bottom, "closing": closing, "centroid_to_mid_mm": centroid_to_mid,
            "lower_pick": lower_pick, "center": (cx, cy), "outline": outline - center}


def widest_extent(outline, closing_deg, tolerance_deg, step_deg=1.):
    """Largest extent (mm) of `outline` along any closing direction within closing_deg +- tolerance_deg."""
    offsets = np.arange(-tolerance_deg, tolerance_deg + step_deg / 2., step_deg)
    radians = np.radians(closing_deg + offsets)
    projected = np.asarray(outline, dtype=float) @ np.vstack((np.cos(radians), np.sin(radians)))
    return float((projected.max(axis=0) - projected.min(axis=0)).max())


def press_closing_deg(occupancy, index, grasp_closing_deg):
    """Closing direction (BASE deg) of the closed gripper that presses and drags item `index`.

    The finger joints and the gripper body are widest along the closing axis, so that axis is laid parallel to the
    wall the item is nearest to: along BASE X for a front/back (Y) wall, along BASE Y for a left/right (X) wall.
    (Always pressing along BASE X put the finger joints into the left/right walls on the real robot.)
    Of the two signs the one nearer the grasp axis is used, so the wrist turns least.
    """
    import lab_drawer_space as space

    polygon = occupancy.objects[index].polygon
    gap_x = min(space.wall_gap_mm(occupancy, polygon, d) for d in ((1., 0.), (-1., 0.)))
    gap_y = min(space.wall_gap_mm(occupancy, polygon, d) for d in ((0., 1.), (0., -1.)))
    radians = math.radians(grasp_closing_deg)
    if gap_x < gap_y:  # nearest wall is a left/right one: fingers along BASE Y
        return 90. if math.sin(radians) >= 0. else -90.
    return 0. if math.cos(radians) >= 0. else 180.


def away_from_walls(floor, occupancy, index, near_mm=None):
    """Unit BASE XY direction pointing away from the drawer walls item `index` lies against, from the observed map.

    The walls are the four edges of the taught drawer floor (they may be slightly slanted in BASE). For each edge the
    distance from the item's observed outline is measured (negative when the outline reaches past it); every edge within
    `near_mm` adds its inward normal, so an item in a corner gets the diagonal.
    Returns (direction, description) or (None, "") when no wall is that close.
    """
    near = PRESS_NEAR_WALL_MM if near_mm is None else near_mm
    corners = np.asarray(floor["corners_base_mm"], dtype=float)[:, :2]
    middle = corners.mean(axis=0)
    polygon = np.asarray(occupancy.objects[index].polygon, dtype=float)
    away, touching = np.zeros(2), []
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        edge = (b - a) / np.linalg.norm(b - a)
        inward = np.array([-edge[1], edge[0]])
        if (middle - a) @ inward < 0.:
            inward = -inward
        gap = float(((polygon - a) @ inward).min())
        if gap <= near:
            away += inward
            side = ("+X" if inward[0] < 0 else "-X") if abs(inward[0]) > abs(inward[1]) else ("+Y" if inward[1] < 0 else "-Y")
            touching.append(f"{side} 벽 {gap:.0f} mm")
    norm = float(np.linalg.norm(away))
    if norm < 1e-9:
        return None, ""
    return tuple(float(v) for v in away / norm), ", ".join(touching)


def tilt_away_from_wall(angles, direction, tilt_deg=None):
    """ZYZ angles of the pressing tool leaned `tilt_deg` toward `direction` (away from the wall, see away_from_walls).

    The TCP (fingertips) stays where it is; the gripper body above it moves toward `direction`, so the tool Z
    (flange -> fingertips) gains a horizontal part pointing back toward the wall. Straight down, the finger joints and
    the body still touched the side wall on the real robot.
    """
    from scipy.spatial.transform import Rotation

    tilt = PRESS_TILT_DEG if tilt_deg is None else tilt_deg
    d = np.array([float(direction[0]), float(direction[1]), 0.])
    d /= np.linalg.norm(d)
    axis = np.array([-d[1], d[0], 0.])  # rotating tool Z (down) about this axis tips it toward -direction
    tilted = Rotation.from_rotvec(axis * math.radians(tilt)) * Rotation.from_euler("ZYZ", angles, degrees=True)
    return [float(v) for v in tilted.as_euler("ZYZ", degrees=True)]


def refine_room(refined, plan):
    """The grasp a drag must make room for after the close look said "no room": its (wider) width, made wider still by
    twice the centre correction, because the drag is planned around the drawer-wide centre."""
    import lab_entry as lab

    shift = float(np.linalg.norm(np.subtract(refined["center"], plan["center"])))
    width = max(refined["width"], plan["width"]) + 2. * shift
    return {**refined, "width": width, "opening": math.ceil((width + lab.ITEM_OPENING_MARGIN_MM) * 10.)}


def _tool_x(angles):
    from scipy.spatial.transform import Rotation

    return Rotation.from_euler("ZYZ", angles, degrees=True).apply([1., 0., 0.])


def drawer_floor_observation(floor, occupancy, points):
    """Camera floor Z at the drawer centre, estimated from visible points away from walls and items."""
    import cv2
    import lab_drawer_space as space

    grid = occupancy.grid
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    cols, rows = np.rint(grid.to_px(points[:, :2])).astype(int).T
    inside = (cols >= 0) & (cols < grid.width) & (rows >= 0) & (rows < grid.height)
    interior = cv2.erode(occupancy.quad, space._disc(15.)) > 0
    near_items = cv2.dilate(occupancy.occupied.astype(np.uint8), space._disc(10.)) > 0
    usable = (interior & ~near_items)[rows[inside], cols[inside]]
    x, y, z = points[inside][usable].T
    a, b, c = space.floor_plane(floor)
    cx, cy = space.drawer_center_mm(occupancy)
    taught_z = a * cx + b * cy + c
    residuals = z - (a * x + b * y + c)
    residuals = residuals[np.abs(residuals) <= 40.]
    if len(residuals) < 50:
        return taught_z, None, len(residuals)
    return taught_z, taught_z + float(np.median(residuals)), len(residuals)


def find_object(occupancy, label):
    """Index of the one drawer object of class `label`. Two of the same class cannot be told apart."""
    matches = [i for i, obj in enumerate(occupancy.objects) if obj.label == label]
    if len(matches) != 1:
        raise ItemMotionError(f"{label}: 서랍에서 {len(matches)}개를 찾았습니다(1개여야 집을 수 있습니다).", "FAILED_UNCHANGED")
    return matches[0]


def tray_occupancy(teaching, detections=()):
    """Occupancy of the tray (taught corners), with the items already lying on it blocked."""
    import lab_drawer_space as space

    a, b = (teaching[key]["tcp"] for key in ("tray_corner_a", "tray_corner_b"))
    left, right, front, back = min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1])
    z = min(a[2], b[2])
    corners = np.array([[left, front, z], [right, front, z], [right, back, z], [left, back, z]])
    grid = space.make_grid(corners[:, :2])
    quad = grid.fill(corners[:, :2])
    occupancy = space.Occupancy(grid, quad, np.zeros_like(quad, dtype=bool), 1., True, "반환 트레이",
                                item_clearance_mm=TRAY_ITEM_CLEARANCE_MM)
    for item in detections:
        if len(item.footprint) >= 3:
            occupancy.add_item(np.asarray(item.footprint, dtype=float) + item.xyz[:2])
    return occupancy, z


def card_tray_shape():
    import lab_drawer_space as space
    from lab_card_geometry import CARD_SHORT_MM

    half = CARD_SHORT_MM / 2. + 5.
    outline = np.array([[-CARD_FALL_MM, -half], [CARD_FALL_MM, -half], [CARD_FALL_MM, half], [-CARD_FALL_MM, half]])
    return space.ItemShape("access_card", outline, 45., 0., 2.)


# ----------------------------------------------------------------------------- robot sequence
class Departure:
    def __init__(self, motion, vision, calibration, floors, *, correction, holder=None):
        self.motion, self.vision, self.calibration = motion, vision, calibration
        self.floors, self.correction, self.holder = floors, correction, holder
        self.tray = None  # (occupancy, z), built from one tray scan, then every placement is added
        self.floor_offset = {}  # level -> touched floor minus camera floor plane (mm), measured once per drawer opening

    # ------------------------------------------------------------------ looking
    def observe(self, level):
        import lab_drawer_space as space
        import lab_entry as lab

        floor = self.floors[level]
        self.motion.joint(f"{level}층 서랍 관측 자세", floor["observe_joints"])
        time.sleep(lab.DRAWER_OBSERVE_SETTLE_SECONDS)
        observation = self.vision.observe_drawer(self.motion.robot, self.calibration, floor)
        occupancy = space.build_occupancy(floor, observation, unknown_blocks=False)
        print(f"[반환 관측] {level}층: {occupancy.detail}", flush=True)
        taught_z, camera_z, samples = drawer_floor_observation(floor, occupancy, observation.points)
        camera = ("유효 표본 부족" if camera_z is None else
                  f"Z {camera_z:.1f} mm (교시값 대비 {camera_z - taught_z:+.1f} mm)")
        print(f"[서랍 바닥 관측] {level}층 중앙 · 교시 Z {taught_z:.1f} mm · 카메라 {camera} · "
              f"표본 {samples}개 · 고정 보정 {DRAWER_FLOOR_OFFSET_MM:+.1f} mm 적용 시 "
              f"Z {taught_z + DRAWER_FLOOR_OFFSET_MM:.1f} mm", flush=True)
        self.motion.save_occupancy_image(level, floor, occupancy, tag="return")
        self.motion.save_observation(level, observation)
        if not occupancy.trusted:
            raise ItemMotionError(f"{level}층 서랍 깊이를 충분히 보지 못했습니다(가림·반사).", "FAILED_UNCHANGED")
        return occupancy

    def probe_floor(self, level, occupancy):
        """Touch the drawer floor once with the closed fingertips and keep how far it is from the camera's estimate.

        Check-in picks relative to the TAUGHT table height (the robot's own measure). The drawer floor was only
        measured by the camera, which reads it a few mm high (a placement went 3 mm below the estimate without any
        contact), so the gripper skimmed over the item. One light touch at a free spot gives the robot's own floor height.
        """
        import cv2
        import lab_drawer_space as space
        import lab_entry as lab
        from lab_push_force import ForceMonitor, MoveStoppedShort, PushForceExceeded

        m, floor = self.motion, self.floors[level]
        a, b, c = space.floor_plane(floor)
        free = (cv2.erode(occupancy.quad, space._disc(space.WALL_MARGIN_MM)) > 0) & ~(
            cv2.dilate(occupancy.occupied.astype(np.uint8), space._disc(space.ITEM_CLEARANCE_MM)) > 0)
        distance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * occupancy.grid.step
        angles = m.teaching["tray_pick_axis"]["tcp"][3:]
        order = np.dstack(np.unravel_index(np.argsort(-distance, axis=None), distance.shape))[0][:40]
        spot = None
        for row, col in order:
            if distance[row, col] < FLOOR_PROBE_FREE_RADIUS_MM:
                break
            xy = np.array([col, row], dtype=float) * occupancy.grid.step + [occupancy.grid.x0, occupancy.grid.y0]
            z = a * xy[0] + b * xy[1] + c
            poses = [[*xy, z + FLOOR_PROBE_ABOVE_MM, *angles], [*xy, z - FLOOR_PROBE_DOWN_MM, *angles]]
            if all(m.pose_reachable(pose) for pose in poses):
                spot = xy, z, angles
                break
        if spot is None:
            raise ItemMotionError(f"{level}층 서랍 바닥을 짚어 볼 빈자리(반경 {FLOOR_PROBE_FREE_RADIUS_MM:g} mm)가 없습니다.",
                                  "FAILED_UNCHANGED")
        xy, z, angles = spot
        print(f"[바닥 확인] ({xy[0]:.0f}, {xy[1]:.0f}) 에서 닫은 손끝으로 서랍 바닥을 가볍게 짚어 높이를 잽니다"
              f"(카메라 추정 Z {z:.1f} mm).", flush=True)
        if m.soft_grip:
            m.robot.gripper(str(lab.RG2_IDLE_OPENING))
            m.set_grip_force(lab.PUSH_GRIP_FORCE_N)
        m.robot.gripper("c")
        time.sleep(1.)
        m.robot.move_camera_view(m.robot.tcp()[0], [*xy, z + FLOOR_PROBE_ABOVE_MM, *angles])
        monitor = ForceMonitor(FLOOR_PROBE_FORCE_N / 0.7)  # vertical limit = FLOOR_PROBE_FORCE_N
        m.calibrate_force(monitor)
        try:
            m.guarded_line([*xy, z - FLOOR_PROBE_DOWN_MM, *angles], speed=lab.PRESS_SPEED_MM_S, monitor=monitor)
            touched = None
        except (PushForceExceeded, MoveStoppedShort):
            touched = float(m.robot.tcp()[0][2])
        current = m.robot.tcp()[0]
        m.line([*current[:2], z + FLOOR_PROBE_ABOVE_MM, *current[3:]], speed=30.)
        m.robot.gripper(str(lab.RG2_IDLE_OPENING))
        if touched is None:
            raise ItemMotionError(f"{level}층 서랍 바닥을 카메라 추정보다 {FLOOR_PROBE_DOWN_MM:g} mm 아래까지 내려가도 짚지 못했습니다.",
                                  "FAILED_UNCHANGED")
        offset = touched - z
        low, high = FLOOR_OFFSET_RANGE_MM
        print(f"[바닥 확인] 손끝이 Z {touched:.1f} mm 에서 닿았습니다 → 서랍 바닥은 카메라 추정보다 {offset:+.1f} mm "
              f"(수직 {monitor.peak_z:.1f} N).", flush=True)
        if not low <= offset <= high:
            raise ItemMotionError(f"{level}층 바닥 높이 차이 {offset:+.1f} mm 가 예상 범위({low:g}~{high:g} mm)를 벗어났습니다. "
                                  "빈자리에 뭔가 있었는지 확인해 주세요.", "FAILED_UNCHANGED")
        self.floor_offset[level] = offset
        return offset

    def prepare_tray(self):
        """Tray occupancy from one scan (items already lying there are avoided); later placements are added to it."""
        from lab_entry import RG2_IDLE_OPENING, tray_ceiling

        if self.tray is None:
            self.motion.taught("tray_scan")
            # detections = self.vision.scan_items(self.motion.robot, self.calibration,
            #                                     finger_opening_mm=RG2_IDLE_OPENING / 10.,
            #                                     max_base_z_mm=tray_ceiling(self.motion.teaching))
            detections = self.vision.scan_items(self.motion.robot, self.calibration,
                                                finger_opening_mm=RG2_IDLE_OPENING / 10.,
                                                max_base_z_mm=tray_ceiling(self.motion.teaching),
                                                require_axis=False)  # 빈자리 보기: 위치·윤곽만 필요
            self.tray = tray_occupancy(self.motion.teaching, detections)
            print(f"[반환 트레이] 이미 놓인 물품 {len(detections)}개를 피해 자리를 잡습니다.", flush=True)
        return self.tray

    # ------------------------------------------------------------------ belongings
    def alternate_grasp(self, level, occupancy, index, closing_deg, width_mm, *, skip_deg=None):
        """Try another short-side angle before making room by moving the item."""
        import lab_drawer_space as space
        from lab_entry_vision import SQUARE_LABELS

        obj = occupancy.objects[index]
        axis_period = 180. if obj.label in SHORT_AXIS_LABELS else 90. if obj.label in SQUARE_LABELS else None
        axes = sorted(range(0, 180, CANDY_GRASP_STEP_DEG),
                      key=lambda axis: abs(math.remainder(axis - closing_deg, 180.)))
        for axis in axes:
            if axis_period and abs(math.remainder(axis - closing_deg, axis_period)) > SIDE_ALT_TOLERANCE_DEG:
                continue  # oblique or diagonal
            if skip_deg is not None and abs(math.remainder(axis - skip_deg, 180.)) < CANDY_GRASP_STEP_DEG / 2.:
                continue  # this axis already failed at the refined position
            try:
                plan = drawer_pick(self.floors[level], obj, self.motion.teaching, self.correction,
                                   floor_offset=self.floor_offset[level], closing_deg=axis)
            except ItemMotionError:
                continue  # projected width plus opening margin exceeds the gripper range
            if plan["axis_width"] > width_mm * ALT_GRASP_WIDTH_FACTOR:
                continue
            if space.grasp_clearance(occupancy, index, plan["opening"] / 10., plan["closing"],
                                     plan["width"], center=plan["center"]) is None and all(
                    self.motion.pose_reachable(plan[key]) for key in ("pick", "lower_pick", "above")):
                return {**plan, "keep_axis": True}
        return None

    def return_item(self, level, label):
        """Drawer -> tray for one belonging. Raises ItemMotionError with the right outcome."""
        import lab_drawer_space as space
        import lab_entry as lab
        from lab_push_force import SlideRecovered

        m, floor, touched = self.motion, self.floors[level], False
        try:
            for attempt in range(MAX_SLIDES_PER_ITEM + 1):
                occupancy = self.observe(level)
                index = find_object(occupancy, label)
                obj = occupancy.objects[index]
                # The item may have moved on the drawer floor, but its recorded storage
                # location is the same again once the new observation confirms it.
                touched = False
                if level not in self.floor_offset:
                    if PROBE_FLOOR:
                        self.probe_floor(level, occupancy)
                    else:
                        self.floor_offset[level] = DRAWER_FLOOR_OFFSET_MM
                plan = drawer_pick(floor, obj, m.teaching, self.correction, label=label,
                                   floor_offset=self.floor_offset[level])
                room = plan  # the grasp the drag must make room for
                base_closing, base_width, base_axis_width = plan["closing"], plan["width"], plan["axis_width"]
                reason = space.grasp_clearance(occupancy, index, plan["opening"] / 10., plan["closing"], plan["width"])
                skip = None
                if reason is None:
                    refined, why = self.refine_pick(level, occupancy, index, plan)  # still at the observation pose
                    if why is None:
                        plan = refined
                        break
                    # the close look moved/widened it into the wall or a neighbour: recover instead of giving up
                    reason, skip = f"다시 본 위치에서는 {why}", refined["closing"]
                    base_closing, base_width, base_axis_width = refined["closing"], refined["width"], refined["axis_width"]
                    room = refine_room(refined, plan)
                # try another closing axis before pressing anything
                alternate = self.alternate_grasp(level, occupancy, index, base_closing, base_axis_width, skip_deg=skip)
                if alternate is not None:
                    refined, why = self.refine_pick(level, occupancy, index, alternate)
                    if why is None:
                        print(f"[반환] {label}: {reason} → 집기 각도 {base_closing % 180.:.1f}°(폭 {base_width:.0f} mm)에서 "
                              f"{refined['closing'] % 180.:.1f}°(폭 {refined['width']:.0f} mm)로 바꿔 누르지 않고 집습니다.",
                              flush=True)
                        plan = refined
                        break
                    print(f"[반환] {label}: 다른 집기 각도 {alternate['closing'] % 180.:.1f}°도 다시 본 위치에서는 {why}",
                          flush=True)
                if attempt == MAX_SLIDES_PER_ITEM:
                    raise GraspSpaceUnavailable(
                        f"{label}: {MAX_SLIDES_PER_ITEM}번 끌어도 손가락 자리가 없습니다: {reason}", "FAILED_UNCHANGED")
                press_closing = press_closing_deg(occupancy, index, base_closing)
                vertical = [math.remainder(press_closing - 180., 360.), 180., 0.]
                wall_away, walls = away_from_walls(floor, occupancy, index)

                def cap_slide(candidate):
                    if candidate.distance_mm <= RESCAN_SLIDE_MM:
                        return candidate
                    endpoint = tuple(float(v) for v in (
                        np.asarray(candidate.start_xy, dtype=float)
                        + np.asarray(candidate.direction, dtype=float) * RESCAN_SLIDE_MM
                    ))
                    return replace(candidate, distance_mm=RESCAN_SLIDE_MM, end_xy=endpoint)

                def press_angles(slide):
                    return tilt_away_from_wall(vertical, wall_away if wall_away is not None else slide.direction)

                def reachable(slide):
                    step = cap_slide(slide)
                    angles = press_angles(step)
                    return all(m.pose_reachable([*xy, plan["top"], *angles])
                               for xy in (step.start_xy, step.end_xy))

                slide, why = space.plan_best_slide(
                    occupancy, index, room["opening"] / 10., room["closing"], room["width"], accept=reachable,
                )
                if slide is None:
                    raise GraspSpaceUnavailable(
                        f"{label}: 집기 불가({reason}), 끌어서 자리를 만들 수도 없습니다: {why}", "FAILED_UNCHANGED")
                target_xy = slide.end_xy
                slide = cap_slide(slide)
                room_text = "" if slide.room_mm is None else f"(목표 손가락 여유 {slide.room_mm:.0f} mm)"
                print(f"[반환] {label}: {reason} → 손가락 여유가 가장 큰 자리 ({target_xy[0]:.0f}, {target_xy[1]:.0f}) 쪽으로 "
                      f"위에서 눌러 {slide.distance_mm:.0f} mm 끕니다{room_text}.", flush=True)
                away = wall_away if wall_away is not None else slide.direction
                if wall_away is None:
                    walls = "가까운 벽 없음, 끄는 방향"
                tilted = press_angles(slide)
                print(f"[누르고 끌기] 그리퍼를 ({away[0]:+.2f}, {away[1]:+.2f}) 쪽으로 {PRESS_TILT_DEG:g}° 기울여 누릅니다"
                      f"({walls}).", flush=True)
                try:
                    m.press_slide(floor, slide, plan["top"], tilted, floor_offset=self.floor_offset[level])
                except SlideRecovered as error:
                    # recover_press_slide already lifted out to SAFE and opened the gripper; item remains in this drawer.
                    raise ItemMotionError(f"누르고 끌기 중단: {error}", "FAILED_UNCHANGED", drawer_safe=True) from error
                except Exception as error:
                    raise ItemMotionError(f"누르고 끌기 중단: {error}", "UNKNOWN") from error
                touched = True
            tray, tray_z = self.prepare_tray()
            shape = space.ItemShape(label, plan["outline"], plan["opening"] / 10., plan["closing"], plan["width"])

            def place_pose(placement, lift=0.):
                angle = math.remainder(plan["angles"][0] + placement.rotation_deg, 360.)
                return [*placement.xy, tray_z + plan["hold_offset"] + m.place_gap_mm + lift, angle, 180., 0.]

            placement, why = space.plan_slot(tray, shape, accept=lambda p: all(
                m.pose_reachable(place_pose(p, lift)) for lift in (0., lab.PLACE_ABOVE_MM)))
            if placement is None:
                raise RuntimeError(f"{label}: 트레이에 놓을 자리가 없습니다: {why}")
            place = place_pose(placement)
            hover = [*place[:2], place[2] + lab.PLACE_ABOVE_MM, *place[3:]]
            if not all(m.pose_reachable(plan[key]) for key in ("pick", "lower_pick", "above")):
                raise RuntimeError(f"{label}: 서랍 안 집기 자세에 도달할 수 없습니다.")
            print(f"[반환 집기] {label} · 중심 ({plan['pick'][0]:.0f}, {plan['pick'][1]:.0f}) · 윗면 Z {plan['top']:.1f} mm · "
                  f"기존 목표 Z {plan['pick'][2]:.1f} mm → 목표 Z {plan['lower_pick'][2]:.1f} mm · "
                  f"파지 위치의 계산 바닥 Z {plan['bottom']:.1f} mm · 벌림 {plan['opening'] / 10.:.1f} mm", flush=True)
            print(f"[반환 집기 위치] 닫힘 방향 {plan['closing'] % 180.:.1f}° · 폭 {plan['width']:.1f} mm · 윤곽 면적 중심에서 "
                  f"양끝 중점까지 {plan['centroid_to_mid_mm']:+.1f} mm 옮겼고 고정 보정 {GRASP_LATERAL_SHIFT_MM:+.1f} mm "
                  f"→ 손가락 양쪽 여유 {(plan['opening'] / 10. - plan['width']) / 2.:.1f} mm 씩", flush=True)
            m.robot.move_camera_view(m.robot.tcp()[0], plan["above"])
            m.open_for_item(plan["opening"], label)
            time.sleep(1.)
            try:
                self.lower_for_grasp(plan)
            except Exception as error:
                # lower_for_grasp retracts straight to plan["above"] before the fingers ever close on the item.
                raise ItemMotionError(str(error), "FAILED_UNCHANGED") from error
            touched = True
            m.grip_item(label)
            m.line(plan["above"])
            m.joint("서랍 Safe Point", lab.SAFE)
            m.taught("tray_scan")
            m.robot.move_camera_view(m.robot.tcp()[0], hover)
            m.line([*place[:2], place[2] + lab.PLACE_HOVER_MM, *place[3:]], speed=35.)
            m.lower_to_place(place)
            time.sleep(lab.PLACE_SETTLE_SECONDS)
            m.robot.gripper(str(plan["opening"]))
            time.sleep(lab.PLACE_SETTLE_SECONDS)
            m.line(hover)
            m.robot.gripper(str(lab.RG2_IDLE_OPENING))
            m.taught("tray_scan")
            # scanned = self.vision.scan_items(m.robot, self.calibration, finger_opening_mm=lab.RG2_IDLE_OPENING / 10.,
            #                                  max_base_z_mm=lab.tray_ceiling(m.teaching))
            scanned = self.vision.scan_items(m.robot, self.calibration, finger_opening_mm=lab.RG2_IDLE_OPENING / 10.,
                                             max_base_z_mm=lab.tray_ceiling(m.teaching),
                                             require_axis=False)  # 놓은 뒤 확인: 트레이 위에 있으면 된다(방향 검사 안 함)
            seen = [d for d in scanned if d.label == label and math.dist(d.xyz[:2], place[:2]) <= TRAY_CONFIRM_MM]
            if len(seen) != 1:
                raise RuntimeError(f"{label}: 트레이에 놓은 물품을 다시 확인하지 못했습니다.")
            self.mark_tray(tray, placement, label, plan["top"] - plan["bottom"], seen[0], scanned)
            print(f"[반환] {label} 을(를) 트레이에 놓았습니다.", flush=True)
        except ItemMotionError as error:
            if touched and error.outcome == "FAILED_UNCHANGED":
                raise ItemMotionError(str(error), "UNKNOWN") from error
            raise
        except Exception as error:
            raise ItemMotionError(str(error), "UNKNOWN" if touched else "FAILED_UNCHANGED") from error

    @staticmethod
    def mark_tray(tray, placement, label, height_mm, found, scanned):
        """Block on the tray map where the item REALLY lies, from the confirmation scan right after placing it.

        The planned polygon alone was not enough: the item sits in the fingers a little off the planned grasp point
        (only the closing direction is centred) and the drawer outline is its smaller top face, so the next item was
        put partly on top of it. Every other item seen in the same scan is blocked where it is now too (one that
        rolled after its release). Without a usable outline the planned polygon is kept.
        """
        planned = np.asarray(placement.xy, dtype=float)
        actual = np.asarray(found.xyz[:2], dtype=float)
        shift = actual - planned
        if len(found.footprint) >= 3:
            tray.add_item(np.asarray(found.footprint, dtype=float) + actual, label, height_mm)
            source = "스캔한 실제 윤곽"
        else:
            tray.add_item(placement.polygon, label, height_mm)
            source = "계획 윤곽(스캔 윤곽 없음)"
        others = 0
        for item in scanned:
            if item is not found and len(item.footprint) >= 3:
                tray.add_item(np.asarray(item.footprint, dtype=float) + np.asarray(item.xyz[:2], dtype=float))
                others += 1
        print(f"[반환 트레이] {label}: 계획 ({planned[0]:.0f}, {planned[1]:.0f}) → 실제 ({actual[0]:.0f}, {actual[1]:.0f}) "
              f"[{shift[0]:+.0f}, {shift[1]:+.0f}] mm · 지도에 {source}, 다른 물품 {others}개도 지금 위치로 표시", flush=True)

    def refine_pick(self, level, occupancy, index, plan):
        """Exact centre with the check-in item scan (scan_items), taken from the drawer observation pose itself.

        Check-in scans the tray from one fixed pose; here the arm stays where the drawer was just observed (looking
        straight down). The drawer-wide observation decides which item and whether the fingers have room; the centre
        and width come from scan_items: mask centre + median depth, footprint on the item's top.

        Returns (refined plan, None) or (refined plan, why the fingers have no room there): a few millimetres of
        correction can turn a borderline "room" into "a finger hits the wall"; the caller then tries another axis
        or presses and drags, like after the drawer-wide look. A missing item or a large jump still stops here.
        """
        import lab_drawer_space as space
        import lab_entry as lab
        from lab_entry_vision import LabVisionError

        m, floor, obj = self.motion, self.floors[level], occupancy.objects[index]
        robot = m.robot
        try:
            raw_seen = lab.scan_with_retries(self.vision, robot, self.calibration, require_axis=False)
        except LabVisionError as error:
            if "안정되지 않았습니다" in str(error):
                print(f"[반환 정밀 위치 생략] {obj.label}: {error} → 서랍 관측 결과로 바로 집습니다.", flush=True)
                return plan, None
            raise
        seen = [d for d in raw_seen
                if d.label == obj.label and math.dist(d.xyz[:2], plan["center"]) <= REFINE_MATCH_MM and len(d.footprint) >= 3]
        if len(seen) != 1:
            raise ItemMotionError(f"{obj.label}: 물품 스캔에서 물품을 {len(seen)}개 찾았습니다(1개여야 함).",
                                  "FAILED_UNCHANGED")
        found = seen[0]
        center = np.asarray(found.xyz[:2], dtype=float)
        close = space.DrawerObject(obj.label, np.asarray(found.footprint, dtype=float) + center, obj.height_mm, None, center)
        keep_axis = bool(plan.get("keep_axis"))
        if obj.label in SHORT_AXIS_LABELS:
            short_axis = 90. - space.long_axis_to_x(close.polygon)
            if keep_axis and abs(math.remainder(plan["closing"] - short_axis, 180.)) > SIDE_ALT_TOLERANCE_DEG:
                short_refined = drawer_pick(floor, close, m.teaching, self.correction, label=obj.label,
                                            floor_offset=self.floor_offset[level], closing_deg=None)
                return short_refined, "정밀 윤곽의 짧은 축과 달라 긴 축 파지를 거부합니다"
            closing_deg = plan["closing"] if keep_axis else None
        else:
            closing_deg = plan["closing"]
        refined = drawer_pick(floor, close, m.teaching, self.correction, label=obj.label,
                              floor_offset=self.floor_offset[level], closing_deg=closing_deg)
        shift = np.subtract(refined["center"], plan["center"])
        print(f"[반환 정밀 위치] {obj.label}: 서랍 관측 자세에서 물품 스캔 → 중심 "
              f"({shift[0]:+.1f}, {shift[1]:+.1f}) mm 보정, 폭 {plan['width']:.1f} → {refined['width']:.1f} mm", flush=True)
        if float(np.linalg.norm(shift)) > REFINE_MAX_SHIFT_MM:
            raise ItemMotionError(f"{obj.label}: 다시 본 위치가 {np.linalg.norm(shift):.0f} mm 달라 집지 않습니다.", "FAILED_UNCHANGED")
        reason = space.grasp_clearance(occupancy, index, refined["opening"] / 10., refined["closing"], refined["width"],
                                       center=refined["center"])
        return refined, reason  # reason: no room for the fingers at the refined position -> the caller recovers

    def lower_for_grasp(self, plan):
        from lab_entry import PRESS_SPEED_MM_S
        from lab_push_force import ForceMonitor, MoveStoppedShort, PushForceExceeded

        motion = self.motion
        monitor = ForceMonitor(FLOOR_PROBE_FORCE_N / 0.7)
        motion.line(plan["pick"], speed=25.)
        # Baseline at the pick pose itself: the controller's force estimate (from joint torques) shifts by a few newtons
        # with the arm posture, and taking it 80 mm higher stopped a 1F pick at exactly 3 N with nothing touched.
        motion.calibrate_force(monitor)
        try:
            motion.guarded_line(plan["lower_pick"], speed=PRESS_SPEED_MM_S, monitor=monitor)
        except (PushForceExceeded, MoveStoppedShort):
            # The fingers already passed the normal pick depth beside the item: a touch now is the floor (it is higher
            # here than the fixed offset assumed). Like check-in, grip where it touched, just lifted off the floor.
            # A touch here is usually a finger landing on the item's edge (pick point off-centre), not the floor:
            # gripping now could squeeze the item's edge or tilt it. Back off and report.
            current, _ = motion.robot.tcp()
            print(f"[반환 집기 중단] 추가 하강 중 Z {current[2]:.1f} mm에서 닿음(수직 외력 {monitor.peak_z:.1f} N, "
                  f"목표 Z {plan['lower_pick'][2]:.1f} mm). 손가락이 물품 가장자리에 닿은 것으로 보고 위로 빠집니다.", flush=True)
            motion.line(plan["above"])
            raise RuntimeError("추가 하강 중 손가락이 물품(또는 바닥)에 닿았습니다. 집는 중심이 어긋났을 수 있습니다.")

    # ------------------------------------------------------------------ access card
    def return_card(self, user, label):
        """Card holder -> tray: vision grasp point (checked against the taught pose), pull out along the card."""
        import lab_drawer_space as space
        import lab_entry as lab

        m, touched = self.motion, False
        try:
            slot = self.holder.slot(user)
            tray, tray_z = self.prepare_tray()
            m.joint("카드 꽂이 관측 자세", list(self.holder.view.posj))
            time.sleep(lab.DRAWER_OBSERVE_SETTLE_SECONDS)
            target = self.vision.card_target(m.robot, self.calibration, label)
            taught = np.asarray(slot.pick.posx[:2], dtype=float)
            offset = float(np.linalg.norm(np.asarray(target.edge[:2], dtype=float) - taught))
            print(f"[카드 회수] 카드 윗변 {np.round(target.edge, 1).tolist()} · 교시한 잡기 자세와 XY {offset:.1f} mm 차이", flush=True)
            if offset > CARD_TAUGHT_TOLERANCE_MM:
                raise RuntimeError(f"카드 위치가 교시한 {slot.name} 꽂이와 {offset:.0f} mm 다릅니다"
                                   f"(허용 {CARD_TAUGHT_TOLERANCE_MM:g} mm). 다른 칸이거나 잘못 본 것일 수 있어 집지 않습니다.")
            shape = card_tray_shape()
            placement, why = space.plan_slot(tray, shape)
            if placement is None:
                raise RuntimeError("트레이에 카드를 눕힐 자리가 없습니다: " + why)
            view, _ = m.robot.tcp()
            touched = True
            m.grab_card(m.robot, view, target, lift_mm=lab.CARD_PULL_MM)
            # straight from where the pull ended to above the tray: no separate turn to vertical next to the holder
            # (card_to_tray's MoveJ reaches its vertical release pose on the way)
            m.card_to_tray(placement.xy, placement.rotation_deg, tray_z, via_tray_scan=False)
            tray.add_item(placement.polygon, "access_card", 2.)
            print(f"[카드 회수] {slot.name} 출입증을 트레이에 놓았습니다.", flush=True)
        except Exception as error:
            raise ItemMotionError(str(error), "UNKNOWN" if touched else "FAILED_UNCHANGED") from error


# ----------------------------------------------------------------------------- task
def _clear_stale_pending(storage):
    """Clear any leftover departure_pending marker so a new cycle is never bricked by a prior failure."""
    try:
        storage.require_no_pending_departure()
        return
    except Exception as error:  # noqa: BLE001
        print(f"[반환 복구] 이전 미완료 반환 표시를 정리하고 새 사이클을 진행합니다: {error}", flush=True)
    db_path = getattr(storage, "db_path", None)
    if db_path is not None:
        import sqlite3
        from pathlib import Path
        path = Path(db_path)
        if path.exists():
            with sqlite3.connect(path) as conn:
                tasks = [r[0] for r in conn.execute("SELECT task_id FROM lab_departure_pending")]
            for t_id in tasks:
                storage.clear_departure_pending(t_id)
            return
    pending = getattr(storage, "pending", None)
    if isinstance(pending, dict):
        for t_id in list(pending):
            storage.clear_departure_pending(t_id)


def _retreat_motion(motion, floor=None):
    retreat = getattr(motion, "retreat_to_safe", None)
    if callable(retreat):
        try:
            retreat(floor)
        except Exception as error:  # noqa: BLE001
            print(f"[반환 복구] 안전 자세 복귀 실패: {error}", flush=True)


def _close_open_drawer(motion, level, floors, *, chain_next=False):
    try:
        motion.drawer(level, False, chain_next=chain_next)
    except TypeError:
        motion.drawer(level, False)
    except Exception as error:  # noqa: BLE001
        print(f"[반환 복구] {level}층 서랍 닫기 재시도: {error}", flush=True)
        recover = getattr(motion, "recover_open_drawer", None)
        if callable(recover):
            recover(floors)


def run_departure(storage, session, intent, dialog, motion, vision, calibration, floors, *, correction, holder=None):
    """Choose -> return belongings level by level -> (CHECK_OUT) card -> record attendance.

    Resilient mode: when any item or card fails, recover the arm and close open drawers, complete
    every other feasible item/card, announce the failed items via TTS, and return cleanly so the
    caller can return to the waiting pose and accept the next wake-word cycle.
    """
    from lockerbot_return_selection.selection import ReturnRequest
    from lockerbot_return_selection.storage_adapter import select_from_storage
    import lab_entry as lab

    if intent not in ("GO_OUT", "CHECK_OUT", "RETRIEVE_ITEMS"):
        raise ValueError("외출, 퇴근, 또는 물품 반환만 처리합니다.")
    motion.last_failures = ()
    storage.initialize_departure()
    _clear_stale_pending(storage)
    records = storage.list_items(session.user_id)
    belongings = [r for r in records if r["kind"] == "BELONGING" and r["status"] == "STORED"]
    unknown_belongings = [r for r in records if r["kind"] == "BELONGING" and r["status"] == "UNKNOWN"]
    by_label = {(r["name"] if r["name"] in lab.ITEMS else r["item_id"]): r["item_id"] for r in belongings}
    unknown_by_label = {(r["name"] if r["name"] in lab.ITEMS else r["item_id"]): r["item_id"] for r in unknown_belongings}
    chosen, missing = requested_items(intent, getattr(dialog, "last_task", None), by_label)
    pre_failures = []
    still_missing = []
    for m_label in missing:
        if m_label in unknown_by_label:
            pre_failures.append(m_label)
        else:
            still_missing.append(m_label)
    if intent == "CHECK_OUT":
        task_info = getattr(dialog, "last_task", None) or {}
        parsed_exc = {VOICE_IDS.get(i, i) for i in (task_info.get("parsed") or {}).get("exclude", [])}
        for u_label in unknown_by_label:
            if u_label not in parsed_exc and u_label not in pre_failures:
                pre_failures.append(u_label)
    task_info = getattr(dialog, "last_task", None) or {}
    parsed_inc = (task_info.get("parsed") or {}).get("include") or []
    badge_requested = "badge" in parsed_inc
    if badge_requested and intent in ("GO_OUT", "RETRIEVE_ITEMS"):
        dialog.say("출입증은 퇴근할 때 돌려드릴게요.")
    if still_missing:
        dialog.say(f"{', '.join(ITEM_NAMES.get(m, m) for m in still_missing)}은 보관 중이 아니에요.")
    selected = [by_label[label] for label in chosen]
    if intent in ("GO_OUT", "RETRIEVE_ITEMS") and not selected:
        if pre_failures:
            failed_spoken = ", ".join(ITEM_NAMES.get(f, f) for f in pre_failures)
            dialog.say(f"{with_object_particle(failed_spoken)} 가져오지 못했어요.")
            motion.last_failures = tuple(pre_failures)
            return None
        if intent == "GO_OUT":
            dialog.say("출입증은 계속 보관할게요. 다녀오세요.")
            storage.record_attendance(session.user_id, intent, event_id=str(uuid4()), occurred_at=now())
        elif not still_missing and not badge_requested:
            dialog.say("현재 반환할 수 있는 물품이 없어요.")
        return None

    card_rows = [r for r in records if r["kind"] == "ACCESS_CARD"]
    stored_cards = [r for r in card_rows if r["status"] == "STORED"]
    card_already_returned = bool(card_rows) and not stored_cards and all(
        r["status"] in ("ON_TRAY", "WITH_USER") for r in card_rows
    )
    plan_intent = intent
    if intent == "CHECK_OUT" and len(stored_cards) != 1:
        plan_intent = "GO_OUT"  # select remaining STORED belongings without blocking on non-STORED card
        if not card_already_returned:
            pre_failures.append("출입증")
        if not selected:
            if card_already_returned and not pre_failures:
                storage.record_attendance(session.user_id, intent, event_id=str(uuid4()), occurred_at=now())
                dialog.say("트레이에 꺼내 두었어요. 가져가 주세요.")
            else:
                failed_spoken = ", ".join(ITEM_NAMES.get(f, f) for f in pre_failures)
                dialog.say(f"{with_object_particle(failed_spoken)} 가져오지 못했어요.")
                motion.last_failures = tuple(pre_failures)
            return None

    task_id = str(uuid4())
    excluded_ids = tuple(
        r["item_id"] for r in (*belongings, *unknown_belongings) if r["item_id"] not in selected
    )
    request = ReturnRequest(session.session_id, task_id, plan_intent, tuple(selected), excluded_ids)
    plan = select_from_storage(storage, request, session, now=now())
    if plan.issues and not plan.targets:
        failed_spoken = ", ".join(ITEM_NAMES.get(f, f) for f in (pre_failures or chosen or ["물품"]))
        dialog.say(f"{with_object_particle(failed_spoken)} 가져오지 못했어요.")
        motion.last_failures = tuple(pre_failures or chosen or ("물품",))
        return plan
    targets = [item for item in plan.targets if item.kind == "BELONGING"]
    cards = [item for item in plan.targets if item.kind == "ACCESS_CARD"]
    grouped = {}
    for item in targets:
        level = drawer_level(item.location)
        label = item.name if item.name in lab.ITEMS else item.item_id
        if level is None or level not in floors or label not in lab.ITEMS:
            print(f"[반환 제외] {item.item_id}: 보관 위치({item.location})나 인식 클래스를 확인해야 합니다.", flush=True)
            pre_failures.append(label)
            continue
        grouped.setdefault(level, []).append((item, label))

    names = ITEM_NAMES
    spoken = ", ".join(names.get(label, label) for items in grouped.values() for _, label in items)
    if spoken or cards:
        dialog.say(f"{spoken}{'과 출입증' if spoken and cards else '출입증' if cards else ''}을 트레이에 꺼내 드릴게요.")
    departure = Departure(motion, vision, calibration, floors, correction=correction, holder=holder)
    panel = getattr(motion, "web_panel", None)  # 태블릿 작업 화면 단계(scan -> drawer_open/store/drawer_close -> badge)
    failures = list(pre_failures)
    succeeded = 0

    def record(item, error, location):
        try:
            storage.record_item_result(session.user_id, item.item_id, "RETURN",
                                       outcome="SUCCESS" if error is None else error.outcome,
                                       target_location=location, event_id=str(uuid4()), occurred_at=now(),
                                       expected_updated_at=item.updated_at,
                                       reason="" if error is None else str(error))
        except Exception as db_error:  # noqa: BLE001
            print(f"[반환 DB 기록 실패] {item.item_id}: {db_error}", flush=True)

    try:
        if panel is not None:
            panel.update(step="scan")
        departure.prepare_tray()  # one tray scan before any drawer is opened
    except Exception as error:  # noqa: BLE001
        print(f"[반환 트레이 준비 실패] {error}", flush=True)
        for items in grouped.values():
            for item, label in items:
                record(item, ItemMotionError(str(error), "FAILED_UNCHANGED"), "tray:1")
                failures.append(label)
        for card in cards:
            record(card, ItemMotionError(str(error), "FAILED_UNCHANGED"), "tray:1")
            failures.append("출입증")
        _retreat_motion(motion)
        unique_failures = list(dict.fromkeys(failures))
        motion.last_failures = tuple(unique_failures)
        failed_spoken = ", ".join(names.get(f, f) for f in unique_failures) or "물품"
        dialog.say(f"{with_object_particle(failed_spoken)} 가져오지 못했어요.")
        return plan

    storage.set_departure_pending(task_id, session.user_id, f"{intent} 반환 진행 중")
    try:
        levels = sorted(grouped)
        for position, level in enumerate(levels):
            drawer_opened = False
            try:
                motion.drawer(level, True)
                drawer_opened = True
            except Exception as error:  # noqa: BLE001
                print(f"[반환 실패] {level}층 서랍 열기 실패: {error}", flush=True)
                for item, label in grouped[level]:
                    record(item, ItemMotionError(str(error), "FAILED_UNCHANGED"), "tray:1")
                    failures.append(label)
                _retreat_motion(motion, floors.get(level))
                continue
            drawer_closed = False
            try:
                pending = list(grouped[level])
                deferred = []
                while pending:
                    item, label = pending.pop(0)
                    try:
                        departure.return_item(level, label)
                        record(item, None, "tray:1")
                        succeeded += 1
                        pending.extend((blocked_item, blocked_label) for blocked_item, blocked_label, _ in deferred)
                        deferred.clear()
                    except GraspSpaceUnavailable as error:
                        deferred.append((item, label, error))
                    except Exception as error:  # noqa: BLE001
                        item_err = error if isinstance(error, ItemMotionError) else ItemMotionError(str(error), "UNKNOWN")
                        print(f"[반환 실패] {label}: {item_err} ({item_err.outcome})", flush=True)
                        record(item, item_err, "tray:1")
                        failures.append(label)
                        if not getattr(item_err, "drawer_safe", False):
                            _retreat_motion(motion, floors.get(level))
                for item, label, error in deferred:
                    print(f"[반환 실패] {label}: {error} ({error.outcome})", flush=True)
                    record(item, error, "tray:1")
                    failures.append(label)
                _close_open_drawer(motion, level, floors, chain_next=position < len(levels) - 1)
                drawer_closed = True
            finally:
                if drawer_opened and not drawer_closed:
                    _retreat_motion(motion, floors.get(level))
                    _close_open_drawer(motion, level, floors, chain_next=False)
        if intent == "CHECK_OUT" and cards:
            if panel is not None:
                panel.update(step="badge", active_level=None)
            if holder is None:
                record(cards[0], ItemMotionError("카드 꽂이 교시 좌표 없음", "FAILED_UNCHANGED"), "tray:1")
                failures.append("출입증")
            else:
                try:
                    departure.return_card(session.user_id, cards[0].item_id)
                    record(cards[0], None, "tray:1")
                    succeeded += 1
                except Exception as error:  # noqa: BLE001
                    card_err = error if isinstance(error, ItemMotionError) else ItemMotionError(str(error), "UNKNOWN")
                    record(cards[0], card_err, "tray:1")
                    failures.append("출입증")
                    print(f"[반환 실패] 출입증: {card_err}", flush=True)
                    _retreat_motion(motion)
    finally:
        storage.clear_departure_pending(task_id)

    unique_failures = list(dict.fromkeys(failures))
    motion.last_failures = tuple(unique_failures)
    if unique_failures:
        failed_spoken = ", ".join(names.get(f, f) for f in unique_failures)
        prefix = "완료된 물품은 트레이에 꺼내 두었어요. " if succeeded > 0 else ""
        dialog.say(f"{prefix}{with_object_particle(failed_spoken)} 가져오지 못했어요.")
        return plan
    if intent != "RETRIEVE_ITEMS":
        storage.record_attendance(session.user_id, intent, event_id=str(uuid4()), occurred_at=now())
    dialog.say("트레이에 꺼내 두었어요. 가져가 주세요.")
    return plan
