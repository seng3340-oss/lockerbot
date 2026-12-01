"""ROS 없이 돌아가는 perception 판단 로직.

perception_node.py 는 이 파일의 함수를 불러서 ROS 메시지로 바꾸기만 합니다.
그래서 이 파일은 rclpy 없이 pytest 로 바로 확인할 수 있어요 (test/test_core.py).

좌표: 카메라 컬러 광학 좌표계 (X 오른쪽, Y 아래, Z 앞), 단위 m.
로봇 베이스 좌표 변환(hand-eye)은 여기서 하지 않고 TF/로봇 실행부에서 합니다.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Iterable

import numpy as np


# ---------------------------------------------------------------------------
# OperationStatus 코드 (lockerbot_interfaces/msg/OperationStatus.msg 와 같은 값)
# ---------------------------------------------------------------------------
class Code:
    OK = 0
    INVALID_REQUEST = 1
    BUSY = 2
    SESSION_EXPIRED = 3
    QUESTION_EXPIRED = 4
    NOT_RECOGNIZED = 5
    IDENTITY_MISMATCH = 6
    NOT_FOUND = 7
    POSE_INVALID = 8
    TIMEOUT = 9
    CANCELLED = 10
    PARTIAL_FAILURE = 11
    EXECUTION_FAILED = 12
    STATE_UNKNOWN = 13


DETECT_MODES = ("BADGE_GRASP", "SCAN_TRAY", "FIND_ITEMS")
IDENTIFY_MODES = ("FACE", "BADGE_OWNER")

CARD_SIZE_M = (0.086, 0.054)


# ---------------------------------------------------------------------------
# 결과 자료형
# ---------------------------------------------------------------------------
@dataclass
class Detection:
    """DetectedItem 한 개에 대응. item_id 는 여기서 정하지 않고 associate_targets 에서 채웁니다."""
    detection_id: str
    label: str
    confidence: float
    position: tuple | None            # (x, y, z) m, 카메라 기준
    orientation: tuple | None         # (x, y, z, w) 단위 쿼터니언
    pose_valid: bool
    occluded: bool
    observed_at: float                # UTC unix 초
    box: list = field(default_factory=list)
    depth_m: float | None = None
    item_id: str = ""
    reason: str = ""                  # pose_valid=False 이유 (로그/메시지용)


@dataclass
class DetectOutcome:
    code: int
    message: str
    items: list[Detection] = field(default_factory=list)
    missing_item_ids: list[str] = field(default_factory=list)

    @property
    def success(self):
        return self.code == Code.OK


@dataclass
class IdentifyOutcome:
    code: int
    message: str
    user_id: str = ""
    display_name: str = ""
    confidence: float = 0.0
    observed_at: float = 0.0

    @property
    def success(self):
        return self.code == Code.OK


@dataclass
class FaceHit:
    """얼굴 인식기 한 프레임 결과 (가장 큰 얼굴 하나)."""
    name: str            # 얼굴 DB 이름, 모르면 "Unknown"
    score: float         # 최고 코사인 유사도
    bbox: list


# ---------------------------------------------------------------------------
# Goal 검사 (접수 전에 거절할 것들)
# ---------------------------------------------------------------------------
def duration_to_sec(sec: int, nanosec: int) -> float:
    return float(sec) + float(nanosec) * 1e-9


def validate_detect_goal(mode, session_id, task_id, location_id, target_item_ids, timeout_s):
    """문제 없으면 "" , 있으면 거절 이유."""
    if mode not in DETECT_MODES:
        return f"알 수 없는 mode '{mode}' (허용: {', '.join(DETECT_MODES)})"
    if not session_id or not task_id:
        return "session_id, task_id 가 비어 있습니다"
    if not (timeout_s > 0) or not math.isfinite(timeout_s):
        return "timeout 은 0보다 커야 합니다"
    targets = list(target_item_ids)
    if mode == "FIND_ITEMS":
        if not targets:
            return "FIND_ITEMS 에는 target_item_ids 가 필요합니다"
        if any(not t for t in targets):
            return "target_item_ids 에 빈 ID 가 있습니다"
        if len(set(targets)) != len(targets):
            return "target_item_ids 에 중복 ID 가 있습니다"
    elif targets:
        return f"{mode} 에서는 target_item_ids 를 비워야 합니다"
    if mode in ("SCAN_TRAY", "FIND_ITEMS") and not location_id:
        return f"{mode} 에는 location_id 가 필요합니다"
    return ""


def validate_identify_goal(mode, session_id, timeout_s):
    if mode not in IDENTIFY_MODES:
        return f"알 수 없는 mode '{mode}' (허용: {', '.join(IDENTIFY_MODES)})"
    if not session_id:
        return "session_id 가 비어 있습니다"
    if not (timeout_s > 0) or not math.isfinite(timeout_s):
        return "timeout 은 0보다 커야 합니다"
    return ""


# ---------------------------------------------------------------------------
# 자세 계산
# ---------------------------------------------------------------------------
def rotation_to_quaternion(R: np.ndarray) -> tuple:
    """3x3 회전행렬 → (x, y, z, w)."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x = 0.25 * s, (m[2, 1] - m[1, 2]) / s
        y, z = (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x = (m[2, 1] - m[1, 2]) / s, 0.25 * s
        y, z = (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s
        y, z = 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s
        y, z = (m[1, 2] + m[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w], dtype=float)
    q /= np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return tuple(float(v) for v in q)


def grasp_orientation(normal, angle_deg) -> tuple:
    """
    집기 자세 회전 (카메라 좌표계 기준).
      z축 = 접근 방향 = 카드 평면 법선의 반대 (카메라 → 카드 안쪽)
      x축 = 카드 긴 변 방향 (화면 회전각 angle_deg 를 평면에 투영)
      y축 = z × x
    normal 은 analyze_mask 처럼 카메라 쪽(-Z)을 향하는 단위 벡터.
    """
    n = np.asarray(normal, dtype=float)
    n = n / (np.linalg.norm(n) + 1e-12)
    z = -n
    a = math.radians(angle_deg)
    d = np.array([math.cos(a), math.sin(a), 0.0])
    x = d - np.dot(d, z) * z
    if np.linalg.norm(x) < 1e-6:                 # 거의 옆으로 선 카드
        x = np.array([1.0, 0.0, 0.0]) - z[0] * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return rotation_to_quaternion(np.stack([x, y, z], axis=1))


@dataclass
class PoseRules:
    """BADGE_GRASP 집기 자세가 믿을 만한지 판단하는 기준 (ROS 파라미터로 바꿈)."""
    min_valid_depth_ratio: float = 0.5
    max_tilt_deg: float = 35.0
    size_tol: float = 0.35            # 카드 실제 크기 대비 ±35%
    min_depth_m: float = 0.15
    max_depth_m: float = 1.0
    min_fill_ratio: float = 0.85      # 마스크 넓이 / 회전 사각형 넓이. 낮으면 가려진 것으로 봄


def fill_ratio(info) -> float:
    long_px, short_px = info.size_px
    rect_area = max(1.0, float(long_px) * float(short_px))
    return float(info.area_px) / rect_area


def card_pose_check(info, rules: PoseRules) -> str:
    """문제 없으면 "", 있으면 이유. info 는 vendor.card_seg.CardInfo."""
    if info.xyz_m is None or info.depth_m is None:
        return "깊이를 재지 못함"
    if not all(math.isfinite(v) for v in info.xyz_m):
        return "좌표가 유한하지 않음"
    if not (rules.min_depth_m <= info.depth_m <= rules.max_depth_m):
        return f"거리 {info.depth_m:.2f}m 가 허용 범위 밖"
    if info.valid_depth_ratio is not None and info.valid_depth_ratio < rules.min_valid_depth_ratio:
        return f"유효 깊이 비율 {info.valid_depth_ratio:.2f} 낮음 (반사?)"
    if info.normal is None or info.tilt_deg is None:
        return "평면 기울기를 구하지 못함"
    if info.tilt_deg > rules.max_tilt_deg:
        return f"기울기 {info.tilt_deg:.0f}° 가 너무 큼"
    if info.size_m is not None:
        lo, hi = 1 - rules.size_tol, 1 + rules.size_tol
        L, S = info.size_m
        if not (lo * CARD_SIZE_M[0] <= L <= hi * CARD_SIZE_M[0] and lo * CARD_SIZE_M[1] <= S <= hi * CARD_SIZE_M[1]):
            return f"크기 {L*1000:.0f}x{S*1000:.0f}mm 가 카드(86x54mm)와 다름"
    return ""


def badge_edge_geometry(info, intr) -> dict:
    """세그 카드의 사각형을 추정 평면에 투영한 카메라 기준 기하 (단위 m).

    BADGE_GRASP의 중심 좌표는 그대로 유지합니다. 끝을 잡는 실행부는 이 공통
    기하에서 양쪽 짧은 변 중점을 선택한 뒤 hand-eye 변환을 수행합니다.
    """
    if intr is None or info.xyz_m is None or info.normal is None:
        raise ValueError("카드 끝점 계산에는 깊이, 내부 파라미터와 평면 법선이 필요합니다")
    pixels = np.asarray(info.rect_pts, dtype=float)
    normal = np.asarray(info.normal, dtype=float)
    center = np.asarray(info.extra.get("plane_center_m", info.xyz_m), dtype=float)
    if (pixels.shape != (4, 2) or normal.shape != (3,) or center.shape != (3,)
            or not all(np.isfinite(v).all() for v in (pixels, normal, center))
            or not all(math.isfinite(v) for v in (intr.fx, intr.fy, intr.ppx, intr.ppy))
            or intr.fx <= 0 or intr.fy <= 0 or np.linalg.norm(normal) < 1e-9):
        raise ValueError("카드 기하 또는 카메라 내부 파라미터가 유효하지 않습니다")
    normal /= np.linalg.norm(normal)
    rays = np.column_stack(((pixels[:, 0] - intr.ppx) / intr.fx,
                            (pixels[:, 1] - intr.ppy) / intr.fy, np.ones(4)))
    denominator = rays @ normal
    if np.any(np.abs(denominator) < 1e-6):
        raise ValueError("카드 평면과 시선이 거의 평행해 끝점을 계산할 수 없습니다")
    corners = rays * (float(center @ normal) / denominator)[:, None]
    if not np.isfinite(corners).all() or np.any(corners[:, 2] <= 0):
        raise ValueError("카드 끝점이 카메라 앞의 유효한 좌표가 아닙니다")
    lengths = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    if np.min(lengths) < 1e-6:
        raise ValueError("카드 사각형의 변 길이가 유효하지 않습니다")
    first = 0 if lengths[0] + lengths[2] < lengths[1] + lengths[3] else 1
    ends = np.array([(corners[first] + corners[(first + 1) % 4]) / 2,
                     (corners[(first + 2) % 4] + corners[(first + 3) % 4]) / 2])
    axis = ends[1] - ends[0]
    if np.linalg.norm(axis) < 1e-6:
        raise ValueError("카드 긴 축을 계산할 수 없습니다")
    return {"center_m": corners.mean(axis=0), "corners_m": corners,
            "short_edge_midpoints_m": ends, "long_axis": axis / np.linalg.norm(axis),
            "normal": normal}


def label_of(info) -> str:
    return str(info.extra.get("name", "unknown"))


def to_detection(info, observed_at: float, det_id: str, *, rules: PoseRules | None = None,
                 card: bool = False) -> Detection:
    """vendor.card_seg.CardInfo → Detection. card=True 면 카드 크기/기울기 검사까지 합니다."""
    reason = ""
    if card and rules is not None:
        reason = card_pose_check(info, rules)
    elif info.xyz_m is None:
        reason = "깊이를 재지 못함"
    elif info.normal is None:
        reason = "평면 기울기를 구하지 못함"
    position = tuple(float(v) for v in info.xyz_m) if info.xyz_m is not None else None
    orientation = grasp_orientation(info.normal, info.angle_deg) if info.normal is not None else None
    occluded = info.extra.get("merged_from", 1) > 1
    if card and rules is not None and fill_ratio(info) < rules.min_fill_ratio:
        occluded = True
    return Detection(
        detection_id=det_id, label=label_of(info), confidence=float(info.conf),
        position=position, orientation=orientation,
        pose_valid=(reason == "" and position is not None and orientation is not None),
        occluded=bool(occluded), observed_at=observed_at, box=list(info.box_xyxy),
        depth_m=info.depth_m, reason=reason)


def box_intersection(a, b) -> float:
    w = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    return w * h


def mark_occlusions(dets: list[Detection], overlap_ratio=0.15, depth_gap_m=0.01):
    """다른 물체가 박스를 일정 비율 이상 덮고 더 가까이(카메라 쪽) 있으면 occluded=True."""
    for d in dets:
        area = max(1.0, (d.box[2] - d.box[0]) * (d.box[3] - d.box[1])) if d.box else 1.0
        for o in dets:
            if o is d or not d.box or not o.box:
                continue
            if box_intersection(d.box, o.box) / area < overlap_ratio:
                continue
            if d.depth_m is not None and o.depth_m is not None and o.depth_m + depth_gap_m < d.depth_m:
                d.occluded = True
    return dets


# ---------------------------------------------------------------------------
# FIND_ITEMS: DB 개별 물품 ID ↔ 검출 라벨 연결
# ---------------------------------------------------------------------------
def associate_targets(dets: list[Detection], target_item_ids, item_labels: dict):
    """
    item_labels: {item_id: 검출 라벨}. (DB item_id 를 검출 클래스명으로 쓰지 않기 위한 표)
    - 라벨이 같은 대상이 하나뿐이면, 그 라벨 검출 중 신뢰도 높은 것에 item_id 를 붙입니다.
    - 같은 라벨 대상이 여럿이면 영상만으로 개별 구분이 안 되므로, 검출 수가 충분하면
      누락으로 보지 않되 item_id 는 비워 둡니다 (작업관리자가 연결). 부족하면 전부 누락.
    반환: (missing_item_ids, notes)
    """
    notes = []
    missing = []
    by_label: dict[str, list[str]] = {}
    for tid in target_item_ids:
        label = item_labels.get(tid)
        if not label:
            missing.append(tid)
            notes.append(f"{tid}: 라벨 매핑 없음")
            continue
        by_label.setdefault(label, []).append(tid)
    for label, tids in by_label.items():
        cands = sorted((d for d in dets if d.label == label and not d.item_id), key=lambda d: -d.confidence)
        if len(tids) == 1:
            if cands:
                cands[0].item_id = tids[0]
            else:
                missing.append(tids[0])
        elif len(cands) >= len(tids):
            notes.append(f"{label}: 같은 종류 {len(tids)}개는 영상으로 개별 구분 불가, item_id 비움")
        else:
            missing.extend(tids)
            notes.append(f"{label}: {len(tids)}개 요청, {len(cands)}개 관측")
    order = {t: i for i, t in enumerate(target_item_ids)}
    missing.sort(key=lambda t: order[t])
    return missing, notes


def find_items_code(n_targets: int, n_missing: int) -> int:
    if n_missing == 0:
        return Code.OK
    if n_missing >= n_targets:
        return Code.NOT_FOUND
    return Code.PARTIAL_FAILURE


# ---------------------------------------------------------------------------
# 실행 루프 (ROS 노드가 콜백만 넣어서 부름)
# ---------------------------------------------------------------------------
class Cancelled(Exception):
    pass


@dataclass
class LoopCtx:
    """실행 루프가 ROS 쪽과 주고받는 콜백 묶음."""
    deadline: float                                  # time.monotonic() 기준
    is_cancelled: Callable[[], bool]
    feedback: Callable[[str, float, int, str], None]  # (stage, progress, detected_count, message)
    now: Callable[[], float] = time.time             # UTC 시각 (관측 시각용)

    def check(self):
        if self.is_cancelled():
            raise Cancelled()
        return time.monotonic() < self.deadline

    def progress(self, start, end_cap):
        total = max(1e-6, min(self.deadline, end_cap) - start)
        return float(min(1.0, max(0.0, (time.monotonic() - start) / total)))


@dataclass
class ScanRules:
    confirm_frames: int = 3          # 같은 물체가 이만큼 연속 잡혀야 인정
    scan_frames: int = 8             # SCAN_TRAY 에서 보는 프레임 수
    max_observe_s: float = 10.0      # timeout 이 길어도 이 이상은 안 봄


def run_badge_grasp(frames: Iterable, detect_cards, confirmer, ctx: LoopCtx, rules: PoseRules,
                    scan: ScanRules) -> DetectOutcome:
    """카드 세그 → 연속 확인 → 가장 확실한 카드 하나의 집기 자세."""
    start = time.monotonic()
    best_invalid: Detection | None = None
    n = 0
    for frame in frames:
        if not ctx.check():
            break
        if time.monotonic() - start > scan.max_observe_s:
            break
        n += 1
        cards = confirmer.update(detect_cards(frame))
        obs_t = ctx.now()
        dets = [to_detection(c, obs_t, f"badge-{n}-{i}", rules=rules, card=True) for i, c in enumerate(cards)]
        valid = [d for d in dets if d.pose_valid and not d.occluded]
        ctx.feedback("DETECTING_BADGE", ctx.progress(start, start + scan.max_observe_s), len(dets),
                     f"카드 {len(dets)}개 확인, 유효 자세 {len(valid)}개")
        if valid:
            best = max(valid, key=lambda d: d.confidence)
            return DetectOutcome(Code.OK, "", [best])
        if dets:
            best_invalid = max(dets, key=lambda d: d.confidence)
    if n == 0:
        return DetectOutcome(Code.TIMEOUT, "제한 시간 안에 카메라 영상을 받지 못했습니다")
    if best_invalid is not None:
        why = best_invalid.reason or ("가려짐" if best_invalid.occluded else "자세 불확실")
        return DetectOutcome(Code.POSE_INVALID, f"카드는 찾았지만 집기 자세가 유효하지 않습니다: {why}",
                             [best_invalid])
    return DetectOutcome(Code.NOT_FOUND, "제한 시간 안에 출입증 카드를 찾지 못했습니다")


def run_item_scan(frames: Iterable, detect_items, confirmer, ctx: LoopCtx, scan: ScanRules,
                  mode: str, target_item_ids=(), item_labels=None) -> DetectOutcome:
    """SCAN_TRAY / FIND_ITEMS 공통. 여러 프레임 연속 확인된 물체만 결과에 넣습니다."""
    item_labels = item_labels or {}
    unmapped = {t for t in target_item_ids if not item_labels.get(t)}
    start = time.monotonic()
    confirmed_dets: list[Detection] = []
    n = 0
    finished_window = False
    for frame in frames:
        if not ctx.check():
            break
        if time.monotonic() - start > scan.max_observe_s:
            finished_window = True
            break
        n += 1
        cards = confirmer.update(detect_items(frame))
        obs_t = ctx.now()
        confirmed_dets = mark_occlusions([to_detection(c, obs_t, f"det-{n}-{i}") for i, c in enumerate(cards)])
        stage = "SCANNING" if mode == "SCAN_TRAY" else "FINDING"
        ctx.feedback(stage, min(1.0, n / max(1, scan.scan_frames)) if mode == "SCAN_TRAY"
                     else ctx.progress(start, start + scan.max_observe_s),
                     len(confirmed_dets), f"{n}프레임째, 확인된 물체 {len(confirmed_dets)}개")
        if mode == "SCAN_TRAY" and n >= scan.scan_frames:
            finished_window = True
            break
        if mode == "FIND_ITEMS" and n >= scan.confirm_frames:
            # 대상이 다 보이면 일찍 끝냄
            trial = [Detection(**{**d.__dict__}) for d in confirmed_dets]
            missing, _ = associate_targets(trial, list(target_item_ids), item_labels)
            if set(missing) <= unmapped:      # 라벨 매핑이 없는 대상은 더 봐도 못 찾음
                finished_window = True
                break
    if n == 0:
        return DetectOutcome(Code.TIMEOUT, "제한 시간 안에 카메라 영상을 받지 못했습니다")
    if mode == "SCAN_TRAY":
        if not finished_window and n < scan.confirm_frames:
            return DetectOutcome(Code.TIMEOUT, f"관측 프레임 부족 ({n}개): 트레이 상태를 확정하지 못했습니다")
        return DetectOutcome(Code.OK, f"트레이 물체 {len(confirmed_dets)}개", confirmed_dets)
    missing, notes = associate_targets(confirmed_dets, list(target_item_ids), item_labels)
    code = find_items_code(len(target_item_ids), len(missing))
    msg = "" if code == Code.OK else f"찾지 못한 대상: {', '.join(missing)}"
    if notes:
        msg = (msg + " / " if msg else "") + "; ".join(notes)
    return DetectOutcome(code, msg, confirmed_dets, missing)


def run_face(frames: Iterable, recognize, ctx: LoopCtx, users_by_face: dict, confirm_frames: int,
             max_observe_s: float, on_frame=None) -> IdentifyOutcome:
    """
    recognize(frame) → FaceHit | None (가장 큰 얼굴).
    같은 등록자가 confirm_frames 프레임 연속 나와야 인정. users_by_face: {얼굴DB이름: (user_id, display_name)}
    """
    start = time.monotonic()
    streak_name, streak, scores = None, 0, []
    saw_face = saw_unknown = False
    unmapped = ""
    n = 0
    for frame in frames:
        if not ctx.check() or time.monotonic() - start > max_observe_s:
            break
        n += 1
        if on_frame is not None:
            on_frame(frame)
        hit = recognize(frame)
        if hit is None:
            streak_name, streak, scores = None, 0, []
            ctx.feedback("DETECTING_FACE", ctx.progress(start, start + max_observe_s), 0, "얼굴을 찾는 중")
            continue
        saw_face = True
        if hit.name == "Unknown" or not hit.name:
            saw_unknown = True
            streak_name, streak, scores = None, 0, []
            ctx.feedback("RECOGNIZING", ctx.progress(start, start + max_observe_s), 1, "등록되지 않은 얼굴")
            continue
        if hit.name == streak_name:
            streak += 1
            scores.append(hit.score)
        else:
            streak_name, streak, scores = hit.name, 1, [hit.score]
        ctx.feedback("RECOGNIZING", ctx.progress(start, start + max_observe_s), 1,
                     f"확인 중 {streak}/{confirm_frames}")
        if streak >= confirm_frames:
            if hit.name not in users_by_face:
                unmapped = hit.name
                streak_name, streak, scores = None, 0, []
                continue
            uid, disp = users_by_face[hit.name]
            conf = float(min(1.0, max(0.0, float(np.mean(scores)))))
            return IdentifyOutcome(Code.OK, "", uid, disp, conf, ctx.now())
    if n == 0:
        return IdentifyOutcome(Code.TIMEOUT, "제한 시간 안에 카메라 영상을 받지 못했습니다")
    if unmapped:
        return IdentifyOutcome(Code.NOT_RECOGNIZED, f"얼굴 DB 이름 '{unmapped}' 에 연결된 user_id 가 없습니다")
    if saw_unknown or saw_face:
        return IdentifyOutcome(Code.NOT_RECOGNIZED, "등록된 직원으로 확인되지 않았습니다")
    return IdentifyOutcome(Code.NOT_RECOGNIZED, "얼굴을 찾지 못했습니다")


def run_badge_owner(frames: Iterable, detect_cards, confirmer, ctx: LoopCtx, users_by_badge: dict,
                    max_observe_s: float) -> IdentifyOutcome:
    """카드 세그 클래스(예: hojin_card) → 카드 소유자. 여러 장이면 가장 확실한 카드."""
    start = time.monotonic()
    n = 0
    last_label = ""
    for frame in frames:
        if not ctx.check() or time.monotonic() - start > max_observe_s:
            break
        n += 1
        cards = confirmer.update(detect_cards(frame))
        ctx.feedback("READING_BADGE", ctx.progress(start, start + max_observe_s), len(cards),
                     f"확인된 카드 {len(cards)}개")
        if not cards:
            continue
        best = max(cards, key=lambda c: c.conf)
        last_label = label_of(best)
        if last_label in users_by_badge:
            uid, disp = users_by_badge[last_label]
            return IdentifyOutcome(Code.OK, "", uid, disp, float(min(1.0, best.conf)), ctx.now())
    if n == 0:
        return IdentifyOutcome(Code.TIMEOUT, "제한 시간 안에 카메라 영상을 받지 못했습니다")
    if last_label:
        return IdentifyOutcome(Code.NOT_RECOGNIZED, f"카드 라벨 '{last_label}' 에 연결된 사용자가 없습니다")
    return IdentifyOutcome(Code.NOT_RECOGNIZED, "출입증 카드를 확인하지 못했습니다")
