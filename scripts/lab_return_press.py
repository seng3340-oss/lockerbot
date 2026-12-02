"""1층 반환 물품을 수직 3 N으로 누르며 중앙으로 미는 계획·실행. 실물 검증 전 시험 기능."""

from dataclasses import dataclass
import math
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from lab_departure import add_read_service
from lab_push_force import CONTACT_N
from lab_push_monitor import PushMotionGuard, PushStopped, PushStopFailed, PushUnavailable


@dataclass(frozen=True)
class CenterPressPlan:
    start: tuple
    end: tuple
    distance_mm: float
    polygon: np.ndarray


def _press_path(occupancy, item, target_xy, *, partial=False, wall_reference=None):
    """같은 수직 밀기의 이동 영역 검사. 원복 시에만 원래 윤곽의 벽 여유를 허용한다."""
    import lab_drawer_space as space

    if not occupancy.trusted or not item.footprint:
        return None
    start = np.asarray(item.xyz[:2], dtype=float)
    own = [obj for obj in occupancy.objects if obj.label == item.label and
           cv2.pointPolygonTest(obj.polygon.astype(np.float32), tuple(start), False) >= 0]
    if len(own) != 1:
        return None
    polygon = own[0].polygon
    others = occupancy.occupied.copy()
    others[occupancy.grid.fill(polygon) > 0] = False
    for obj in occupancy.objects:
        if obj is not own[0]:
            occupancy.grid.fill(obj.polygon, others.view(np.uint8))
    item_blocked = cv2.dilate(others.astype(np.uint8), space._disc(6.)) > 0
    tool_blocked = cv2.dilate(others.astype(np.uint8), space._disc(3.)) > 0
    wall_item = space._blocked_by_walls(occupancy, 6.)
    wall_tool = space._blocked_by_walls(occupancy, 3.)
    target = np.asarray(target_xy, dtype=float)
    if target.shape != (2,) or not np.isfinite(target).all():
        return None
    delta = target - start
    distance = float(np.linalg.norm(delta))
    if distance <= 0. or distance > space.PUSH_MAX_MM + 1e-6:
        return None
    direction = delta / distance
    closing = float(item.short_axis_deg or 0.)
    pads = space.finger_polygons(0., closing, 0.)
    previous_wall = int((occupancy.grid.fill(polygon).astype(bool) & wall_item).sum())
    reference_mask = None if wall_reference is None else occupancy.grid.fill(wall_reference).astype(bool)
    allowed = -1.
    # 기존 2 mm 간격과 실제 끝점을 모두 검사한다.
    for shift_mm in np.r_[np.arange(0., distance, space.PUSH_STEP_MM), distance]:
        shift = direction * shift_mm
        moved = occupancy.grid.fill(polygon + shift).astype(bool)
        pixels = occupancy.grid.to_px(polygon + shift)
        if (np.any(pixels < 0) or np.any(pixels[:, 0] >= occupancy.grid.width)
                or np.any(pixels[:, 1] >= occupancy.grid.height) or np.any(moved & (occupancy.quad == 0))):
            break
        wall = int((moved & wall_item).sum())
        if ((reference_mask is None and wall > previous_wall)
                or (reference_mask is not None and np.any(moved & wall_item & ~reference_mask))
                or np.any(moved & item_blocked)):
            break
        previous_wall = wall
        blocked = False
        for pad in pads:
            absolute = pad + start + shift
            pixels = occupancy.grid.to_px(absolute)
            if (np.any(pixels < 0) or np.any(pixels[:, 0] >= occupancy.grid.width)
                    or np.any(pixels[:, 1] >= occupancy.grid.height)
                    or np.any(occupancy.grid.fill(absolute).astype(bool) & (wall_tool | tool_blocked))):
                blocked = True
                break
        if blocked:
            break
        allowed = float(shift_mm)
    if allowed <= 0. or (not partial and allowed < distance - 1e-6):
        return None
    return CenterPressPlan(tuple(start), tuple(start + direction * allowed), allowed, polygon)


def plan_press_to(occupancy, item, target_xy, *, wall_reference=None):
    """지정 위치까지 전 경로를 검사한다. 원복의 짧은 이동도 같은 외력 감시를 사용한다."""
    return _press_path(occupancy, item, target_xy, wall_reference=wall_reference)


def plan_center_press(occupancy, item):
    """기존 점유 지도·손가락 영역으로 X/Y와 중앙 직선 방향을 검토한다."""
    if not occupancy.trusted or not item.footprint:
        return None
    moments = cv2.moments(occupancy.quad)
    if moments["m00"] <= 0:
        return None
    center = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
    center = center * occupancy.grid.step + [occupancy.grid.x0, occupancy.grid.y0]
    start = np.asarray(item.xyz[:2], dtype=float)
    delta = center - start
    distance = float(np.linalg.norm(delta))
    if distance < 8.:
        return None
    candidates = [delta / distance]
    for axis in (0, 1):
        if abs(delta[axis]) >= 8.:
            direction = np.zeros(2)
            direction[axis] = math.copysign(1., delta[axis])
            candidates.append(direction)
    plans = [_press_path(occupancy, item, start + d * min(60., float(delta @ d)), partial=True)
             for d in candidates]
    plans = [p for p in plans if p is not None and p.distance_mm >= 8.]
    return min(plans, key=lambda p: np.linalg.norm(center - p.end), default=None)


class CenterPressPusher:
    def __init__(self, motion, *, enabled=True, horizontal_n=10., target_n=3., lower_mm=0.,
                 clock=time.monotonic, sleep=time.sleep):
        if not math.isfinite(target_n) or not 0 < target_n < 7.:
            raise ValueError("누르기 목표 힘은 0 N 초과·수직 중단 한계 7 N 미만이어야 합니다.")
        if not math.isfinite(lower_mm) or lower_mm > 2.:
            raise ValueError("누르기 높이 보정은 추가 하강 한계 2 mm를 넘을 수 없습니다.")
        self.motion, self.enabled = motion, enabled
        self.horizontal_n, self.target_n, self.lower_mm = horizontal_n, target_n, lower_mm
        self.clock, self.sleep, self.contact_started = clock, sleep, False

    def prepare_services(self):
        from dsr_msgs2.srv import GetCurrentTool, ReleaseComplianceCtrl, ReleaseForce, SetDesiredForce, TaskComplianceCtrl

        robot = self.motion.robot
        for key, service, suffix in (
            ("tool_name", GetCurrentTool, "/tool/get_current_tool"),
            ("press_compliance", TaskComplianceCtrl, "/force/task_compliance_ctrl"),
            ("press_target", SetDesiredForce, "/force/set_desired_force"),
            ("press_release", ReleaseForce, "/force/release_force"),
            ("press_release_compliance", ReleaseComplianceCtrl, "/force/release_compliance_ctrl"),
        ):
            add_read_service(robot, key, service, suffix)
        if robot.request("tcp_name").info != "grip" or robot.request("tool_name").info != "":
            raise PushUnavailable("수직 누르기의 grip TCP·빈 Tool 이름 조건이 다릅니다.")

    def push(self, floor, item, occupancy, angles, *, target_xy=None, wall_reference=None):
        """물체를 민 뒤 항상 호출자가 재관측해야 한다. 자동 하강 보정 재시도는 하지 않는다."""
        import lab_drawer_space as space
        import lab_entry as lab

        self.contact_started = False
        if not self.enabled:
            raise PushUnavailable("중앙 밀기가 꺼져 있어 일반 파지만 다시 계획합니다.")
        if floor.get("level") != 1:
            raise PushUnavailable("수직 누르기·중앙 밀기는 1층 시험에만 허용됩니다.")
        plan = (plan_center_press(occupancy, item) if target_xy is None else
                plan_press_to(occupancy, item, target_xy, wall_reference=wall_reference))
        if plan is None:
            raise PushUnavailable("물체·그리퍼가 X/Y 방향으로 중앙까지 이동할 빈 경로가 없습니다.")
        axis = Rotation.from_euler("ZYZ", angles, degrees=True).apply([0., 0., 1.])
        if not np.allclose(axis, [0., 0., -1.], atol=1e-6):
            raise PushUnavailable("기존 일반 파지의 수직 자세가 필요합니다.")
        a, b, c = space.floor_plane(floor)
        bottom = a * item.xyz[0] + b * item.xyz[1] + c
        surface = float(item.xyz[2])
        minimum_z = max(surface - 2., bottom + 3.)
        contact = [*plan.start, max(surface - self.lower_mm, minimum_z), *angles]
        above = [*plan.start, surface + 40., *angles]
        end = [*plan.end, contact[2], *angles]
        if minimum_z >= surface or not all(self.motion.pose_reachable(p) for p in (above, contact, end)):
            raise PushUnavailable("물체 높이·바닥 여유 또는 누르기 자세의 도달 가능성을 확인하지 못했습니다.")
        self.prepare_services()
        guard = PushMotionGuard.connect(self.motion, self.horizontal_n)
        guard.clock, guard.sleep, guard.monitor.sleep = self.clock, self.sleep, self.sleep
        robot = self.motion.robot
        robot.gripper("o")
        if self.motion.soft_grip:
            self.motion.set_grip_force(lab.PUSH_GRIP_FORCE_N)
        robot.gripper("c")
        self.sleep(lab.GRIP_CONTACT_SECONDS)
        self.motion.joint("서랍 Safe Point", lab.SAFE)
        robot.move_camera_view(robot.tcp()[0], above)
        robot.require_standby()
        guard.monitor.establish_baseline()
        print(f"[중앙 밀기] 1층 · 수직 목표 {self.target_n:g} N · 추가 하강 감시 한계 2 mm · "
              f"접촉점 보정 0 mm(사용자 판단) · --push-lower {self.lower_mm:g} mm · "
              f"시작 {contact} · 목표 XY {list(plan.end)}", flush=True)
        compliance, force_active, stopped, stop_failed = False, False, False, False
        cancellation = None
        try:
            guard.line([*plan.start, surface + 10., *angles])
            self.contact_started = True
            guard.line(contact, min_z=minimum_z)
            robot.require_standby()
            compliance = True  # 요청 응답이 유실돼도 해제를 시도한다.
            robot.request("press_compliance", stx=[3000., 3000., 3000., 200., 200., 200.], ref=0, time=0.)
            force_active = True
            robot.request("press_target", fd=[0., 0., -self.target_n, 0., 0., 0.],
                          dir=[0, 0, 1, 0, 0, 0], ref=0, time=0., mod=1)
            deadline = self.clock() + 3.
            contact_count = 0
            while True:
                if guard.monitor.sample():
                    raise RuntimeError("누르기 외력 한계 연속 2회 초과")
                actual, _ = robot.tcp()
                if actual[2] <= minimum_z:
                    raise RuntimeError("물체 윗면 기준 추가 하강 2 mm 감시 한계에 도달했습니다.")
                if robot.request("state", timeout=.8).robot_state not in (1, 2):
                    raise RuntimeError("누르기 중 로봇 상태가 유효하지 않습니다.")
                contact_count = contact_count + 1 if abs(guard.monitor.last_delta[2]) >= CONTACT_N else 0
                if contact_count >= 2:
                    break
                if self.clock() >= deadline:
                    raise RuntimeError("수직 누르기 접촉을 확인하지 못했습니다.")
                self.sleep(.05)
            steps = max(1, math.ceil(plan.distance_mm / 15.))
            for index in range(1, steps + 1):
                xy = np.asarray(plan.start) + (np.asarray(plan.end) - plan.start) * index / steps
                guard.line([*xy.tolist(), contact[2], *angles], force_z=True, min_z=minimum_z)
        except PushStopFailed:
            stopped, stop_failed = True, True
            raise
        except BaseException as error:
            stopped = True
            if isinstance(error, (KeyboardInterrupt, SystemExit)):
                cancellation = error
            if not isinstance(error, PushStopped):
                try:
                    guard.stop_and_confirm(str(error))
                except PushStopFailed:
                    stop_failed = True
                    raise
            print(f"[중앙 밀기 중단] {error}", flush=True)
        finally:
            try:
                if force_active:
                    robot.request("press_release", time=0.)
                if compliance:
                    robot.request("press_release_compliance")
            except BaseException as error:
                stop_failed = True
                raise PushStopFailed("힘 제어 해제 상태를 확인하지 못해 추가 이동을 차단합니다.") from error
            finally:
                guard.monitor.report(self.lower_mm)
        if stop_failed:
            raise PushStopFailed("정지가 확인되지 않아 이탈하지 않습니다.")
        robot.require_standby()
        actual, _ = robot.tcp()
        self.motion.line([*actual[:2], actual[2] + 40., *actual[3:]], speed=30.)
        robot.gripper("o")
        if cancellation is not None:
            raise cancellation
        return not stopped and max(guard.monitor.max_horizontal, guard.monitor.max_vertical) >= CONTACT_N
