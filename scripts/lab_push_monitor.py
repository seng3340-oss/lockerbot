"""외출·퇴근 밀기의 이동 중 외력 감시. 접촉 자세·경로는 검증된 교시를 별도로 받아야 한다."""

import math
import time

import numpy as np
from scipy.spatial.transform import Rotation

from lab_departure import add_read_service, force_vector
from lab_push_force import BASELINE_SAMPLES, ForceMonitor


class PushUnavailable(RuntimeError):
    """감시/교시를 사용할 수 없어 밀기 없이 다시 계획해야 한다."""


class PushStopped(RuntimeError):
    """중단 요청과 정지 상태가 확인됐다."""


class PushStopFailed(RuntimeError):
    """정지 확인에 실패했다. 호출자는 추가 이동을 보내면 안 된다."""


def push_force(value):
    force = float(value)
    if not math.isfinite(force) or not 2. <= force <= 30.:
        raise ValueError("--push-force는 2~30 N 범위여야 합니다.")
    return force


class PushForceMonitor:
    """BASE 기준 변화량. 수평 옵션을 바꿔도 수직은 합의한 7 N을 유지한다."""
    def __init__(self, read, horizontal_n=10., *, sleep=time.sleep):
        self.read, self.horizontal_n, self.sleep = read, push_force(horizontal_n), sleep
        self.vertical_n = 7.
        # PR #17 계산·중간값·안정성 판정을 재사용하고, 합의한 수직 7 N은 고정한다.
        self.existing = ForceMonitor(self.horizontal_n, down_ratio=7. / self.horizontal_n)
        self.baseline = None
        self.consecutive = self.samples = 0
        self.max_raw_norm = self.max_horizontal = self.max_vertical = 0.
        self.max_raw_abs_axis = np.zeros(3)
        self.max_delta_abs_axis = np.zeros(3)
        self.last_delta = np.zeros(3)

    def establish_baseline(self):
        try:
            samples = []
            self.sleep(.5)
            for _ in range(BASELINE_SAMPLES):
                samples.append(force_vector(self.read()))
                self.sleep(.05)
            self.existing.calibrate(samples)
            self.baseline = np.asarray(self.existing.baseline, dtype=float)
        except Exception as error:
            self.baseline = None
            raise PushUnavailable(f"밀기 외력 기준값을 사용할 수 없습니다: {error}") from error
        print(f"[밀기 외력 기준] BASE {self.baseline.tolist()} N · 수평 {self.horizontal_n:g} N · 수직 7 N", flush=True)
        return self.baseline

    def sample(self):
        if self.baseline is None:
            raise PushUnavailable("밀기 전 정지 외력 기준값이 없습니다.")
        raw = force_vector(self.read())
        delta = raw - self.baseline
        self.last_delta = delta
        horizontal, vertical = float(np.linalg.norm(delta[:2])), abs(float(delta[2]))
        self.samples += 1
        self.max_raw_norm = max(self.max_raw_norm, float(np.linalg.norm(raw)))
        self.max_raw_abs_axis = np.maximum(self.max_raw_abs_axis, np.abs(raw))
        self.max_delta_abs_axis = np.maximum(self.max_delta_abs_axis, np.abs(delta))
        self.max_horizontal = max(self.max_horizontal, horizontal)
        self.max_vertical = max(self.max_vertical, vertical)
        reason = self.existing.update(raw)
        self.consecutive = self.existing.streak
        return reason is not None

    def report(self, lower_mm):
        print(f"[밀기 측정] --push-lower {lower_mm:g} mm · 원시 BASE 최대 힘 크기 {self.max_raw_norm:.2f} N · "
              f"원시 축별 절댓값 최대 {self.max_raw_abs_axis.tolist()} N · "
              f"기준 대비 축별 절댓값 최대 {self.max_delta_abs_axis.tolist()} N · "
              f"수평 변화 최대 {self.max_horizontal:.2f} N · 수직 변화 최대 {self.max_vertical:.2f} N", flush=True)
        if self.samples and max(self.max_horizontal, self.max_vertical) < 2.:
            print("접촉이 감지되지 않았습니다", flush=True)


class PushMotionGuard:
    """기존 노드/서비스에서 비동기 MoveL을 제출한 뒤 같은 노드로 힘·정지를 처리한다.

    출근의 기존 블로킹 이동 함수는 수정하지 않는다. 실제 감시 주기·정지 응답은 실물 검증 대상이다.
    """
    def __init__(self, motion, monitor, *, clock=time.monotonic, sleep=time.sleep):
        self.motion, self.robot, self.monitor = motion, motion.robot, monitor
        self.clock, self.sleep = clock, sleep
        self.contact_lost = 0

    @staticmethod
    def connect(motion, horizontal_n=10.):
        from dsr_msgs2.srv import GetToolForce

        robot = motion.robot
        add_read_service(robot, "departure_force", GetToolForce, "/aux_control/get_tool_force")
        if "move_stop" not in robot.client:
            raise PushUnavailable("기존 이동 정지 서비스가 연결돼 있지 않습니다.")
        monitor = PushForceMonitor(lambda: robot.request("departure_force", ref=0, timeout=.8), horizontal_n)
        return PushMotionGuard(motion, monitor)

    def stop_and_confirm(self, reason):
        from track_card_v4 import QUICK_STOP, STANDBY_WAIT_SECONDS

        try:
            self.robot.request("move_stop", timeout=1., stop_mode=QUICK_STOP)
            deadline = self.clock() + STANDBY_WAIT_SECONDS
            while self.clock() < deadline:
                state = self.robot.request("state", timeout=.8).robot_state
                if state == 1:
                    return
                if state != 2:
                    raise RuntimeError(f"정지 후 로봇 상태 {state}")
                self.sleep(.05)
            raise RuntimeError("정지 상태 확인 시간 초과")
        except BaseException as error:
            raise PushStopFailed(f"밀기 정지 확인 실패. 추가 이동을 보내지 않습니다: {reason}") from error

    def line(self, target, speed=8., *, force_z=False, min_z=None):
        from track_card_v2 import ACCELERATION, ROTATION_SPEED

        if self.monitor.baseline is None:
            raise PushUnavailable("외력 기준값 없이 밀기 이동을 시작하지 않습니다.")
        if not force_z:
            self.robot.require_standby()
        start, _ = self.robot.tcp()
        if not self.robot.check_segments(start, (target,), self.clock() + 12.):
            raise PushUnavailable("밀기 직선 구간 사전 검사를 완료하지 못했습니다.")
        turn = math.degrees((Rotation.from_euler("ZYZ", start[3:], degrees=True).inv()
                             * Rotation.from_euler("ZYZ", target[3:], degrees=True)).magnitude())
        deadline = self.clock() + max(15., math.dist(start[:3], target[:3]) / speed + turn / ROTATION_SPEED + 8.)
        try:
            # 설치 드라이버에서 sync_type=1은 amovel로 확인했다. 이동 완료 응답을 기다리지 않는다.
            self.robot.request("move", timeout=.8, pos=list(target), vel=[speed, ROTATION_SPEED],
                               acc=list(ACCELERATION), radius=0., ref=0, mode=0, blend_type=0, sync_type=1)
            while self.clock() < deadline:
                if self.monitor.sample():
                    raise RuntimeError("기준 대비 외력 한계가 연속 2회 초과했습니다.")
                if force_z:
                    self.contact_lost = self.contact_lost + 1 if abs(self.monitor.last_delta[2]) < 2. else 0
                    if self.contact_lost >= 2:
                        raise RuntimeError("누르기 접촉이 연속 2회 사라져 수평 이동을 중단합니다.")
                state = self.robot.request("state", timeout=.8).robot_state
                if state not in (1, 2):
                    raise RuntimeError(f"밀기 중 로봇 상태 {state}")
                actual, _ = self.robot.tcp()
                if min_z is not None and actual[2] <= min_z:
                    raise RuntimeError("물체 윗면 기준 추가 하강 2 mm 감시 한계에 도달했습니다.")
                angle = math.degrees((Rotation.from_euler("ZYZ", actual[3:], degrees=True).inv()
                                      * Rotation.from_euler("ZYZ", target[3:], degrees=True)).magnitude())
                distance = math.dist(actual[:2], target[:2]) if force_z else math.dist(actual[:3], target[:3])
                if state == 1 and distance <= 2. and angle <= 1.:
                    return
                self.sleep(.05)
            raise TimeoutError("밀기 이동 도착 시간 초과")
        except BaseException as error:
            self.stop_and_confirm(str(error))
            raise PushStopped(f"밀기 중단 후 정지가 확인됐습니다: {error}") from error

    def contact_path(self, contact, end, *, retreat, retreat_speed, lower_mm=0.):
        """이미 교시된 준비 자세·닫힌 그리퍼에서 시작한다. 이탈 경로 콜백은 필수다.

        contact/end는 접촉점 보정과 물체·벽 간격 검사를 마친 TCP 목표여야 한다.
        교시/접촉점 자료가 없는 상태에서 좌표를 생성하거나 이 함수를 자동 호출하지 않는다.
        """
        if not callable(retreat) or not math.isfinite(retreat_speed) or retreat_speed <= 0 or not math.isfinite(lower_mm):
            raise PushUnavailable("교시된 위쪽 이탈 경로·속도·push-lower 설정이 필요합니다.")
        contact, end = list(contact), list(end)
        if (len(contact) != 6 or len(end) != 6 or not np.isfinite([contact, end]).all()
                or not np.allclose(contact[2:], end[2:])):
            raise PushUnavailable("미는 구간은 동일 자세·높이의 확인된 수평 경로여야 합니다.")
        contact[2] -= lower_mm
        end[2] -= lower_mm
        pre_contact = [*contact[:2], contact[2] + 10., *contact[3:]]
        self.robot.require_standby()
        self.monitor.establish_baseline()  # 실패하면 어떤 밀기 이동도 보내지 않는다.
        stopped = False
        try:
            self.line(pre_contact)
            self.line(contact)  # 예상 접촉점 10 mm 전부터의 하강도 이동 중 감시한다.
            steps = max(1, math.ceil(math.dist(contact[:2], end[:2]) / 15.))
            for index in range(1, steps + 1):
                waypoint = (np.asarray(contact) + (np.asarray(end) - contact) * index / steps).tolist()
                self.line(waypoint)
        except PushStopped:
            stopped = True
        except PushStopFailed:
            raise  # 정지 실패 뒤 이탈을 포함한 추가 이동 금지
        finally:
            self.monitor.report(lower_mm)
        self.robot.require_standby()
        actual, _ = self.robot.tcp()
        lift = retreat(actual)  # 중간에 멈췄다면 실제 정지 위치에서의 검증된 경로만 사용한다.
        if lift is None or len(lift) != 6 or lift[2] <= actual[2]:
            raise PushUnavailable("실제 정지 위치에서 위쪽으로 이탈하는 경로를 확인하지 못했습니다.")
        self.motion.line(lift, speed=retreat_speed)
        return not stopped
