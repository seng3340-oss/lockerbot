"""출근 카드 집기: 손에 든 카드를 멈추지 않고 따라가며 카드 앞까지 접근한다(servol 연속 스트림).

실물로 시험한 'A 방식'(저장소 안 코드만 사용, 외부 폴더 의존 없음):
  - ~20 Hz 로 servol_stream 에 목표 자세를 발행. 목표는 항상 현재 TCP 에서 lead(40 mm/15°) 이내라
    프로세스가 멈춰도 로봇은 그 이상 가지 않는다.
  - 카메라 스레드(YOLO·깊이)가 카드 3D 자세를 내고, 칼만 등속 필터 + 혁신 게이트로 추정한다.
    관측이 4 Hz 보다 느리면(CPU YOLO) 속도 외삽을 끈다. 프레임 시각의 플랜지 자세로 베이스 좌표를 계산한다.
  - 목표 변화는 저역 통과(0.4 s)·속도 제한으로 부드럽게, 손가락 방향은 처음 고른 쪽을 유지한다(손목 뒤집힘 방지).
  - 카드를 1.2 s 넘게 못 보면 감속·정지하고, 카드 앞 30 mm/20° 안에 들어오면 스트림을 끝낸다(급정지 없이 감속).
  - 이후 진입·집기는 lab_entry.LabMotion 의 기존 저속 MoveJ 경로를 그대로 쓴다.
servol 은 컨트롤러가 autonomous 모드일 때만 반영된다(실측: manual 에서는 무시).

참고(구현은 이 코드 기준이며 논문 알고리즘 그대로가 아니다): 칼만 추적(Xiao & Chen 2019, Ramachandruni 등 2019),
지연 보상(Corke & Good 1996), 위치 기반 서보(Chaumette & Hutchinson 2006), 반응형 재계획(Yang 등 2021).
"""

from collections import deque
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from track_card import angular_error, rotation_angles, short_edge_midpoints, transform_points
from track_card_v3 import CardPose, to_card_pose
from track_card_v5 import make_approach_plan

# ---------------------------------------------------------------------------------------------
# 자세 도구
# ---------------------------------------------------------------------------------------------


def to_rotation(pose):
    return Rotation.from_euler("ZYZ", pose[3:], degrees=True)


def pose_from(position, rotation):
    return [*np.asarray(position, dtype=float), *rotation_angles(rotation)]


def tool_offset(flange, tcp):
    """플랜지 기준 TCP 변환(회전, 평행이동). 시작할 때 한 번 구해 매 tick 의 서비스 호출을 한 번으로 줄인다."""
    rotation = to_rotation(flange).inv() * to_rotation(tcp)
    shift = to_rotation(flange).inv().apply(np.asarray(tcp[:3]) - np.asarray(flange[:3]))
    return rotation, shift


def tcp_from_flange(flange, offset):
    rotation, shift = offset
    return pose_from(np.asarray(flange[:3]) + to_rotation(flange).apply(shift), to_rotation(flange) * rotation)


class PoseHistory:
    """(시각, 플랜지 자세) 기록. 카메라 프레임 시각의 자세를 보간해 지연을 보상한다."""

    def __init__(self, size=400, max_extrapolate_s=0.15):
        self.items = deque(maxlen=size)
        self.max_extrapolate_s = max_extrapolate_s

    def add(self, t, pose):
        self.items.append((t, list(pose)))

    def at(self, t):
        if not self.items:
            return None
        if t < self.items[0][0]:
            return list(self.items[0][1]) if self.items[0][0] - t <= self.max_extrapolate_s else None
        if t >= self.items[-1][0]:
            return list(self.items[-1][1]) if t - self.items[-1][0] <= self.max_extrapolate_s else None
        times = [item[0] for item in self.items]
        index = int(np.searchsorted(times, t))
        (t0, p0), (t1, p1) = self.items[index - 1], self.items[index]
        fraction = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        slerp = Slerp([0.0, 1.0], Rotation.from_euler("ZYZ", [p0[3:], p1[3:]], degrees=True))
        return pose_from(np.asarray(p0[:3]) + fraction * (np.asarray(p1[:3]) - np.asarray(p0[:3])),
                         slerp([fraction])[0])


# ---------------------------------------------------------------------------------------------
# 추정: 3D 등속 칼만 + 혁신 게이트, 방향은 게이트를 통과한 값만 지수 평균
# ---------------------------------------------------------------------------------------------


class PositionFilter:
    def __init__(self, accel_std, meas_std, gate_nis, speed_max=None):
        self.q, self.r, self.gate, self.speed_max = accel_std ** 2, meas_std ** 2, gate_nis, speed_max
        self.x = self.P = self.t = None

    def start(self, t, position):
        self.x = np.concatenate([np.asarray(position, dtype=float), np.zeros(3)])
        self.P = np.diag([self.r] * 3 + [200.0 ** 2] * 3)
        self.t = t

    def _predict(self, t):
        dt = max(0.0, t - self.t)
        F = np.eye(6)
        F[:3, 3:] = np.eye(3) * dt
        Q = np.zeros((6, 6))
        for axis in range(3):
            Q[axis, axis] = self.q * dt ** 4 / 4
            Q[axis, axis + 3] = Q[axis + 3, axis] = self.q * dt ** 3 / 2
            Q[axis + 3, axis + 3] = self.q * dt ** 2
        return F @ self.x, F @ self.P @ F.T + Q

    def nis(self, t, z):
        x, P = self._predict(t)
        S = P[:3, :3] + np.eye(3) * self.r
        innovation = np.asarray(z) - x[:3]
        return float(innovation @ np.linalg.solve(S, innovation))

    def update(self, t, z):
        """게이트를 통과하면 반영(True). 아니면 상태를 바꾸지 않는다(False). 반환: (수락, NIS)."""
        if t <= self.t:
            return False, float("inf")
        nis = self.nis(t, z)
        if nis > self.gate:
            return False, nis
        x, P = self._predict(t)
        H = np.hstack([np.eye(3), np.zeros((3, 3))])
        S = H @ P @ H.T + np.eye(3) * self.r
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ (np.asarray(z) - x[:3])
        self.P = (np.eye(6) - K @ H) @ P
        self.t = t
        if self.speed_max is not None:
            speed = float(np.linalg.norm(self.x[3:]))
            if speed > self.speed_max:
                self.x[3:] *= self.speed_max / speed
        return True, nis

    def effective_velocity(self):
        """속도 추정이 자기 불확실성(1σ)보다 작으면 0, 2σ 이상이면 그대로 쓴다. 정지한 카드의 속도 잡음이 목표를 떨지 않게 한다."""
        speed = float(np.linalg.norm(self.x[3:]))
        sigma = float(np.sqrt(np.mean(np.diag(self.P)[3:])))
        weight = float(np.clip((speed - sigma) / sigma, 0.0, 1.0)) if sigma > 0 else 1.0
        return self.x[3:] * weight

    def position_at(self, t, max_horizon, use_velocity=True):
        horizon = float(np.clip(t - self.t, 0.0, max_horizon))
        return self.x[:3] + (self.effective_velocity() * horizon if use_velocity else 0.0)

    @property
    def velocity(self):
        return self.x[3:].copy()


class CardEstimator:
    def __init__(self, params, t0, card):
        self.params = params
        self.filter = PositionFilter(params.card_accel_mm_s2, params.meas_std_mm, params.gate_nis,
                                     params.card_speed_max_mm_s)
        self.filter.start(t0, card.edge)
        self.inward, self.normal = np.asarray(card.inward, float), np.asarray(card.normal, float)
        self.rejects = 0
        self.accepted = 0
        self.arrivals = deque(maxlen=6)

    def rate_hz(self):
        """최근 수락한 측정의 도착 빈도. 측정이 느리면(CPU 의 YOLO 등) 속도 외삽은 잡음만 키운다."""
        if len(self.arrivals) < 3:
            return 0.0
        return (len(self.arrivals) - 1) / max(self.arrivals[-1] - self.arrivals[0], 1e-6)

    def note_arrival(self, now):
        self.arrivals.append(now)

    def update(self, t, card):
        if t <= self.filter.t:
            return False, 0.0              # 오래됐거나 같은 시각의 측정: 무시(거부로 세지 않는다)
        inward = np.asarray(card.inward, float)
        angle = math.degrees(math.acos(float(np.clip(np.dot(inward, self.inward), -1.0, 1.0))))
        ok, nis = self.filter.update(t, card.edge) if angle <= self.params.orient_gate_deg else (False, 0.0)
        if not ok:
            self.rejects += 1
            return False, nis
        self.rejects = 0
        self.accepted += 1
        a = self.params.orient_alpha
        inward = a * inward + (1 - a) * self.inward
        self.inward = inward / np.linalg.norm(inward)
        measured_normal = np.asarray(card.normal, float)
        if np.dot(measured_normal, self.normal) < 0:
            measured_normal = -measured_normal     # 카드 법선은 부호가 정해지지 않는다. 뒤집힌 측정을 평균하면 손목이 반바퀴 뒤집힌다
        normal = a * measured_normal + (1 - a) * self.normal
        normal -= np.dot(normal, self.inward) * self.inward
        self.normal = normal / np.linalg.norm(normal)
        return True, nis

    def predicting(self):
        return self.rate_hz() >= self.params.predict_min_hz

    def card_at(self, t):
        horizon = self.params.horizon_max_s
        return CardPose(self.filter.position_at(t, horizon, self.predicting()), self.inward.copy(),
                        self.normal.copy(), label="card")

    @property
    def speed(self):
        return float(np.linalg.norm(self.filter.velocity))


def choose_edge(geometry, flange, calibration, reference):
    """카드 짧은 변 두 끝 중 reference(베이스 좌표)에 가까운 쪽의 카메라 좌표 점."""
    ends = short_edge_midpoints(geometry)
    if ends is None:
        return None
    base = transform_points(np.asarray(ends), flange, calibration)
    return np.asarray(ends)[int(np.argmin(np.linalg.norm(base - np.asarray(reference), axis=1)))]


def card_from_geometry(geometry, flange, calibration, reference):
    edge = choose_edge(geometry, flange, calibration, reference)
    return None if edge is None else to_card_pose(geometry, edge, flange, calibration, label="card")


# ---------------------------------------------------------------------------------------------
# 제어: 목표 자세와 lead 로 제한한 servol 목표
# ---------------------------------------------------------------------------------------------


@dataclass
class Params:
    rate_hz: float = 20.0
    max_speed: float = 40.0           # servol vel [mm/s] (실물 시험값)
    max_ang_speed: float = 15.0       # servol vel [deg/s] (실물 시험값)
    accel: float = 400.0              # servol acc [mm/s^2]
    ang_accel: float = 200.0          # servol acc [deg/s^2]
    lead_mm: float = 40.0             # 목표는 현재 TCP 에서 이 거리 이내
    lead_deg: float = 15.0
    rotate_within_mm: float = 400.0   # pre_grasp 까지 이 거리 안에서 손목을 돌린다(0 이면 처음부터)
    arrive_mm: float = 30.0           # 이 안에 들어오면 스트림을 끝내고 동기 MoveL 로 정확히 맞춘다(servol 은 목표 근처에서 느려진다)
    arrive_deg: float = 20.0
    goal_tau_s: float = 0.4           # 목표(카드 위치) 변화를 부드럽게: 1차 저역 통과 시간상수
    goal_speed_max: float = 120.0     # 목표가 움직일 수 있는 최대 속도 [mm/s]
    still_mm_s: float = 60.0
    coast_s: float = 1.2              # 이 시간 넘게 새 관측이 없으면 '못 봤다'. CPU YOLO 한 번이 0.3~0.6초라 0.4초는 너무 짧다
    hold_limit_s: float = 1.0
    slow_after_s: float = 0.7         # 새 관측이 이 시간 넘게 없으면 속도를 줄이기 시작해 coast_s 에서 min_scale 이 된다
    min_scale: float = 0.25
    predict_min_hz: float = 4.0       # 관측이 이보다 느리면 속도 외삽을 끄고 최신 위치만 쓴다
    blind_mm: float = 100.0
    blind_limit_s: float = 3.0
    # 손목 특이점(J5≈0) 근처에서 servol 을 계속 보내면 컨트롤러가 J6 속도를 NaN 으로 계산해 보호 정지했다
    # (실측 2026-12-03: 알람 1908 'velocity ff=-nan', 상태 3). J5 가 이 각도 안으로 들어오면 스트림을 멈춘다(lab_entry 가 관측 자세로 돌아가 다시 시도).
    singular_margin_deg: float = 15.0
    joint_limit_margin_deg: float = 10.0  # 관절 한계(J1~J6) 이 각도 안으로 들어오면 서보를 끄지 않고 관측 자세로 복귀
    joint_limits_deg: tuple = (360.0, 360.0, 150.0, 360.0, 360.0, 360.0)
    stage_mm: float = 80.0            # >0: 스트림 중 손목을 고정해 카드 면을 계속 보고, 접근점 80 mm 앞에서 MoveJ로 손목 회전 후 진입
    follow_radius_mm: "float | None" = None  # None: 이동 반경 제한 없이 관절 한계·도달 범위 안에서 계속 추적
    max_seconds: float = 20.0
    max_tick_s: float = 0.25
    no_motion_s: float = 1.5          # 이동 명령을 내는데 TCP 가 이 시간 동안 2 mm 도 안 움직이면 로봇이 스트림에 반응하지 않는 것
    command_delay_s: float = 0.08
    horizon_max_s: float = 0.6
    camera_delay_s: float = 0.05
    card_accel_mm_s2: float = 400.0
    card_speed_max_mm_s: float = 500.0
    meas_std_mm: float = 6.0
    gate_nis: float = 16.3
    orient_gate_deg: float = 30.0
    orient_alpha: float = 0.5
    reject_limit: int = 5
    shadow: bool = False


def keep_roll(plan, previous_rotation):
    """손가락 방향은 접근축 기준 180° 두 가지가 모두 가능하다. 직전 목표와 가까운 쪽을 유지해 손목이 뒤집히지 않게 한다."""
    if previous_rotation is None:
        return plan
    from track_card_v3 import opposite_grasp_roll

    other = opposite_grasp_roll(plan)
    current_turn = (previous_rotation.inv() * to_rotation(plan.pre_grasp)).magnitude()
    other_turn = (previous_rotation.inv() * to_rotation(other.pre_grasp)).magnitude()
    return other if other_turn < current_turn else plan


def smoothstep(x):
    x = float(np.clip(x, 0.0, 1.0))
    return x * x * (3.0 - 2.0 * x)


def check_stopping_margin(params):
    """매뉴얼의 servol 예제처럼 lead 가 정지 거리보다 길어야 목표에서 멈출 수 있다."""
    stop = params.max_speed * params.max_speed / (2.0 * params.accel)
    if stop * 1.2 > params.lead_mm:
        raise ValueError(f"lead {params.lead_mm:g} mm 가 정지 거리 {stop:.0f} mm 의 1.2배보다 짧아. "
                         "lead 를 늘리거나 속도를 낮추거나 가속도를 높여.")
    stop_ang = params.max_ang_speed ** 2 / (2.0 * params.ang_accel)
    if stop_ang * 1.2 > params.lead_deg:
        raise ValueError(f"lead {params.lead_deg:g}° 가 회전 정지 각 {stop_ang:.1f}° 의 1.2배보다 짧아.")


def goal_pose(plan, start_rotation, tcp, params):
    """pre_grasp 위치로, 방향은 가까워질수록 집기 방향으로 돌린다."""
    goal_rotation = to_rotation(plan.pre_grasp)
    distance = math.dist(tcp[:3], plan.pre_grasp[:3])
    if params.rotate_within_mm <= 0:
        weight = 1.0
    else:
        weight = smoothstep(1.0 - distance / params.rotate_within_mm)
    slerp = Slerp([0.0, 1.0], Rotation.concatenate([start_rotation, goal_rotation]))
    return pose_from(plan.pre_grasp[:3], slerp([weight])[0])


def speed_scale(lost, params):
    """관측이 끊긴 시간만큼 속도를 줄인다(1 → min_scale)."""
    if lost <= params.slow_after_s:
        return 1.0
    span = max(params.coast_s - params.slow_after_s, 1e-6)
    return float(max(params.min_scale, 1.0 - (1.0 - params.min_scale) * (lost - params.slow_after_s) / span))


def servo_target(tcp, goal, params):
    """현재 TCP 에서 goal 쪽으로 lead 이내인 목표."""
    delta = np.asarray(goal[:3], dtype=float) - np.asarray(tcp[:3], dtype=float)
    distance = float(np.linalg.norm(delta))
    if distance > params.lead_mm:
        delta *= params.lead_mm / distance
    current = to_rotation(tcp)
    turn = (current.inv() * to_rotation(goal)).as_rotvec()
    angle = math.degrees(float(np.linalg.norm(turn)))
    if angle > params.lead_deg:
        turn *= params.lead_deg / angle
    return pose_from(np.asarray(tcp[:3]) + delta, current * Rotation.from_rotvec(turn))


# ---------------------------------------------------------------------------------------------
# 연속 접근 루프
# ---------------------------------------------------------------------------------------------


@dataclass
class Observation:
    t: float                     # 프레임 시각(보정 후)
    geometry: "dict | None"
    status: str = "OK"
    proc_s: float = 0.0          # 이 프레임 처리에 걸린 시간(진단용)


@dataclass
class FollowResult:
    outcome: str                 # ARRIVED, LOST_CARD, CARD_JUMPED, OUT_OF_RANGE, CARD_MOVED_FAR, TIMEOUT, TICK_STALL, SHADOW_DONE
    plan: object = None
    stopped_pose: "list | None" = None
    ticks: int = 0
    max_tick_s: float = 0.0
    accepted: int = 0
    rejected: int = 0
    max_lost_s: float = 0.0
    final_error_mm: float = float("nan")


class RealClock:
    def now(self):
        return time.monotonic()

    def sleep(self, seconds):
        if seconds > 0:
            time.sleep(seconds)


def follow(robot, perception, view, first_card, calibration, params, clock, log, say=print, initial_rotation=None):
    """연속 추적 접근. robot: read_flange()/tool/publish_servol(). perception: poll() → [Observation]."""
    """연속 추적 접근. robot: read_flange/tool/publish_servol. perception: poll() → [Observation]."""
    check_stopping_margin(params)
    start_rotation = to_rotation(view)
    history = PoseHistory()
    flange, tool = robot.read_flange(), robot.tool
    t_start = clock.now()
    history.add(t_start, flange)
    estimator = CardEstimator(params, t_start, first_card)
    first_edge = np.asarray(first_card.edge)
    period = 1.0 / params.rate_hz
    last_good = t_start
    remaining_at_good = None             # 마지막으로 카드를 본 순간의 남은 거리(맹목 구간 판단 기준)
    hold_since = None
    state, result = "TRACK", FollowResult("TIMEOUT")
    next_print = t_start
    next_tick = t_start
    tcp = tcp_from_flange(flange, tool)
    plan = None
    goal = None
    last_command = None
    stuck_since, stuck_tcp = None, None
    smooth_pre, last_goal_t = None, t_start
    previous_goal_rotation = initial_rotation        # 협동2 방식으로 고른 손가락 방향을 계속 유지한다
    hold_pose = None

    def finish(outcome):
        result.outcome = outcome
        result.plan, result.stopped_pose = plan, tcp
        result.accepted, result.rejected = estimator.accepted, estimator.rejects
        return result

    while True:
        began = clock.now()
        if began - t_start > params.max_seconds:
            return finish("TIMEOUT" if not params.shadow else "SHADOW_DONE")
        t_read0 = clock.now()
        flange = robot.read_flange()
        t_read = 0.5 * (t_read0 + clock.now())
        history.add(t_read, flange)
        tcp = tcp_from_flange(flange, tool)
        read_joints = getattr(robot, "read_joints", None)
        if read_joints is not None and not params.shadow and result.ticks:
            joints = [float(v) for v in read_joints()]
            for idx, (angle, limit) in enumerate(zip(joints, params.joint_limits_deg)):
                if abs(angle) >= limit - params.joint_limit_margin_deg:
                    say(f"[추적] 관절 한계 근처(J{idx + 1} {angle:.1f}° / ±{limit:g}°)라 스트림을 멈추고 카드 관측 자세로 돌아갑니다.")
                    robot.publish_servol(servo_target(tcp, tcp, params), params, 1.0)
                    return finish("JOINT_LIMIT")
            j5 = math.remainder(joints[4], 180.0)
            if abs(j5) < params.singular_margin_deg:
                say(f"[추적] 손목이 특이점 근처(J5 {j5:.1f}°)라 스트림을 멈추고 카드 관측 자세로 돌아갑니다.")
                robot.publish_servol(servo_target(tcp, tcp, params), params, 1.0)
                return finish("NEAR_SINGULAR")

        got_good = False
        for obs in perception.poll():
            if obs.geometry is None:
                log.write("obs", t=obs.t, status=obs.status, proc=obs.proc_s)
                continue
            flange_then = history.at(obs.t)
            if flange_then is None:
                log.write("obs", t=obs.t, status="NO_POSE_FOR_FRAME")
                continue
            reference = estimator.filter.position_at(obs.t, params.horizon_max_s, estimator.predicting())
            card = card_from_geometry(obs.geometry, flange_then, calibration, reference)
            if card is None:
                log.write("obs", t=obs.t, status="NO_EDGE")
                continue
            before = estimator.rejects
            ok, nis = estimator.update(obs.t, card)
            log.write("obs", t=obs.t, status="OK" if ok else ("REJECTED" if estimator.rejects > before else "STALE"),
                      nis=nis, edge=card.edge, proc=obs.proc_s)
            if ok:
                last_good = clock.now()
                estimator.note_arrival(last_good)
                got_good = True
        if estimator.rejects >= params.reject_limit:
            return finish("CARD_JUMPED")

        now = clock.now()
        lost = now - last_good
        result.max_lost_s = max(result.max_lost_s, lost)
        card = estimator.card_at(now + params.command_delay_s)
        if (params.follow_radius_mm is not None and params.follow_radius_mm > 0
                and float(np.linalg.norm(card.edge - first_edge)) > params.follow_radius_mm):
            return finish("CARD_MOVED_FAR")
        plan = make_approach_plan(view, card)
        if plan is None:
            return finish("OUT_OF_RANGE")
        plan = keep_roll(plan, previous_goal_rotation)
        previous_goal_rotation = to_rotation(plan.pre_grasp)
        raw_pre = np.asarray(plan.pre_grasp[:3], dtype=float)
        if smooth_pre is None:
            smooth_pre = raw_pre
        else:
            dt = max(now - last_goal_t, 0.0)
            step = (raw_pre - smooth_pre) * (1.0 - math.exp(-dt / params.goal_tau_s)) if params.goal_tau_s > 0 else raw_pre - smooth_pre
            limit = params.goal_speed_max * dt
            norm = float(np.linalg.norm(step))
            if norm > limit > 0:
                step *= limit / norm
            smooth_pre = smooth_pre + step
        last_goal_t = now
        plan = replace(plan, pre_grasp=[*smooth_pre, *plan.pre_grasp[3:]])
        if params.stage_mm > 0:
            # 두 단계: 스트림은 손목 방향을 카드 확인 자세 그대로 둔 채, 카드 앞 접근점에서 stage_mm 물러난 점까지만 간다.
            # 손목 회전은 그 뒤 MoveJ 로 한다(servol 로 손목을 돌리면 특이점 근처에서 J4 가 231°/s 로 돌았다, 실측).
            inward = np.asarray(card.inward, dtype=float)
            stage = np.asarray(plan.pre_grasp[:3]) - inward * params.stage_mm
            goal = pose_from(stage, start_rotation)
            remaining = math.dist(tcp[:3], stage)
            turn_left = angular_error(tcp, goal)
        else:
            goal = goal_pose(plan, start_rotation, tcp, params)
            remaining = math.dist(tcp[:3], plan.pre_grasp[:3])
            turn_left = angular_error(tcp, plan.pre_grasp)
        result.final_error_mm = remaining

        if got_good or remaining_at_good is None:
            remaining_at_good = remaining
        if lost > params.coast_s and remaining_at_good > params.blind_mm:
            if hold_since is None:
                hold_since = now
                say(f"[추적] 카드를 {lost:.2f}초째 못 봐. 남은 거리 {remaining:.0f} mm → 멈추고 기다려.")
            if hold_pose is None:
                hold_pose = list(tcp)               # 멈춘 순간의 자세를 고정(매 tick 현재 자세를 보내면 떨린다)
            state, command = "HOLD", list(hold_pose)
            if now - hold_since > params.hold_limit_s and not params.shadow:
                robot.publish_servol(command, params, 1.0)
                return finish("LOST_CARD")
        else:
            if hold_since is not None:
                say("[추적] 카드를 다시 찾았어." if lost <= params.coast_s else "[추적] 가까워서 마지막 추정으로 계속.")
            hold_since, hold_pose = None, None
            state = "TRACK" if lost <= params.coast_s else "BLIND"
            if state == "BLIND" and lost > params.coast_s + params.blind_limit_s and not params.shadow:
                robot.publish_servol(servo_target(tcp, tcp, params), params, 1.0)
                return finish("BLIND_TIMEOUT")
            command = servo_target(tcp, goal, params)
            if (remaining <= params.arrive_mm and turn_left <= params.arrive_deg and not params.shadow
                    and not (lost <= params.coast_s and estimator.speed > params.still_mm_s)):
                robot.publish_servol(servo_target(tcp, goal, params), params, 1.0)
                return finish("ARRIVED")

        scale = speed_scale(lost, params) if state != "HOLD" else 1.0
        moving_command = state != "HOLD" and (math.dist(command[:3], tcp[:3]) >= 10.0
                                              or angular_error(command, tcp) >= 3.0)   # 회전만 남은 경우도 포함
        progressed = stuck_tcp is not None and (math.dist(tcp[:3], stuck_tcp[:3]) >= 2.0
                                                or angular_error(tcp, stuck_tcp) >= 1.0)
        marker = tcp
        if not moving_command or progressed:
            stuck_since, stuck_tcp = None, None
        elif stuck_since is None:
            stuck_since, stuck_tcp = now, marker
        elif now - stuck_since > params.no_motion_s and not params.shadow:
            robot.publish_servol(servo_target(tcp, tcp, params), params, 1.0)
            return finish("NO_MOTION")
        robot.publish_servol(command, params, scale)
        last_command = command
        result.ticks += 1
        log.write("tick", t=now, state=state, tcp=tcp, goal=goal, cmd=command, remaining=remaining,
                  lost=lost, card=card.edge, card_speed=estimator.speed, obs_hz=estimator.rate_hz())
        if now >= next_print:
            say(f"[{state}] 남은 {remaining:6.1f} mm | 회전 {turn_left:5.1f}° | 카드 속도 {estimator.speed:5.0f} mm/s"
                f" | 못 본 시간 {lost:4.2f}s | 수락 {estimator.accepted} 거부 {estimator.rejects}"
                f" | 관측 {estimator.rate_hz():.1f} Hz{' 예측' if estimator.predicting() else ''}")
            next_print = now + 1.0

        tick_time = clock.now() - began
        result.max_tick_s = max(result.max_tick_s, tick_time)
        if tick_time > params.max_tick_s:
            return finish("TICK_STALL")
        next_tick = max(next_tick + period, clock.now())
        clock.sleep(next_tick - clock.now())


# ---------------------------------------------------------------------------------------------
# 기록
# ---------------------------------------------------------------------------------------------


def _plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    return value


class RunLog:
    def __init__(self, directory):
        self.handle = None
        self.path = None
        if directory is not None:
            Path(directory).mkdir(parents=True, exist_ok=True)
            self.path = Path(directory) / f"follow_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
            self.handle = self.path.open("a")

    def write(self, kind, **fields):
        if self.handle is not None:
            self.handle.write(json.dumps({"kind": kind, **_plain(fields)}) + "\n")
            self.handle.flush()

    def close(self):
        if self.handle is not None:
            self.handle.close()


# ---------------------------------------------------------------------------------------------


def rejection_reason(detections):
    """카드가 정확히 한 장으로 잡히지 않은 이유(검출 수·모양·가장자리)."""
    if not detections:
        return "YOLO 검출 0개"
    if len(detections) > 1:
        return f"카드 후보 {len(detections)}개"
    d = detections[0]
    reasons = []
    if not d.get("shape_ok", True):
        reasons.append(f"모양 불합격(fill {d.get('fill', float('nan')):.2f}, 비율 {d.get('aspect', float('nan')):.2f})")
    if d.get("touches_border"):
        reasons.append("화면 가장자리에 닿음")
    return "; ".join(reasons) or "다른 클래스"


class CameraPerception(threading.Thread):
    """카메라·YOLO·3D 기하만 처리한다(ROS 호출 없음). 결과는 poll() 로 가져간다."""

    def __init__(self, source, finder, depth_status, clock, camera_delay_s, min_depth_mm, label, lock=None):
        super().__init__(daemon=True)
        self.label, self.source_lock = label, lock
        self.source, self.finder, self.depth_status = source, finder, depth_status
        self.clock, self.camera_delay_s, self.min_depth_mm = clock, camera_delay_s, min_depth_mm
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.pending = []
        self.last_overlay = None

    def run(self):
        import lab_card_geometry as vision

        while not self.stop_event.is_set():
            if self.source_lock is not None:
                with self.source_lock:
                    image, depth = self.latest_frame()
            else:
                image, depth = self.latest_frame()
            t = self.clock.now() - self.camera_delay_s
            if image is None:
                continue
            began = time.perf_counter()
            detections = self.finder.find(image)
            cards = [d for d in detections if d["class"] == self.label and d["shape_ok"]
                     and not d.get("ambiguous") and not d["touches_border"]]
            if len(cards) != 1:
                obs = Observation(t, None, f"SHOW ONE COMPLETE CARD [{rejection_reason(detections)}]")
            else:
                geometry = vision.card_3d(cards[0], depth, self.source.intr)
                problem = self.depth_status(geometry, min_depth_mm=self.min_depth_mm)
                obs = Observation(t, None, problem) if problem else Observation(t, geometry)
            obs.proc_s = time.perf_counter() - began
            with self.lock:
                self.pending.append(obs)

    def latest_frame(self, max_drain=30, fast_s=0.008):
        """처리가 프레임 속도보다 느리면 카메라 큐에 낡은 프레임이 쌓인다. 바로 반환되는 프레임은 버리고 최신 것을 쓴다."""
        image = depth = None
        for _ in range(max_drain):
            began = time.perf_counter()
            image, depth = self.source.read()
            if time.perf_counter() - began >= fast_s:
                break
        return image, depth

    def poll(self):
        with self.lock:
            items, self.pending = self.pending, []
        return items

    def stop(self):
        self.stop_event.set()
        self.join(timeout=3.0)


# ---------------------------------------------------------------------------------------------
# 실물 연결: 기존 HandoverRobot 에 servol 스트림을 붙인다
# ---------------------------------------------------------------------------------------------


class ServolStream:
    """이미 연결된 HandoverRobot(lab_entry 의 robot)에 servol 스트림을 붙인다. follow() 의 robot 자리에 쓴다."""

    def __init__(self, robot, node=None):
        from dsr_msgs2.msg import ServolStream as Message

        self.robot, self.Message = robot, Message
        self.node = node or robot.node
        topics = [name for name, types in self.node.get_topic_names_and_types()
                  if name.endswith("servol_stream") and any("ServolStream" in t for t in types)]
        if len(topics) != 1:
            raise RuntimeError(f"servol_stream 토픽을 하나로 정하지 못했습니다: {topics}")
        self.publisher = self.node.create_publisher(Message, topics[0], 10)
        deadline = time.monotonic() + 3.0
        while self.publisher.get_subscription_count() < 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        if self.publisher.get_subscription_count() < 1:
            raise RuntimeError(f"{topics[0]} 를 구독하는 드라이버가 없습니다.")
        tcp, _ = robot.tcp()
        self.tool = tool_offset(robot.flange(), tcp)

    def read_flange(self):
        return self.robot.flange()

    def read_joints(self):
        return [float(v) for v in self.robot.request("joints").pos]

    def publish_servol(self, pose, params, scale=1.0):
        message = self.Message()
        message.pos = [float(v) for v in pose]
        message.vel = [float(params.max_speed * scale), float(params.max_ang_speed * scale)]
        message.acc = [float(params.accel), float(params.ang_accel)]
        message.time = 0.0
        self.publisher.publish(message)

    def end(self, settle_s=3.0, still_frames=3, sleep=time.sleep):
        """마지막 목표까지 스스로 감속해 멈추길 기다린다(급정지하면 '툭' 한다, 실측). 3초 안에 안 멈추면 그때 정지 명령."""
        from track_card_v4 import QUICK_STOP, stop_if_needed

        def wait_still(seconds):
            deadline = time.monotonic() + seconds
            previous, still = self.robot.flange(), 0
            while time.monotonic() < deadline:
                sleep(0.1)
                current = self.robot.flange()
                moved = math.dist(current[:3], previous[:3]) >= 0.2 or angular_error(current, previous) >= 0.1
                still = 0 if moved else still + 1
                if still >= still_frames:
                    return True
                previous = current
            return False

        if not wait_still(settle_s):
            try:
                self.robot.request("move_stop", timeout=1.0, stop_mode=QUICK_STOP)
            except RuntimeError as error:
                print(f"[정지] move_stop 응답: {error}", flush=True)
            if not wait_still(settle_s):
                raise RuntimeError("스트림을 멈춘 뒤에도 로봇이 계속 움직입니다. 컨트롤러를 확인하세요.")
        stop_if_needed(self.robot)


def robot_mode(robot):
    """0 manual, 1 autonomous. servol 은 autonomous 에서만 반영된다(실측)."""
    from dsr_msgs2.srv import GetRobotMode

    path = robot.client["state"][0].srv_name.removesuffix("/system/get_robot_state")
    client = robot.node.create_client(GetRobotMode, f"{path}/system/get_robot_mode")
    if not client.wait_for_service(timeout_sec=3.0):
        raise RuntimeError("get_robot_mode 서비스에 연결하지 못했습니다.")
    future = client.call_async(GetRobotMode.Request())
    robot.rclpy.spin_until_future_complete(robot.node, future, timeout_sec=2.0)
    if not future.done():
        raise RuntimeError("로봇 모드 응답 시간 초과")
    return int(future.result().robot_mode)


# ---------------------------------------------------------------------------------------------
# 시뮬레이션: 합성 카드·카메라·로봇(속도·가속 제한), 가상 시계
# ---------------------------------------------------------------------------------------------

SIM_VIEW = [583.7, -5.3, 364.7, 179.7, -148.6, -89.5]
SIM_TOOL_SHIFT = np.array([0.0, 0.0, 150.0])     # 플랜지 → TCP (플랜지 z 방향)


class SimClock:
    def __init__(self):
        self.t = 0.0
        self.hooks = []

    def now(self):
        return self.t

    def sleep(self, seconds):
        self.advance(max(0.0, seconds))

    def advance(self, dt):
        step = 0.005
        remaining = dt
        while remaining > 1e-12:
            h = min(step, remaining)
            self.t += h
            remaining -= h
            for hook in self.hooks:
                hook(h)


class SimCard:
    def __init__(self, edge, inward, normal, motion):
        self.edge0, self.inward, self.normal, self.motion = np.asarray(edge, float), inward, normal, motion

    def edge_at(self, t):
        return self.edge0 + self.motion(t)


class SimArm:
    """TCP 를 servol 목표로 속도·가속 제한 안에서 이동시키는 점 질량 모델(방향은 각속도 제한)."""

    def __init__(self, clock, tcp):
        self.clock, self.tcp = clock, list(tcp)
        self.v = np.zeros(3)
        self.target = None
        self.params = Params()
        self.published = []
        self.tool = (Rotation.identity(), SIM_TOOL_SHIFT.copy())
        self.stopped = 0
        self.tick_delay = 0.0
        self.ignore_servol = False
        clock.hooks.append(self.integrate)

    def read_flange(self):
        self.clock.advance(0.004)                    # 서비스 호출 시간
        rotation = to_rotation(self.tcp)
        return pose_from(np.asarray(self.tcp[:3]) - rotation.apply(SIM_TOOL_SHIFT), rotation)

    def flange_at_rest(self):
        rotation = to_rotation(self.tcp)
        return pose_from(np.asarray(self.tcp[:3]) - rotation.apply(SIM_TOOL_SHIFT), rotation)

    def publish_servol(self, pose, params, scale=1.0):
        self.target = list(pose)
        self.params = replace(params, max_speed=params.max_speed * scale, max_ang_speed=params.max_ang_speed * scale)
        self.published.append((self.clock.now(), list(pose), list(self.tcp), scale))
        if self.tick_delay:
            self.clock.advance(self.tick_delay)

    def integrate(self, dt):
        if self.target is None or self.ignore_servol:
            return
        p, params = np.asarray(self.tcp[:3]), self.params
        error = np.asarray(self.target[:3]) - p
        distance = float(np.linalg.norm(error))
        direction = error / distance if distance > 1e-9 else np.zeros(3)
        speed_limit = min(params.max_speed, math.sqrt(2.0 * params.accel * distance))
        desired = direction * speed_limit
        dv = desired - self.v
        step = params.accel * dt
        norm = float(np.linalg.norm(dv))
        self.v = desired if norm <= step else self.v + dv * (step / norm)
        move = self.v * dt
        if np.linalg.norm(move) > distance:
            move, self.v = error, np.zeros(3)
        current = to_rotation(self.tcp)
        turn = (current.inv() * to_rotation(self.target)).as_rotvec()
        angle = math.degrees(float(np.linalg.norm(turn)))
        limit = params.max_ang_speed * dt
        if angle > limit:
            turn *= limit / angle
        self.tcp = pose_from(p + move, current * Rotation.from_rotvec(turn))


class SimPerception:
    """카드가 보이는 조건(최소 거리, 시야각, 비스듬한 정도)을 만족할 때만 기하를 낸다. 지연과 잡음을 넣는다."""

    def __init__(self, clock, arm, card, *, true_calibration, rate_hz=10.0, latency_s=0.15, noise_mm=2.0,
                 min_depth_mm=170.0, fov_deg=35.0, min_grazing=0.15, seed=0, outliers=()):
        self.clock, self.arm, self.card, self.true_calibration = clock, arm, card, true_calibration
        self.period, self.latency, self.noise = 1.0 / rate_hz, latency_s, noise_mm
        self.min_depth, self.fov, self.min_grazing = min_depth_mm, math.radians(fov_deg), min_grazing
        self.rng = np.random.default_rng(seed)
        self.next_capture = 0.0
        self.queue = []
        self.history = []
        self.outliers = list(outliers)          # [(시각, 이동 mm 벡터)]
        self.blackouts = []                     # [(시작, 끝)] 강제로 안 보이는 구간
        clock.hooks.append(self.capture)

    def capture(self, dt):
        t = self.clock.now()
        if t < self.next_capture:
            return
        self.next_capture += self.period
        flange = self.arm.flange_at_rest()
        edge = self.card.edge_at(t)
        geometry = self.geometry(flange, edge, t)
        status = "OK" if geometry else "SHOW ONE COMPLETE CARD"
        self.queue.append((t + self.latency, Observation(t, geometry, status)))

    def visible(self, flange, edge, t):
        if any(a <= t <= b for a, b in self.blackouts):
            return False
        camera_position = np.asarray(flange[:3]) + to_rotation(flange).apply(self.true_calibration[:3, 3])
        axis = to_rotation(flange).apply(self.true_calibration[:3, :3] @ np.array([0.0, 0.0, 1.0]))
        to_card = np.asarray(edge) - camera_position
        distance = float(np.linalg.norm(to_card))
        if distance < self.min_depth:
            return False
        if math.acos(float(np.clip(np.dot(axis, to_card) / distance, -1, 1))) > self.fov:
            return False
        grazing = abs(float(np.dot(self.card.normal, to_card / distance)))
        return grazing >= self.min_grazing

    def geometry(self, flange, edge, t):
        if not self.visible(flange, edge, t):
            return None
        from card_follow import base_to_camera
        shift = np.zeros(3)
        for when, delta in self.outliers:
            if abs(t - when) < self.period * 0.6:
                shift = np.asarray(delta, float)
        inward, normal = self.card.inward, self.card.normal
        side = np.cross(normal, inward)
        center = edge + 42.8 * inward + shift
        corners = np.array([edge + shift - 27.0 * side, edge + shift + 27.0 * side,
                            edge + shift + 85.6 * inward + 27.0 * side, edge + shift + 85.6 * inward - 27.0 * side])
        corners = base_to_camera(corners, flange, self.true_calibration)
        corners += self.rng.normal(0, self.noise, corners.shape)
        center_cam = base_to_camera(center, flange, self.true_calibration)[0]
        rotation = to_rotation(flange) * Rotation.from_matrix(self.true_calibration[:3, :3])
        return {"corners_mm": corners, "center_mm": center_cam,
                "long_axis": rotation.inv().apply(inward), "normal": rotation.inv().apply(normal)}

    def poll(self):
        ready = [obs for due, obs in self.queue if due <= self.clock.now()]
        self.queue = [(due, obs) for due, obs in self.queue if due > self.clock.now()]
        return ready


def base_to_camera(points, flange, calibration):
    points = np.atleast_2d(np.asarray(points, dtype=float))
    flange_points = to_rotation(flange).inv().apply(points - np.asarray(flange[:3]))
    return (flange_points - calibration[:3, 3]) @ calibration[:3, :3]


def hand_eye_pair():
    """(진짜 보정, 추정 보정). 추정은 실측 검증 오차 크기만큼 어긋난다."""
    true = np.eye(4)
    true[:3, :3] = Rotation.from_euler("z", 180, degrees=True).as_matrix()
    true[:3, 3] = [24.9, 75.2, 22.6]
    estimated = true.copy()
    estimated[:3, :3] = Rotation.from_euler("xyz", [0.7, -0.5, 0.6], degrees=True).as_matrix() @ true[:3, :3]
    estimated[:3, 3] += [3.0, -3.5, 2.0]
    return true, estimated


SCENARIOS = ("still", "moving", "lost_far", "lost_near", "jump", "stall", "slow_camera", "no_motion")


def build_simulation(scenario="moving", params=None, *, latency_s=0.15, seed=0):
    params = params or Params()
    clock = SimClock()
    arm = SimArm(clock, SIM_VIEW)
    edge = np.array([736.0, -6.0, 188.0])
    inward = np.array([1.0, 0.0, -0.1]); inward /= np.linalg.norm(inward)
    normal = np.array([0.1, 0.0, 1.0]); normal -= np.dot(normal, inward) * inward; normal /= np.linalg.norm(normal)
    if scenario in ("moving", "slow_camera"):
        motion = lambda t: np.array([0.0, 25.0 * min(t, 2.0), 8.0 * min(t, 2.0)])      # 2초간 약 50 mm 이동 뒤 정지
    else:
        motion = lambda t: np.zeros(3)
    card = SimCard(edge, inward, normal, motion)
    true_calibration, calibration = hand_eye_pair()
    slow = scenario == "slow_camera"          # 실제 로그: CPU YOLO 로 관측이 약 0.6초에 한 번
    perception = SimPerception(clock, arm, card, true_calibration=true_calibration, rate_hz=1.7 if slow else 10.0,
                               latency_s=0.5 if slow else latency_s, noise_mm=4.0 if slow else 2.0, seed=seed)
    first = card_from_geometry(perception.geometry(arm.flange_at_rest(), edge, 0.0), arm.flange_at_rest(),
                               calibration, edge)      # 처음 관측(카드 확인 자세, 차단 구간 적용 전)
    if scenario == "lost_far":
        perception.blackouts = [(0.0, 100.0)]
    if scenario == "lost_near":
        perception.blackouts = [(1.2, 100.0)]
    if scenario == "jump":
        perception.outliers = [(0.6 + 0.1 * k, [0.0, 120.0, 0.0]) for k in range(12)]
    if scenario == "stall":
        arm.tick_delay = params.max_tick_s * 1.5
    if scenario == "no_motion":
        arm.ignore_servol = True          # 실제 로그: 스트림은 받지만 로봇이 안 움직임
    return clock, arm, perception, card, calibration, first


def run_simulation(scenario, params=None, **kwargs):
    params = params or Params()
    clock, arm, perception, card, calibration, first = build_simulation(scenario, params, **kwargs)
    log = RunLog(None)
    result = follow(arm, perception, SIM_VIEW, first, calibration, params, clock, log, say=lambda *_: None)
    return result, arm, card, clock, calibration


# ---------------------------------------------------------------------------------------------
