"""카드 기울기를 제한하지 않고 접근 경로를 검사하는 집기 시험."""

from dataclasses import replace
import math
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .track_card import angular_error
from .track_card_v2 import ApproachRobot, PathRejected, ROTATION_SPEED
from .track_card_v3 import (
    PATH_TIMEOUT_SECONDS,
    PRE_GRASP_SPEED,
    arguments,
    execute_grasp,
    grasp_round_trip,
    log_grasp_target,
    make_grasp_plan,
    opposite_grasp_roll,
    recheck_card,
    run,
)

STANDBY = 1
MOVING = 2
QUICK_STOP = 1
STANDBY_WAIT_SECONDS = 3.0
RETREAT_SPEED_MM_S = 18.0
APPROACH_STANDOFF_MM = 100.0
APPROACH_MIN_TRAVEL_MM = 10.0
ARRIVAL_CHECK_SECONDS = 0.75
ARRIVAL_POLL_SECONDS = 0.05
# 848×480에서 D435i의 명목 최소 깊이는 195 mm다.
CLOSE_CAMERA_SIZE = (848, 480)
MIN_CARD_DEPTH_MM = 210


class MoveArrivalMismatch(RuntimeError):
    """MoveL 응답 후 대기 상태에서 목표 손끝 자세가 확인되지 않았다."""


class GraspRobotV4(ApproachRobot):
    def __init__(self, prefix):
        from dsr_msgs2.srv import MoveStop

        super().__init__(prefix)
        try:
            service_path = f"{prefix}/motion/move_stop"
            client = self.node.create_client(MoveStop, service_path)
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError(f"이동 정지 서비스에 연결하지 못했어. {service_path}")
            self.client["move_stop"] = client, MoveStop
        except BaseException:
            self.close()
            raise

    def move(self, destination, *, speed_mm_s):
        # 느리게 복귀할 때도 진행 중인 정상 이동을 15초에서 끊지 않는다.
        current, _ = self.tcp()
        travel_seconds = math.dist(current[:3], destination[:3]) / speed_mm_s
        turn_seconds = angular_error(current, destination) / ROTATION_SPEED
        timeout = max(15, travel_seconds + turn_seconds + 8)
        super().move(destination, speed_mm_s=speed_mm_s, timeout=timeout)


def make_plan(home, card):
    return make_grasp_plan(home, card, require_downward=False)


def approach_staging_pose(home, target):
    """시작 방향을 유지하며 집기점 약 100 mm 앞까지 먼저 접근한다."""
    offset = target.edge - np.asarray(home[:3], dtype=float)
    distance = float(np.linalg.norm(offset))
    travel = distance - APPROACH_STANDOFF_MM
    if travel < APPROACH_MIN_TRAVEL_MM:
        return home
    return [*(np.asarray(home[:3]) + offset * (travel / distance)), *home[3:]]


def select_grasp_route(
    robot, stage, plan, *, return_home=None, allow_clockwise_j6=False, align_in_place=True,
):
    """근처에 도착한 자세에서 손목을 맞추고 집기·복귀하는 경로를 찾는다."""
    reasons = []
    for label, candidate in (("기본 방향", plan), ("반대 방향", opposite_grasp_roll(plan))):
        if align_in_place:
            # 버전 4에서는 제자리에서 먼저 손목 방향을 맞춘다.
            wrist = [*stage[:3], *candidate.pre_grasp[3:]]
            candidate = replace(candidate, alignment=wrist)
        path = grasp_round_trip(stage, candidate)
        if return_home is not None:
            path = (*path, return_home)
        try:
            if robot.check_segments(
                stage, path, deadline=time.monotonic() + PATH_TIMEOUT_SECONDS,
                j6_ccw_segments=0 if allow_clockwise_j6 else (3 if align_in_place else 2),
            ):
                return candidate
        except PathRejected as error:
            reasons.append(f"{label} [{error}]")
        else:
            reasons.append(f"{label} [검사 시간 초과]")

    raise PathRejected(f"2단계 집기 경로 보류. {' | '.join(reasons)}")


def pose_on_segment(pose, start, end):
    """정지 위치가 방금 계획한 MoveL 경로 부근에 있는지 확인한다."""
    xyz = np.asarray(start[:3], dtype=float)
    delta = np.asarray(end[:3], dtype=float) - xyz
    position = np.asarray(pose[:3], dtype=float)
    base_rotation = Rotation.from_euler("ZYZ", start[3:], degrees=True)
    end_rotation = Rotation.from_euler("ZYZ", end[3:], degrees=True)
    rotation_delta = (base_rotation.inv() * end_rotation).as_rotvec()
    travel_squared = float(delta @ delta)

    if travel_squared > 1:
        progress = float((position - xyz) @ delta) / travel_squared
    else:
        # 위치가 거의 같다면 회전이 얼마나 진행됐는지로 검사한다.
        current_rotation = Rotation.from_euler("ZYZ", pose[3:], degrees=True)
        current_delta = (base_rotation.inv() * current_rotation).as_rotvec()
        total_rotation = float(rotation_delta @ rotation_delta)
        progress = (
            float(current_delta @ rotation_delta) / total_rotation if total_rotation > 1e-8 else 0.0
        )
    fraction = float(np.clip(progress, 0.0, 1.0))
    expected_xyz = xyz + fraction * delta
    expected_rotation = base_rotation * Rotation.from_rotvec(fraction * rotation_delta)
    current_rotation = Rotation.from_euler("ZYZ", pose[3:], degrees=True)
    turn_error = math.degrees((expected_rotation.inv() * current_rotation).magnitude())
    return math.dist(position, expected_xyz) <= 5.0 and turn_error <= 5.0


def stop_if_needed(robot):
    """앱의 이동 오류를 처리한다. 보호 상태에는 복귀를 시작하지 않는다."""
    try:
        state = robot.request("state", timeout=0.8).robot_state
    except RuntimeError:
        # 상태를 읽지 못한 상황에서는 정지만 요청하고 복귀는 보류한다.
        robot.request("move_stop", timeout=1.0, stop_mode=QUICK_STOP)
        raise RuntimeError("현재 로봇 상태를 읽지 못했어. 정지만 요청하고 복귀를 보류했어.")

    if state == MOVING:
        robot.request("move_stop", timeout=1.0, stop_mode=QUICK_STOP)
        deadline = time.monotonic() + STANDBY_WAIT_SECONDS
        while state == MOVING and time.monotonic() < deadline:
            state = robot.request("state", timeout=0.8).robot_state
            if state == MOVING:
                time.sleep(0.05)

    if state != STANDBY:
        raise RuntimeError(f"로봇 상태 {state}. 자동 복귀를 보류했어. 컨트롤러를 확인해 줘.")


def verify_move_arrival(robot, destination):
    """동기 MoveL 응답 뒤 실제 상태와 TCP가 목표에 도달했는지 확인한다."""
    deadline = time.monotonic() + ARRIVAL_CHECK_SECONDS
    while True:
        state = robot.request("state", timeout=0.8).robot_state
        if state not in (STANDBY, MOVING):
            raise RuntimeError(f"이동 응답 후 로봇이 대기할 수 없는 상태야 (상태 {state}).")

        if state == STANDBY:
            actual, _ = robot.tcp()
            offset = math.dist(actual[:3], destination[:3])
            turn = angular_error(actual, destination)
            if offset <= 2.0 and turn <= 1.0:
                return

        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        time.sleep(min(ARRIVAL_POLL_SECONDS, remaining))

    if state == MOVING:
        raise RuntimeError("MoveL 응답이 왔지만 로봇이 아직 움직이고 있어.")
    goal_xyz = ", ".join(f"{point:.2f}" for point in destination[:3])
    actual_xyz = ", ".join(f"{point:.2f}" for point in actual[:3])
    raise MoveArrivalMismatch(
        f"도착 확인 실패. 목표 XYZ ({goal_xyz}), 실제 XYZ ({actual_xyz}) mm. "
        f"위치 오차 {offset:.2f} mm (허용 2 mm), 회전 오차 {turn:.2f}° (허용 1°)."
    )


def retreat_after_failure(robot, start, destination, retreat):
    """정지 위치에서 검증된 접근 경로를 거쳐 집기 시작점으로 돌아온다."""
    stop_if_needed(robot)
    current, _ = robot.tcp()
    if not pose_on_segment(current, start, destination):
        raise RuntimeError("정지 위치가 계획한 경로를 벗어나 자동 복귀를 보류했어.")

    # 이미 도달한 점은 건너뛴다. 관절 경로는 현재 정지점부터 다시 계산한다.
    remaining = []
    previous = current
    for point in retreat:
        if math.dist(previous[:3], point[:3]) > 2.0 or angular_error(previous, point) > 1.0:
            remaining.append(point)
            previous = point
    if not remaining:
        return
    if not robot.check_segments(
        current, remaining, deadline=time.monotonic() + PATH_TIMEOUT_SECONDS,
    ):
        raise RuntimeError("복귀 경로 검사 시간이 지나 자동 복귀를 보류했어.")

    for point in remaining:
        robot.require_standby()
        try:
            robot.move(point, speed_mm_s=RETREAT_SPEED_MM_S)
            verify_move_arrival(robot, point)
        except RuntimeError:
            stop_if_needed(robot)
            raise


def move_with_recovery(robot, destination, speed, retreat):
    robot.require_standby()
    start, _ = robot.tcp()
    try:
        robot.move(destination, speed_mm_s=speed)
        verify_move_arrival(robot, destination)
    except KeyboardInterrupt:
        # 사용자가 끝낸 시험에서는 정지만 요청한다.
        stop_if_needed(robot)
        raise
    except RuntimeError as motion_error:
        print(f"[이동 중단] {motion_error}", flush=True)
        try:
            retreat_after_failure(robot, start, destination, retreat)
        except RuntimeError as recovery_error:
            raise RuntimeError(f"집기 시험 중단. {recovery_error}") from motion_error
        if isinstance(motion_error, MoveArrivalMismatch):
            raise MoveArrivalMismatch(f"시작 자세로 복귀했어. {motion_error}") from motion_error
        raise RuntimeError("시작 자세로 복귀했어. 이번 집기 시험을 종료해.") from motion_error


def execute_with_recovery(
    robot, home, plan, *, return_home=None, release_at_end=True,
    pre_grasp_speed=PRE_GRASP_SPEED,
):
    def move_step(destination, speed, retreat):
        if return_home is not None and retreat[-1] != return_home:
            retreat = (*retreat, return_home)
        move_with_recovery(robot, destination, speed, retreat)

    execute_grasp(
        robot, home, plan, move_step=move_step, return_home=return_home,
        release_at_end=release_at_end, pre_grasp_speed=pre_grasp_speed,
    )


def attempt(robot, home, plan, target, read_fresh_observations):
    log_grasp_target(home, target)
    stage = approach_staging_pose(home, target)
    return_home = home if stage is not home else None
    if return_home is not None:
        print("[1단계] 손목 방향을 유지한 채 접근할 경로만 검사 중...", flush=True)
        if not robot.check_segments(
            home, (stage, home), deadline=time.monotonic() + PATH_TIMEOUT_SECONDS,
        ):
            return "STAGING PATH CHECK TIMED OUT"

        problem = recheck_card(home, target, read_fresh_observations())
        if problem:
            return problem
        robot.require_path_start(home)
        print(f"[1단계] 집기점 {APPROACH_STANDOFF_MM:.0f} mm 앞까지 이동.", flush=True)
        try:
            move_with_recovery(robot, stage, PRE_GRASP_SPEED, (home,))
        except MoveArrivalMismatch as error:
            raise PathRejected(f"1단계 접근 보류. {error}") from error
    else:
        print("[1단계] 집기점이 가까워 10 mm 미만의 접근 이동을 생략해.", flush=True)

    print("[2단계] 현재 자세에서 손목 정렬·집기·복귀 경로 검사 중...", flush=True)
    try:
        route = select_grasp_route(robot, stage, plan, return_home=return_home)
    except PathRejected:
        if return_home is not None:
            robot.require_path_start(stage)
            move_with_recovery(robot, home, RETREAT_SPEED_MM_S, (home,))
        raise

    problem = recheck_card(home, target, read_fresh_observations())
    robot.require_path_start(stage)
    if problem:
        if return_home is not None:
            move_with_recovery(robot, home, RETREAT_SPEED_MM_S, (home,))
        return problem

    print("[2단계] 손끝 위치를 유지한 채 카드 축에 맞춘 뒤 집기.", flush=True)
    execute_with_recovery(robot, stage, route, return_home=return_home)
    return None


if __name__ == "__main__":
    try:
        run(
            arguments(__doc__), robot_factory=GraspRobotV4,
            make_plan=make_plan, attempt=attempt, window="Card grasp test v4",
            require_lower_half=False, camera_size=CLOSE_CAMERA_SIZE,
            min_depth_mm=MIN_CARD_DEPTH_MM, recapture_on_pose_change=True,
        )
    except KeyboardInterrupt:
        pass
    except (ImportError, KeyError, OSError, RuntimeError, ValueError) as error:
        sys.exit(str(error))
