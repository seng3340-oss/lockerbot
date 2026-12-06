"""겹침 파지만 주입하고 원본 출근의 계획 수납 본체를 직접 실행하는 어댑터."""
import math
import sys
from functools import partial
import numpy as np

from lab_entry import LabMotion, tcp_for_contact
from lab_entry_vision import ItemDetection


OVERLAP_PICK_POSITION_OFFSET_MM = 20.


def overlap_execution_poses(plan):
    """사용자가 확인한 겹침 파지 위치 오차만 보정한다. 파지/수납 모델은 유지한다.

    TCP +Z는 기울어진 물체 안쪽이다. 원본 접촉점 함수의 음수 correction으로
    그 방향에 20 mm 이동한다. 실제로 20 mm 더 깊게 쥐는 모델 변경이 아니므로
    nominal plan의 depth/object_in_tcp/stored_vertices/footprint는 수정하지 않는다.
    """
    pick = tuple(tcp_for_contact(plan.pick[:3], plan.pick[3:], -OVERLAP_PICK_POSITION_OFFSET_MM))
    # 파지 후에는 기울기를 유지하며 BASE 수직 상승하고, 원래 안전 높이에서 정렬한다.
    lift = (*pick[:2], *plan.lift[2:])
    aligned = (*lift[:3], *plan.aligned[3:])
    return pick, lift, aligned



class _ReleaseTracker:
    def __init__(self, adapter):
        self.adapter = adapter

    def __getattr__(self, name):
        value = getattr(self.adapter.owner.motion.robot, name)
        return partial(self.adapter._call, value) if callable(value) else value

    def gripper(self, command):
        result = self.adapter._call(self.adapter.owner.motion.robot.gripper, command)
        if self.adapter.owner.in_hand and command == str(self.adapter.opening):
            self.adapter.owner.in_hand = False
            self.adapter._sync_state()
        return result


class SessionStoreAdapter:
    """세션의 열림/기록 상태만 연결하고 원본 계획 수납 본체를 직접 실행한다."""
    def __init__(self, owner, observation=None):
        if owner.in_hand:
            raise RuntimeError("파지 상태에서는 새 수납 실행을 시작할 수 없습니다.")
        object.__setattr__(self, "owner", owner)
        object.__setattr__(self, "opening", None)
        object.__setattr__(self, "observation", observation)
        object.__setattr__(self, "_failure", None)
        object.__setattr__(self, "_pending_pick_label", None)
        object.__setattr__(self, "_ambient_exception", None)
        object.__setattr__(self, "robot", _ReleaseTracker(self))
        owner.execution_error = None
        owner.motion.tray_execution_error = None
        self._sync_state()

    def __getattr__(self, name):
        value = getattr(self.owner.motion, name)
        return partial(self._call, value) if callable(value) else value

    def __setattr__(self, name, value):
        if name in {"owner", "opening", "robot", "plan", "execution_poses", "after_grip", "lifted", "item",
                    "observation", "_failure", "_pending_pick_label", "_ambient_exception"}:
            object.__setattr__(self, name, value)
        else:
            setattr(self.owner.motion, name, value)

    def _sync_state(self, *, drawer=False):
        """실제 동작을 추가하지 않고 호출부가 읽을 수 있는 상태만 전달한다."""
        self.owner.motion.tray_in_hand = self.owner.in_hand
        if drawer:
            self.owner.motion.open_drawer_level = self.owner.level

    def _remember_failure(self, error):
        if self._failure is None:
            self._failure = error
            self.owner.execution_error = error
            self.owner.motion.tray_execution_error = error
            self.owner.reason = str(error)
            reported = getattr(self.owner.motion, "open_drawer_level", object())
            if reported is None or type(reported) is int and reported in (1, 2):
                self.owner.level = reported
        self._sync_state()

    def _call(self, function, *args, **kwargs):
        if self._failure is not None:
            raise self._failure
        try:
            return function(*args, **kwargs)
        except BaseException as error:
            self._remember_failure(error)
            raise

    def _before_pick(self, label):
        hook = getattr(self.owner, "before_pick", None)
        if hook is not None:
            if self.observation is None:
                error = ValueError("실제 파지 직전 검사에 원 관측 자료가 필요합니다.")
                self._remember_failure(error)
                raise error
            self._call(hook, self.observation, label)

    def _observe_cleanup_error(self):
        """원본 operator/sleep 등의 예외도 cleanup 실행 전에 보존한다.

        바깥 호출자의 except 문맥에서 시작한 정상 실행은 그 기존 예외를 실패로 보지 않는다.
        """
        error = sys.exc_info()[1]
        if error is not None and error is not self._ambient_exception:
            self._remember_failure(error)

    def retreat_to_safe(self, floor=None):
        # 최신 본체의 except/finally가 호출해도 오류 후 자동 해제·철수는 시작하지 않는다.
        self._observe_cleanup_error()
        if self._failure is not None or self.owner.in_hand:
            return None
        return self._call(self.owner.motion.retreat_to_safe, floor)

    def drawer(self, level, opening, **kwargs):
        if not opening:
            self._observe_cleanup_error()
        if self._failure is not None or self.owner.in_hand:
            return None  # 원래 예외를 닫기/상태 오류로 가리지 않는다.
        if self.owner.session_active:
            result = self._call(self.owner.session_drawer, level, opening, **kwargs)
        else:
            result = self._call(self.owner.motion.drawer, level, opening, **kwargs)
            self.owner.level = level if opening else None
        self._sync_state(drawer=True)
        return result

    def open_for_item(self, opening, label):
        self.opening = opening
        result = self._call(self.owner.motion.open_for_item, opening, label)
        self._pending_pick_label = label
        return result

    def line(self, target, *, speed=35.):
        if self._pending_pick_label is not None and not self.owner.in_hand:
            self._before_pick(self._pending_pick_label)
            self._pending_pick_label = None
        return self._call(self.owner.motion.line, target, speed=speed)

    def grip_item(self, label):
        self._before_pick(label)
        self.owner.in_hand = True
        self._sync_state()
        return self._call(self.owner.motion.grip_item, label)

    def run(self, detections, correction, record):
        return self.run_callback(lambda: LabMotion.store_items_planned(
            self, detections, self.owner.session_level_order(), self.owner.floors,
            self.owner.vision, self.owner.calibration, correction, record))

    def run_callback(self, function):
        """명시적으로 이 guarded self를 쓰는 기존 수납 콜백의 동일 오류 계약."""
        if self._failure is not None:
            raise self._failure
        self._ambient_exception = sys.exc_info()[1]
        try:
            result = function()
        except BaseException as error:
            self._remember_failure(error)
            raise self._failure
        if self._failure is not None:
            raise self._failure  # 원본 본체가 item 예외를 잡고 반환해도 동일 오류를 전달한다.
        if self.owner.in_hand:
            error = RuntimeError("수납 본체가 파지 상태로 반환했습니다. 자동 복구를 중단합니다.")
            self._remember_failure(error)
            raise error
        return result


class OverlapStoreAdapter(SessionStoreAdapter):
    """겹침 파지만 주입한다. 서랍·계획·놓기는 원본 본체가 수행한다."""
    def __init__(self, owner, plan, source_xyz, observation=None):
        super().__init__(owner, observation=observation)
        self.plan = plan
        self.execution_poses = overlap_execution_poses(plan)
        self.opening = math.ceil(plan.opening_mm * 10.)
        self.after_grip = False
        self.item = ItemDetection(plan.label, tuple(map(float, source_xyz)), plan.width_mm, None,
                                  tuple(tuple(map(float, p)) for p in plan.footprint))

    def prepare_picks(self, detections, correction):
        # 원본 종류/높이/폭/윤곽 검증과 깊이 계산을 그대로 실행한 뒤 겹침 파지만 주입한다.
        picks, seen = LabMotion.prepare_picks(self.owner.motion, detections, correction)
        if not picks:
            return picks, seen
        pick = picks[0]
        pick.update(pick=list(self.execution_poses[0]), above=list(self.plan.approach),
                    angles=list(self.plan.aligned[3:]), opening=self.opening,
                    hold_offset=-float(np.min(self.plan.stored_vertices[:, 2])))
        # 깊이/hold_offset은 기존 계산값이다. +20은 실행 위치에 한 번만 적용한다.
        print(f"[겹침 파지 적용] {self.plan.label}: 계산 깊이 {self.plan.depth_mm:.1f} mm 유지, "
              f"계산 pick={self.plan.pick}, 물체 방향 위치 보정 +{OVERLAP_PICK_POSITION_OFFSET_MM:g} mm, "
              f"최종 pick={self.execution_poses[0]}, lift={self.execution_poses[1]}, "
              f"aligned={self.execution_poses[2]}, 수납 hold_offset={pick['hold_offset']:.3f} mm 유지", flush=True)
        trace = getattr(self.owner, "trace", None)
        if trace is not None:
            try:
                trace("grasp_plan", method=self.owner.method, label=self.plan.label,
                      nominal_pick=self.plan.pick, pick=self.execution_poses[0],
                      lift=self.execution_poses[1], aligned=self.execution_poses[2],
                      offset_mm=OVERLAP_PICK_POSITION_OFFSET_MM,
                      opening_mm=self.plan.opening_mm, hold_offset=pick["hold_offset"])
            except OSError:
                pass  # 부가 파지 진단 저장으로 원본 수납을 바꾸지 않는다.
        return picks, seen


    def grip_item(self, label):
        result = super().grip_item(label)
        self.after_grip = True
        return result

    def line(self, target, *, speed=35.):
        if self.after_grip:
            if tuple(target) != self.plan.approach:
                error = RuntimeError("원본 수납의 파지 후 상승 연결점이 변경되었습니다.")
                self._remember_failure(error)
                raise error
            self._call(self.owner.motion.line, list(self.execution_poses[1]), speed=speed)
            self._call(self.owner.motion.line, list(self.execution_poses[2]), speed=speed)
            self.after_grip = False
            return
        return super().line(target, speed=speed)

    def run(self, correction, record):
        # 새 일반 수납 복사본 없이 Git의 원본 본체를 직접 실행한다.
        return super().run([self.item], correction, record)
