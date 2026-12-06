"""새 파지 계획을 기존 LabMotion에 연결한다. 생성만으로 장비를 움직이지 않는다."""
from dataclasses import dataclass
import json  # 별도 높이 설정을 추가로 읽지 않는지 검증하는 patch 연결점으로 유지한다.
import math
import time

import numpy as np
from scipy.spatial.transform import Rotation

import lab_drawer_space as space
from lab_tray_grasp import angles, check_grasp_clearance  # 비호출 검증용 모듈 속성은 유지한다.
from lab_tray_types import TrayUncertain


@dataclass(frozen=True)
class Reservation:
    level: int
    floor: dict
    occupancy: object
    placement: object
    observation: object = None  # 계획에 의해 변경되지 않은 실제 DrawerObservation 원자료


class TrayMotion:
    def __init__(self, motion, vision, calibration, floors, level_order, record, *, space_file=None):
        import lab_entry as lab

        self.lab, self.motion, self.vision, self.calibration = lab, motion, vision, calibration
        self.floors, self.level_order, self.record, self.space_file = floors, tuple(level_order), record, space_file
        reported_level = getattr(motion, "open_drawer_level", None)
        self.level = reported_level if type(reported_level) is int and reported_level in (1, 2) else None
        self.in_hand = getattr(motion, "tray_in_hand", False) is True
        self.pending, self.pushes = [], {}
        self.reason = ""
        self.max_plan_age_seconds = 15.
        self.rejected = {}
        self.method, self.trace = "center_normal", None
        self.session_active = False
        self._pending_records = []
        self.before_pick = None
        self.execution_error = None
        self.failed_labels = ()
        self.last_failures = ()

    def _store_failures(self, outcome):
        """최신 수납의 반환 실패 목록을 보존한다. 기록 여부는 별도 콜백만 확정한다."""
        values = outcome
        if values is None:
            values = getattr(self.motion, "last_failures", ())
        if isinstance(values, (tuple, list, set)) and all(isinstance(label, str) for label in values):
            self.failed_labels = tuple(dict.fromkeys(values))
            self.last_failures = self.failed_labels
            self.motion.last_failures = self.failed_labels
            if self.failed_labels:
                self.reason = "수납하지 못한 물품: " + ", ".join(self.failed_labels)


    def begin_session(self):
        """첫 겹침이 확인된 세션에만 활성화한다. 최초 일반 수납에는 적용하지 않는다."""
        if self.in_hand:
            raise RuntimeError("파지 상태에서 새 수납 세션을 시작할 수 없습니다.")
        self.session_active = True

    def session_level_order(self):
        if self.session_active and self.level is not None:
            return (self.level, *(level for level in self.level_order if level != self.level))
        return self.level_order

    def queue_record(self, label, kind, location):
        """원본 본체의 놓기 완료를 보존하되 성공 기록은 해당 층의 실제 닫기 뒤에 한다."""
        if not self.session_active or self.level is None:
            self.record(label, kind, location)
            return
        if location != f"drawer:main:level:{self.level}":
            # 층 전환의 chain_next 닫기는 원본 callback보다 먼저 수행된다.
            self.record(label, kind, location)
            return
        if any(entry[0] == label for entry in self._pending_records):
            raise RuntimeError(f"{label}: 중복 수납 대기를 차단했습니다.")
        self._pending_records.append((label, kind, location))
        if self.trace is not None:
            try:
                self.trace("placement_pending", method=self.method, label=label, kind=kind,
                           location=location, recorded=False)
            except OSError:
                pass  # 부가 로그가 원본 놓기 완료/기록 상태를 바꾸지 않는다.

    def _flush_records(self, level):
        location = f"drawer:main:level:{level}"
        for entry in tuple(self._pending_records):
            if entry[2] == location:
                self.record(*entry)
                self._pending_records.remove(entry)  # 기록 성공한 항목만 제거한다.

    def session_drawer(self, level, opening, **kwargs):
        if self.in_hand:
            raise RuntimeError("물품 파지 상태에서는 서랍을 자동으로 움직이지 않습니다.")
        if opening:
            if self.level == level:
                # 원본 open이 제공하던 트레이→관측 전 Safe Point 경유는 보존한다.
                self.motion.joint("서랍 Safe Point", self.lab.SAFE)
                return  # 같은 층 개방만 생략. 본체의 새 내부 관측/계획은 이어진다.
            if self.level is not None:
                self.close(chain_next=True)
            result = self.motion.drawer(level, True, **kwargs)
            self.level = level
            return result
        if self.level != level:
            raise RuntimeError("원본 수납과 열린 서랍 층이 일치하지 않습니다.")
        if kwargs.get("chain_next", False):
            return self.close(chain_next=True)
        # 원본 close의 서랍 밖 안전 철수는 보존하고 개폐 동작만 미룬다.
        self.motion.joint("서랍 Safe Point", self.lab.SAFE)
        # 전체 종료/보류는 close()가 실제 닫기를 수행한다.

    def close(self, *, chain_next=False):
        if self.in_hand:
            raise RuntimeError("물품 파지 상태에서는 서랍을 자동으로 닫지 않습니다.")
        if self.level is not None:
            level = self.level
            self.motion.drawer(level, False, **({"chain_next": True} if chain_next else {}))
            self.level = None
            self._flush_records(level)
            for label in self.pending:
                self.record(label, "BELONGING", f"drawer:main:level:{level}")
            self.pending.clear()

    def park(self):
        """계산상 보류일 때만 닫고 기록한다. 이동 예외/비상정지에는 자동 호출하지 않는다."""
        had_level = self.level is not None
        self.close()
        if not had_level:
            self.motion.joint("재배치 대기 Safe Point", self.lab.SAFE)

    def store_items_original(self, observation, correction, record):
        """부분 수납 뒤에도 원본 본체로 재관측한 일반 파지를 실행한다."""
        if self.in_hand:
            raise RuntimeError("파지 상태에서는 다음 물품 수납을 시작하지 않습니다.")
        if observation.scan_error or observation.scan_detections is None:
            raise TrayUncertain(observation.scan_error or "공통 물품 스캔 결과가 없습니다.")
        if not self.session_active:
            if self.level is not None:
                raise RuntimeError("일반 수납 인계 전 열린 서랍 상태를 확인해 주세요.")
            if self.before_pick is None:
                outcome = self.motion.store_items_planned(observation.scan_detections, self.level_order, self.floors,
                                                         self.vision, self.calibration, correction, record)
            else:
                from lab_tray_original import SessionStoreAdapter
                outcome = SessionStoreAdapter(self, observation=observation).run(
                    observation.scan_detections, correction, record)
            self._store_failures(outcome)
            return
        from lab_tray_original import SessionStoreAdapter
        placed = []
        def placed_record(label, kind, location):
            self.queue_record(label, kind, location)
            placed.append(label)
        outcome = SessionStoreAdapter(self, observation=observation).run(observation.scan_detections, correction, placed_record)
        self._store_failures(outcome)
        return tuple(placed)

    def store_overlap(self, plans, observation, correction):
        """상부 한 개의 실제 놓기 완료 후 반환한다. 세션 기록은 마지막 닫기 뒤 확정한다."""
        from lab_tray_original import OverlapStoreAdapter
        if self.in_hand or (self.level is not None and not self.session_active):
            raise RuntimeError("원본 겹침 수납 인계 전 파지/서랍 상태를 확인해 주세요.")
        if self.floors is None:
            self.floors = space.load_space(self.space_file)
        self.reason = ""
        for plan in plans:
            self.validate_plan(plan, self.session_level_order()[0])
            source = next(sample.center for sample in observation.items if sample.label == plan.label)
            placed = []
            def placed_record(label, kind, location):
                self.queue_record(label, kind, location)
                placed.append(label)
            outcome = OverlapStoreAdapter(self, plan, source, observation=observation).run(correction, placed_record)
            self._store_failures(outcome)
            if placed:
                return plan.label
        if not self.reason:
            self.reason = "서랍에 수납할 공간이 없습니다."
        return None

    # 아래 shape/place_poses/find_slots/refresh_slot/execute는 이전 별도 계획 경로의
    # 계산/비교 API로 보관한다. 기존 검사가 직접 호출하므로 정의는 유지하며,
    # 실제 store_tray 경로는 위 원본 본체 어댑터만 실행한다.
    @staticmethod
    def shape(plan):
        x = Rotation.from_euler("ZYZ", plan.aligned[3:], degrees=True).apply([1., 0., 0.])
        return space.ItemShape(plan.label, plan.footprint, plan.opening_mm,
                               math.degrees(math.atan2(x[1], x[0])), plan.width_mm)

    def place_poses(self, plan, floor, placement):
        a, b, c = space.floor_plane(floor)
        turn = Rotation.from_euler("z", placement.rotation_deg, degrees=True)
        vertices = turn.apply(plan.stored_vertices)
        x, y = placement.xy
        # TCP와 물체 바닥 사이의 전체 상대 자세를 사용한다. 예전 hold_offset을 복사하지 않는다.
        z = float(np.max(a * (x + vertices[:, 0]) + b * (y + vertices[:, 1]) + c - vertices[:, 2]))
        rotation = turn * Rotation.from_euler("ZYZ", plan.aligned[3:], degrees=True)
        release = [float(x), float(y), z + self.motion.place_gap_mm, *angles(rotation)]
        above = [*release[:2], release[2] + self.lab.PLACE_ABOVE_MM, *release[3:]]
        return above, release

    def _reachable(self, plan, floor, placement):
        return all(self.motion.pose_reachable(pose) for pose in self.place_poses(plan, floor, placement))

    def validate_plan(self, plan, level):
        """기존 출근 prepare_picks의 종류·폭·윤곽·관측 높이 조건을 적용한다."""
        if plan.label not in self.lab.ITEMS:
            raise TrayUncertain("트레이에 지원하지 않는 물품이 있습니다.")
        if (not math.isfinite(plan.width_mm) or not 0. < plan.width_mm <= self.lab.RG2_MAX_OPENING_MM - self.lab.ITEM_OPENING_MARGIN_MM
                or not math.isfinite(plan.opening_mm)
                or not plan.width_mm + self.lab.ITEM_OPENING_MARGIN_MM <= plan.opening_mm <= self.lab.RG2_MAX_OPENING_MM):
            raise TrayUncertain(f"{plan.label}: RG2 파지 폭/개방 폭을 확인해 주세요.")
        vertices = np.asarray(plan.stored_vertices, float)
        if len(plan.footprint) < 3 or vertices.shape != (8, 3) or not np.isfinite(vertices).all():
            raise TrayUncertain(f"{plan.label}: 수납 윤곽 또는 정렬 후 물품 자세가 유효하지 않습니다.")
        # 기존 출근 prepare_picks와 같은 윗면 높이 범위. 별도 서랍 예외 설정은 읽지 않는다.
        teaching = self.motion.teaching
        if isinstance(teaching, dict):
            bottom = min(teaching[n]["tcp"][2] for n in ("tray_corner_a", "tray_corner_b"))
            axis = Rotation.from_euler("ZYZ", plan.pick[3:], degrees=True).apply([0., 0., 1.])
            top = np.asarray(plan.pick[:3]) - plan.depth_mm * axis
            if not bottom - 8. <= top[2] <= bottom + 130.:
                raise TrayUncertain(f"{plan.label}의 깊이 또는 높이를 재확인해 주세요.")

    def build_occupancy(self, floor, observation):
        occupancy = space.build_occupancy(floor, observation, unknown_blocks=False)
        occupancy.push_directions = self.lab.PUSH_SIDE_DIRECTIONS
        return occupancy

    def find_slot(self, plan):
        """단일 물품 호출 호환. 복수 후보는 기존 plan_items 방식으로 처리한다."""
        result = self.find_slots([plan])
        return None if result is None else result[1]

    def find_slots(self, plans):
        """상부 후보들을 기존 배치 함수에 전달해 들어갈 수 있는 것부터 한 개 선택한다."""
        self.rejected = {}
        if self.floors is None:
            try:
                self.floors = space.load_space(self.space_file)
            except (OSError, ValueError, TypeError, space.SpaceError) as error:
                self.reason = f"서랍 바닥 교시를 확인할 수 없습니다: {error}"
                return None
        order = ((self.level,) if self.level is not None else ()) + tuple(lv for lv in self.level_order if lv != self.level)
        for level in order:
            if level not in self.floors:
                self.reason = f"{level}층 서랍 바닥 교시가 없습니다."
                continue
            eligible = []
            for plan in plans:
                try:
                    self.validate_plan(plan, level)
                    eligible.append(plan)
                except TrayUncertain as error:
                    self.rejected[plan.label] = str(error)
            if not eligible:
                continue
            if self.level != level:
                self.close(chain_next=True)
                self.motion.drawer(level, True)
                self.level = level
            floor = self.floors[level]
            while True:
                self.motion.joint(f"{level}층 서랍 관측 자세", floor["observe_joints"])
                time.sleep(self.lab.DRAWER_OBSERVE_SETTLE_SECONDS)
                observation = self.vision.observe_drawer(self.motion.robot, self.calibration, floor)
                occupancy = self.build_occupancy(floor, observation)
                self.motion.save_occupancy_image(level, floor, occupancy)
                self.motion.save_observation(level, observation)
                self.motion.report_push_result(space, occupancy)
                if not occupancy.trusted:
                    self.reason = "서랍 안쪽 관측을 신뢰할 수 없습니다."
                    break
                # 기존 출근과 같이 실제 관측에서 새 계획 지도를 만든다. 원관측 지도는 보존.
                planning = self.build_occupancy(floor, observation)
                shapes = [self.shape(plan) for plan in eligible]
                accept = lambda index, placement: self._reachable(eligible[index], floor, placement)
                if self.motion.wall_push and self.pushes.get(level, 0) < self.lab.MAX_PUSHES_PER_LEVEL:
                    steps, failed = space.plan_items_with_push(
                        planning, shapes, pushable_labels=self.motion.pushable_labels, accept=accept,
                        accept_push=lambda push: self.motion.push_reachable(floor, push))
                else:
                    placements, failed = space.plan_items(planning, shapes, accept=accept)
                    steps = [("place", i, placement) for i, placement in placements.items()]
                for index, reason in failed.items():
                    self.rejected[eligible[index].label] = f"{level}층: {reason}"
                if not steps:
                    self.reason = "; ".join(self.rejected.values()) or f"{level}층: 빈자리를 찾지 못했습니다."
                    break
                step = steps[0]
                if step[0] == "place":
                    return eligible[step[1]], Reservation(level, floor, occupancy, step[2], observation)
                push = step[1]
                moved = occupancy.objects[push.object_index]
                self.motion.pending_push = (push, moved.polygon.mean(axis=0) if moved.center is None else np.asarray(moved.center, float), moved.label)
                if self.motion.execute_push(floor, push) is False:
                    self.motion.wall_push = False
                self.pushes[level] = self.pushes.get(level, 0) + 1
                # 밀기 후 반드시 새 점유 관측. 기존 계획으로 그대로 집지 않는다.
        self.close()
        if self.rejected:
            self.reason = "; ".join(self.rejected.values())
        return None

    def refresh_slot(self, plan, reservation):
        """트레이 재관측 후 새 파지 자세로 수납 공간을 다시 계산한다. 서랍은 변하지 않았다."""
        self.validate_plan(plan, reservation.level)
        if reservation.observation is None:
            raise TrayUncertain("서랍 원관측 자료가 없어 빈자리를 다시 확인해야 합니다.")
        occupancy = self.build_occupancy(reservation.floor, reservation.observation)
        if not occupancy.trusted:
            raise TrayUncertain("서랍 원관측 자료를 신뢰할 수 없습니다.")
        placements, failed = space.plan_items(
            occupancy, [self.shape(plan)],
            accept=lambda index, p: self._reachable(plan, reservation.floor, p))
        if 0 not in placements:
            raise TrayUncertain(f"새 파지 자세의 수납 공간을 확보하지 못했습니다: {failed.get(0, '')}")
        return Reservation(reservation.level, reservation.floor, reservation.occupancy, placements[0], reservation.observation)

    def execute(self, plan, reservation, observation, analysis, table_z, geometry, clearance_check=None):

        self.validate_plan(plan, reservation.level)  # 최종 갱신 계획도 집기 전에 동일 검증
        robot = self.motion.robot
        if observation is not None:
            centers = {sample.label: np.asarray(sample.center) for sample in observation.items}
            if plan.label in centers:
                for label, center in centers.items():
                    if label == plan.label:
                        continue
                    gap = float(np.linalg.norm(center[:2] - centers[plan.label][:2]))
                    if gap < self.lab.NEIGHBOR_WARNING_MM:
                        print(f"[경고] {plan.label}와 {label}가 {gap:.0f} mm로 가깝습니다. "
                              "그리퍼가 이웃 물품에 닿을 수 있어 그대로 진행합니다.", flush=True)
        # 기존 store_items_planned와 같은 순서: 접근 → 벌림 → 1초 → 25 mm/s 파지 하강.
        current, _ = robot.tcp()
        robot.move_camera_view(current, list(plan.approach))
        self.motion.open_for_item(math.ceil(plan.opening_mm * 10.), plan.label)
        time.sleep(1.)
        self.motion.line(list(plan.pick), speed=25.)
        # 그리퍼 명령 도중 오류도 '잡고 있을 수 있음'으로 취급한다.
        self.in_hand = True
        self.motion.grip_item(plan.label)
        self.motion.line(list(plan.lift))  # 기울기 유지, BASE 수직 상승
        self.motion.line(list(plan.aligned))  # 공중에서만 자세 정렬
        self.motion.joint("서랍 Safe Point", self.lab.SAFE)
        above, release = self.place_poses(plan, reservation.floor, reservation.placement)
        current, _ = robot.tcp()
        robot.move_camera_view(current, above)
        self.motion.line([*release[:2], release[2] + self.lab.PLACE_HOVER_MM, *release[3:]], speed=35.)
        self.motion.lower_to_place(release)
        time.sleep(self.lab.PLACE_SETTLE_SECONDS)
        robot.gripper(str(math.ceil(plan.opening_mm * 10.)))
        self.in_hand = False
        time.sleep(self.lab.PLACE_SETTLE_SECONDS)
        self.motion.line(above)
        self.pending.append(plan.label)
