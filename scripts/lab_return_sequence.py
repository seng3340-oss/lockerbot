"""외출·퇴근의 현재 파지 가능 순서 선정과 본인 보관 물품의 임시 밀기·위치 원복."""

from dataclasses import replace
import math

import cv2
import numpy as np

from lab_departure import ItemMotionError, grasp_clearance_reason, grasp_parameters, return_pick_plan
from lab_push_monitor import PushUnavailable
from lab_return_press import plan_center_press, plan_press_to

RESTORE_TOLERANCE_MM = 5.  # 사용자 합의: 중심 위치만 복구하며 회전은 복구하지 않는다.


def moved_occupancy(occupancy, index, shift):
    """현재 물품 윤곽만 비우며 이웃·미확인 영역의 여유를 임의로 지우지 않는다."""
    objects = [replace(obj, polygon=obj.polygon.copy()) for obj in occupancy.objects]
    virtual = replace(occupancy, occupied=occupancy.occupied.copy(), objects=objects)
    original = objects[index].polygon
    virtual.occupied[virtual.grid.fill(original) > 0] = False
    for j, obj in enumerate(objects):
        if j != index:
            virtual.grid.fill(obj.polygon, virtual.occupied.view(np.uint8))
    objects[index].polygon = original + shift
    if objects[index].mask_polygon is not None:
        objects[index].mask_polygon = objects[index].mask_polygon + shift
    if objects[index].center is not None:
        objects[index].center = objects[index].center + shift
    virtual.grid.fill(objects[index].polygon, virtual.occupied.view(np.uint8))
    return virtual


class DrawerReturnSequence:
    def __init__(self, hardware, items, kept, floor, on_result, checkpoint):
        self.hw, self.floor = hardware, floor
        self.remaining, self.kept = list(items), list(kept)
        self.on_result, self.checkpoint = on_result, checkpoint
        self.journal, self.deferred, self.reasons = [], {}, {}
        self.completed = 0
        self.rejected, self.presses = set(), 0
        self.press_disabled = hardware.pusher is None

    def save(self, phase, *, before_motion=False):
        self.checkpoint(dict(phase=phase, temporary_moves=self.journal, before_motion=before_motion))

    def observe(self):
        self.save("현재 서랍 관측 전", before_motion=True)
        scene = self.hw.observe_return_drawer(self.floor)
        occupancy, detections = scene
        if not occupancy.trusted:
            raise RuntimeError("서랍의 현재 점유 영역을 신뢰할 수 없어 반환 순서를 결정하지 않습니다.")
        return scene

    @staticmethod
    def find(item, detections):
        label = item.name
        matches = [d for d in detections if d.label == label or d.label == item.item_id]
        return matches[0] if len(matches) == 1 else None

    def grasp_reason(self, detected, occupancy, *, check_reach=True):
        if detected is None:
            return "해당 물품의 현재 위치를 하나로 확인하지 못함"
        try:
            plan = return_pick_plan(detected, self.floor, self.hw.motion)
            reason = grasp_clearance_reason(occupancy, detected, plan["opening"] / 10., plan["angles"])
            if reason is not None:
                return reason
            if check_reach:
                for key, label in (("pick", "집기"), ("above", "집기 전 상공")):
                    if not self.hw.motion.pose_reachable(plan[key]):
                        return f"{label} 자세 도달 불가: {plan[key]}"
            return None
        except (TypeError, ValueError, RuntimeError) as error:
            return str(error)

    def graspable(self, detected, occupancy, *, check_reach=True):
        return self.grasp_reason(detected, occupancy, check_reach=check_reach) is None

    def temporary_plan(self, occupancy, detections):
        """반환 경로를 실제로 확보하는 임시 이동만 고른다. 타인·미등록 물품은 이동하지 않는다."""
        import lab_drawer_space as space

        candidates = []
        baseline_ready = sum(self.press_ready(self.find(item, detections), occupancy) for item in self.remaining)
        moved_ids = {entry["item_id"] for entry in self.journal}
        for item in self.kept:
            detected = self.find(item, detections)
            if item.item_id in moved_ids or item.item_id in self.rejected or not self.graspable(detected, occupancy):
                continue
            own = [i for i, obj in enumerate(occupancy.objects) if obj.label == detected.label
                   and cv2.pointPolygonTest((obj.polygon if obj.mask_polygon is None else obj.mask_polygon).astype(np.float32),
                                            tuple(detected.xyz[:2]), False) >= 0]
            if len(own) != 1:
                continue
            for dx, dy in space.PUSH_DIRECTIONS:
                for distance in np.arange(space.PUSH_MIN_MM, space.PUSH_MAX_MM + .001, space.PUSH_STEP_MM):
                    target = np.asarray(detected.xyz[:2]) + np.array([dx, dy]) * distance
                    plan = plan_press_to(occupancy, detected, target)
                    if plan is None:
                        continue
                    virtual = moved_occupancy(occupancy, own[0], target - detected.xyz[:2])
                    direct = sum(self.graspable(self.find(other, detections), virtual, check_reach=False) for other in self.remaining)
                    pressable = sum(self.press_ready(self.find(other, detections), virtual) for other in self.remaining)
                    if direct or pressable > baseline_ready:
                        candidates.append((direct, pressable, -distance, item, detected, plan))
        if not candidates:
            return None
        return max(candidates, key=lambda row: row[:3])[3:]

    def press_ready(self, detected, occupancy):
        if detected is None:
            return False
        plan = plan_center_press(occupancy, detected)
        if plan is None:
            return False
        indices = [i for i, obj in enumerate(occupancy.objects) if obj.label == detected.label
                   and cv2.pointPolygonTest((obj.polygon if obj.mask_polygon is None else obj.mask_polygon).astype(np.float32),
                                            tuple(detected.xyz[:2]), False) >= 0]
        if len(indices) != 1:
            return False
        shift = np.asarray(plan.end) - detected.xyz[:2]
        virtual = moved_occupancy(occupancy, indices[0], shift)
        shifted = replace(detected, xyz=(*plan.end, detected.xyz[2]))
        # 가상 후보마다 로봇 서비스를 반복 호출하지 않는다. 실행 전 현재 자세에서 다시 검사한다.
        return self.graspable(shifted, virtual, check_reach=False)

    def press(self, item, detected, occupancy, plan, *, entry=None, restoring=False):
        import lab_drawer_space as space

        _, angles = grasp_parameters(detected, self.hw.motion.teaching)
        self.save("보관 물품 원래 위치 복구 중" if restoring else "수직 밀기 시작 전", before_motion=True)
        try:
            ok = self.hw.pusher.push(self.floor, detected, occupancy, angles, target_xy=plan.end,
                                     wall_reference=np.asarray(entry["original_polygon"]) if restoring else None)
        except PushUnavailable as error:
            print(f"[밀기 미실행] {item.item_id}: {error}", flush=True)
            self.rejected.add(item.item_id)
            if entry is not None and not restoring:
                entry["status"] = "not_moved"
                self.save("임시 이동 계획 실행 불가")
            return False
        except BaseException as error:
            outcome = "UNKNOWN" if self.hw.pusher.contact_started else "FAILED_UNCHANGED"
            motion_error = ItemMotionError(str(error), outcome)
            self.on_result(item, motion_error)
            raise motion_error from error  # 정지/해제 실패 뒤에는 원복을 포함한 추가 이동을 보내지 않는다.
        if not self.hw.pusher.contact_started:
            print(f"[밀기 미실행] {item.item_id}: 물품 접촉 단계에 진입하지 않았습니다.", flush=True)
            self.press_disabled = True
            return False
        self.presses += 1
        # 실제 접촉 이후에만 이동 전후 위치를 비교한다. 이전 검출 좌표로 집거나 원복하지 않는다.
        try:
            _, fresh = self.observe()
            current = self.find(item, fresh)
            if current is None:
                raise RuntimeError("밀기 후 본인 물품의 현재 위치를 하나로 확인하지 못했습니다.")
        except BaseException as error:
            motion_error = ItemMotionError(str(error), "UNKNOWN")
            self.on_result(item, motion_error)
            raise motion_error from error
        if entry is not None:
            entry["current_xy"] = list(current.xyz[:2])
            entry["status"] = "restoring" if restoring else "displaced"
            self.save("수직 밀기 후 현재 위치 확인")
        displacement = math.dist(current.xyz[:2], detected.xyz[:2])
        print(f"[밀기 후 재인식] {item.item_id} · 중심 이동 {displacement:.1f} mm", flush=True)
        if not ok or displacement < space.RASTER_MM:
            self.rejected.add(item.item_id)
            if not ok:
                self.press_disabled = True
            print("[밀기 재시도 차단] 같은 물품을 더 깊게 누르거나 높이를 자동 조정하지 않습니다.", flush=True)
            return False
        return True

    def restore(self):
        import lab_entry as lab
        import lab_drawer_space as space

        for entry in reversed(self.journal):
            item = next(i for i in self.kept if i.item_id == entry["item_id"])
            for attempt in range(lab.MAX_PUSHES_PER_LEVEL + 1):
                occupancy, detections = self.observe()
                detected = self.find(item, detections)
                if detected is None:
                    error = ItemMotionError("원복할 보관 물품의 현재 위치를 확인하지 못했습니다.", "UNKNOWN")
                    self.on_result(item, error)
                    raise error
                error_mm = math.dist(detected.xyz[:2], entry["original_xy"])
                entry["current_xy"] = list(detected.xyz[:2])
                if error_mm <= RESTORE_TOLERANCE_MM:
                    entry["status"] = "restored"
                    self.save("보관 물품 위치 원복 확인")
                    print(f"[보관 물품 원복] {item.item_id} · 중심 오차 {error_mm:.1f} mm ≤ 5 mm · 방향 복구 생략", flush=True)
                    break
                if attempt == lab.MAX_PUSHES_PER_LEVEL:
                    raise RuntimeError(f"{item.item_id}: 원복 횟수 한계에서 5 mm 이내 복구를 확인하지 못했습니다.")
                if self.press_disabled or item.item_id in self.rejected:
                    raise RuntimeError(f"{item.item_id}: 원복 오차 {error_mm:.1f} mm. 추가 밀기를 할 수 없어 미완료 처리합니다.")
                original = np.asarray(entry["original_xy"], dtype=float)
                delta = original - detected.xyz[:2]
                target = np.asarray(detected.xyz[:2]) + delta * min(1., space.PUSH_MAX_MM / error_mm)
                plan = plan_press_to(occupancy, detected, target, wall_reference=np.asarray(entry["original_polygon"]))
                if plan is None:
                    raise RuntimeError(f"{item.item_id}: 원래 위치까지 안전한 수직 밀기 경로가 없어 원복 미완료입니다.")
                self.press(item, detected, occupancy, plan, entry=entry, restoring=True)

    def run(self):
        import lab_entry as lab

        total, tray = len(self.remaining), None
        while self.remaining:
            if tray is None:
                tray = self.hw.prepare_return_tray()
            scene = self.observe()
            occupancy, detections = scene
            direct = None
            for item in self.remaining:
                reason = self.grasp_reason(self.find(item, detections), occupancy)
                self.reasons[item.item_id] = reason
                if reason is not None:
                    print(f"[반환 집기 보류] {item.item_id}: {reason}", flush=True)
                elif item.item_id not in self.deferred and direct is None:
                    direct = item
            if direct is not None:
                print(f"[반환 순서] 현재 바로 집을 수 있는 {direct.item_id}부터 반환합니다.", flush=True)
                self.save("현재 파지 물품 반환 전", before_motion=True)
                try:
                    self.hw.return_item(direct, self.floor, allow_push=False, scene=scene, tray=tray)
                except ItemMotionError as error:
                    self.on_result(direct, error)
                    if error.outcome != "FAILED_UNCHANGED":
                        raise
                    self.deferred[direct.item_id] = error
                    self.reasons[direct.item_id] = str(error)
                    print(f"[반환 집기 미실행] {direct.item_id}: {error}", flush=True)
                else:
                    self.on_result(direct, None)  # 다음 관측·이동 전 실제 성공 결과를 즉시 저장한다.
                    self.remaining.remove(direct)
                    self.completed += 1
                    self.deferred.clear()  # 다른 물품을 실제 반환한 뒤에만 미이동 물품을 다시 시도한다.
                continue
            if self.press_disabled or self.presses >= lab.MAX_PUSHES_PER_LEVEL:
                break
            temporary = self.temporary_plan(occupancy, detections)
            if temporary is not None:
                item, detected, plan = temporary
                entry = dict(item_id=item.item_id, original_xy=list(detected.xyz[:2]),
                             current_xy=list(detected.xyz[:2]), original_polygon=plan.polygon.tolist(), status="planned")
                self.journal.append(entry)
                print(f"[보관 물품 임시 이동] {item.item_id} · 원래 중심 {entry['original_xy']} · 목표 {list(plan.end)}", flush=True)
                self.press(item, detected, occupancy, plan, entry=entry)
                continue
            central = next(((i, d, p) for i in self.remaining if i.item_id not in self.rejected
                            and i.item_id not in self.deferred
                            and (d := self.find(i, detections)) is not None
                            and (p := plan_center_press(occupancy, d)) is not None), None)
            if central is None:
                break
            item, detected, plan = central
            self.press(item, detected, occupancy, plan)
        self.restore()  # 반환 미완료가 있어도 가능한 정상 원복을 먼저 수행한다.
        for item in self.remaining:
            if item.item_id not in self.deferred:
                self.on_result(item, ItemMotionError(self.reasons.get(item.item_id) or "현재 실행 가능한 반환 경로 없음",
                                                    "FAILED_UNCHANGED"))
        print(f"[소지품 반환 결과] 트레이 배치 {self.completed}/{total}개 · 미완료 {len(self.remaining)}개", flush=True)
        if self.remaining:
            details = "; ".join(f"{item.item_id}: {self.deferred.get(item.item_id) or self.reasons.get(item.item_id)}"
                                for item in self.remaining)
            raise RuntimeError(f"소지품 {self.completed}/{total}개 반환. 남은 반환 물품: {details}")
