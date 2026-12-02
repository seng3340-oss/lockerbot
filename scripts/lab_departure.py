"""기존 lab 실행기·선정·저장·이동을 연결하는 외출/퇴근 로직. 실물 실행은 lab_entry가 담당한다."""

from datetime import datetime, timezone
import math
from pathlib import Path
import time
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation


# 사용자가 확인한 이름별 자리. 물리 슬롯 번호를 추정하거나 DB 기록을 소급 변경하지 않는다.
CARD_PEOPLE = {"soeun": "이소은", "seungmuk": "강승묵", "hojin": "소호진", "jihwan": "유지환"}
CARD_LAYOUT_FRONT = {"이소은": "왼쪽 위", "강승묵": "오른쪽 위", "소호진": "왼쪽 아래", "유지환": "오른쪽 아래"}


def execution_completion(prompt):
    """사용자 합의: 정상 명령·이동 도착을 완료 기준으로 사용하며 센서 검증과 구분한다."""
    print(f"[동작 기준 완료 추정] {prompt}", flush=True)
    return True


def read_card_retrieval_poses(path, user_id):
    """측정 원본은 읽기만 한다. 자세 선택으로 그리퍼를 제어하거나 이동하지 않는다."""
    import yaml

    person = CARD_PEOPLE.get(user_id)
    if person is None:
        raise RuntimeError("등록 사용자 ID와 카드 꽂이 이름 연결을 확인해야 합니다.")
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    expected = dict(reference_frame="BASE", tcp_name="grip", tool_name="", posx_position_unit="mm",
                    posx_orientation_unit="deg", posx_orientation_convention="ZYZ", posj_unit="deg")
    if not isinstance(data, dict) or any(data.get(key) != value for key, value in expected.items()):
        raise RuntimeError("카드 측정 원본의 TCP·Tool·좌표계·단위를 확인해야 합니다.")
    try:
        result = dict(person=person, front_location=CARD_LAYOUT_FRONT[person],
                      view=data["poses"]["card_holder_view"],
                      pre_pick=data["poses"]["card_pre_pick"][person], pick=data["poses"]["card_pick"][person],
                      holders={uid: data["poses"]["card_pick"][name] for uid, name in CARD_PEOPLE.items()})
        for key in ("view", "pre_pick", "pick"):
            for coordinate in ("posx", "posj"):
                values = result[key][coordinate]
                if len(values) != 6 or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                               and math.isfinite(v) for v in values):
                    raise ValueError(coordinate)
    except (KeyError, TypeError, ValueError) as error:
        raise RuntimeError("해당 사용자 카드의 관측·접근·파지 측정값을 확인해야 합니다.") from error
    return result


def now():
    return datetime.now(timezone.utc)


def add_read_service(robot, key, service, suffix):
    if key in robot.client:
        return
    prefix = robot.client["state"][0].srv_name.removesuffix("/system/get_robot_state")
    client = robot.node.create_client(service, prefix + suffix)
    if not client.wait_for_service(timeout_sec=3.):
        raise RuntimeError(f"필수 서비스에 연결할 수 없습니다: {client.srv_name}")
    robot.client[key] = client, service


def prepare_pose_capture(robot, storage):
    from dsr_msgs2.srv import GetCurrentTool

    add_read_service(robot, "tool_name", GetCurrentTool, "/tool/get_current_tool")
    if robot.request("tool_name").info != "":
        raise RuntimeError("카드 인수 자세 기록은 사용자 확인 Tool 이름(빈 문자열) 조건이 필요합니다.")
    storage.initialize_handover()


def capture_card_pose(robot, storage, user, card, grasp, approach, retreat):
    """닫기·안정화 직후, 이탈 전에 읽는다. 계획값과 실제값을 구분해 기록한다."""
    robot.require_standby()
    tcp, solution = robot.tcp()
    flange = robot.flange()
    flange_rotation = Rotation.from_euler("ZYZ", flange[3:], degrees=True)
    tcp_rotation = Rotation.from_euler("ZYZ", tcp[3:], degrees=True)
    data = dict(reference_frame="BASE", tcp_name=robot.request("tcp_name").info,
                tool_name=robot.request("tool_name").info, position_unit="mm", angle_unit="deg",
                orientation_convention="ZYZ", actual_tcp=list(tcp),
                actual_joints=list(robot.request("joints").pos), solution_space=solution,
                planned_grasp=list(grasp), approach=list(approach), retreat=list(retreat),
                source="CV 파지 계획 및 그리퍼 닫기·안정화 직후 실제 자세",
                flange_to_tcp_xyz=flange_rotation.inv().apply(np.subtract(tcp[:3], flange[:3])).tolist(),
                flange_to_tcp_quat=(flange_rotation.inv() * tcp_rotation).as_quat().tolist())
    storage.save_card_handover_pose(user, card, data, captured_at=now())
    print(f"[카드 인수 자세 저장] {user} · 실제 BASE mm/ZYZ deg · TCP grip · Tool ''", flush=True)


def force_vector(response):
    values = np.asarray(response.tool_force, dtype=float)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise RuntimeError("유효한 툴 외력 6축 값을 얻지 못했습니다. 자동 개방하지 않습니다.")
    return values[:3]


def wait_for_card_pull(robot, *, threshold_n=3., timeout_seconds=10., confirm_samples=2,
                       ready=None, clock=time.monotonic, sleep=time.sleep):
    """정지 상태에서 BASE 외력을 grip TCP +Z에 투영한다. 밀기 힘과 별개다.

    합의한 +Z 변화량과 옆 방향 변화량을 모두 연속 2회 충족해야 한다.
    정지 기준값의 흔들림이 임계값의 1/3 이상이면 인수 판정을 차단한다.
    주기 0.05초는 요청 간 대기값이며 실제 응답 주기를 보장하지 않는다.
    """
    if (not all(math.isfinite(v) and v > 0 for v in (threshold_n, timeout_seconds))
            or type(confirm_samples) is not int or confirm_samples < 2):
        raise RuntimeError("카드 인수 힘·연속 횟수·대기시간 설정이 필요합니다.")
    robot.require_standby()
    pose, _ = robot.tcp()
    direction = Rotation.from_euler("ZYZ", pose[3:], degrees=True).apply([0., 0., 1.])
    samples = []
    for _ in range(10):
        samples.append(force_vector(robot.request("departure_force", ref=0, timeout=.8)))
        sleep(.05)
    baseline = np.mean(samples, axis=0)
    if max(np.linalg.norm(sample - baseline) for sample in samples) >= threshold_n / 3.:
        raise RuntimeError("카드 전달 기준 외력이 불안정합니다. 자동 개방하지 않습니다.")
    if ready is not None:
        ready()  # 기준값을 얻은 뒤 안내한다. 안내 후부터 최대 10초 대기한다.
    print(f"[카드 인수 외력] BASE 기준값 {baseline.tolist()} N · grip +Z {direction.tolist()} · "
          f"+Z·옆 방향 각각 {threshold_n:g} N 이상 · 연속 {confirm_samples}회 · 대기 {timeout_seconds:g}초", flush=True)
    deadline, maximum, max_lateral, consecutive = clock() + timeout_seconds, 0., 0., 0
    while clock() < deadline:
        robot.require_standby()
        current, _ = robot.tcp()
        if math.dist(current[:3], pose[:3]) > 2. or (Rotation.from_euler("ZYZ", pose[3:], degrees=True).inv()
                * Rotation.from_euler("ZYZ", current[3:], degrees=True)).magnitude() > math.radians(2.):
            raise RuntimeError("카드 전달 대기 중 자세가 바뀌었습니다. 자동 개방하지 않습니다.")
        raw = force_vector(robot.request("departure_force", ref=0, timeout=.8))
        delta = raw - baseline
        pull = float(delta @ direction)
        lateral = float(np.linalg.norm(delta - pull * direction))
        maximum = max(maximum, pull)
        max_lateral = max(max_lateral, lateral)
        matched = pull >= threshold_n and lateral >= threshold_n
        if matched:
            consecutive += 1
            if consecutive >= confirm_samples and clock() < deadline:
                print(f"[카드 인수 외력 확인] 원시 BASE {raw.tolist()} N · 방향 변화량 {pull:.2f} N · "
                      f"옆 방향 변화량 {lateral:.2f} N · 최대 +Z/옆 {maximum:.2f}/{max_lateral:.2f} N", flush=True)
                return
        else:
            consecutive = 0
        sleep(.05)
    raise RuntimeError(f"출입증 인수 외력 미충족/시간 초과(최대 +Z/옆 변화량 {maximum:.2f}/{max_lateral:.2f} N). 카드를 놓지 않았습니다.")


class ItemMotionError(RuntimeError):
    def __init__(self, message, outcome):
        super().__init__(message)
        self.outcome = outcome


def inside_tray(item, teaching):
    a, b = (teaching[key]["tcp"] for key in ("tray_corner_a", "tray_corner_b"))
    return all(min(a[i], b[i]) <= item.xyz[i] <= max(a[i], b[i]) for i in (0, 1))


def grasp_parameters(detected, teaching):
    """반환 순서 판정과 실제 집기에서 같은 폭·일반 파지 자세 계산을 사용한다."""
    import lab_entry as lab

    if not math.isfinite(detected.width_mm) or not 0 < detected.width_mm <= lab.RG2_MAX_OPENING_MM - lab.ITEM_OPENING_MARGIN_MM:
        raise RuntimeError("인식된 파지 폭이 RG2 범위에 맞지 않습니다.")
    opening = math.ceil((detected.width_mm + lab.ITEM_OPENING_MARGIN_MM) * 10.)
    angles = lab.item_grasp_angles(detected.short_axis_deg, teaching["tray_pick_axis"]["tcp"][3:],
                                   detected.axis_period_deg)
    return opening, angles


def grasp_clearance_reason(occupancy, item, opening_mm, angles):
    """main의 대상 깊이 제외·손가락 여유 계산을 재사용한다."""
    import cv2
    import lab_drawer_space as space

    if not occupancy.trusted:
        return "서랍 깊이 신뢰도 부족: " + occupancy.detail
    if not item.footprint:
        return "물품의 바닥 투영 윤곽 없음"
    point = np.asarray(item.xyz[:2], dtype=float)
    own = [obj for obj in occupancy.objects if obj.label == item.label and
           cv2.pointPolygonTest((obj.polygon if obj.mask_polygon is None else obj.mask_polygon).astype(np.float32),
                                tuple(point), False) >= 0]
    if len(own) != 1:
        return f"물품 중심과 점유 윤곽의 대응 수 {len(own)}개(1개 필요)"
    # main plan_push의 본인 물품 제외 방식: 가까이 연결된 측면 깊이 점도 제외한다.
    blocked = occupancy.occupied.astype(np.uint8)
    own_mask = cv2.dilate(occupancy.grid.fill(own[0].polygon), space._disc(6.)) > 0
    _, components = cv2.connectedComponents(blocked, connectivity=8)
    touching = {int(v) for v in np.unique(components[own_mask & (blocked > 0)]) if v}
    near = cv2.dilate(occupancy.grid.fill(own[0].polygon), space._disc(12.)) > 0
    for component in touching:
        blocked[(components == component) & near] = 0
    blocked[own_mask] = 0
    for obj in occupancy.objects:
        if obj is not own[0]:
            occupancy.grid.fill(obj.polygon, blocked)
    from dataclasses import replace
    _, finger_blocked = space._maps(replace(occupancy, occupied=blocked.astype(bool)))
    wall_blocked = cv2.erode(occupancy.quad, space._disc(space.FINGER_WALL_MARGIN_MM)) == 0
    axis = Rotation.from_euler("ZYZ", angles, degrees=True).apply([1., 0., 0.])
    closing = math.degrees(math.atan2(axis[1], axis[0]))
    for index, pad in enumerate(space.finger_polygons(opening_mm, closing, item.width_mm), 1):
        pad = pad + point
        pixels = occupancy.grid.to_px(pad)
        if np.any(pixels < 0) or np.any(pixels[:, 0] >= occupancy.grid.width) or np.any(pixels[:, 1] >= occupancy.grid.height):
            return f"손가락 {index}의 벌림 영역이 서랍 관측 범위 밖임"
        mask = occupancy.grid.fill(pad) > 0
        if np.any(mask & wall_blocked):
            return f"손가락 {index}이 벽 여유 {space.FINGER_WALL_MARGIN_MM:g} mm 영역과 겹침"
        if np.any(mask & (finger_blocked > 0)):
            return f"손가락 {index}이 다른 점유 영역의 여유 {space.FINGER_ITEM_CLEARANCE_MM:g} mm와 겹침"
    return None


def clear_grasp(occupancy, item, opening_mm, angles):
    return grasp_clearance_reason(occupancy, item, opening_mm, angles) is None


def return_pick_plan(detected, floor, motion):
    """출근 prepare_picks에 실제 서랍 바닥을 전달한다. 파지 계산을 중복 작성하지 않는다."""
    import lab_entry as lab

    picks, _ = lab.LabMotion.prepare_picks(motion, [detected], 0., source_floor=floor, announce_depth=False)
    if len(picks) != 1:
        raise RuntimeError("해당 물품의 현재 위치가 서랍 범위 안에 없습니다.")
    return picks[0]


class DepartureMotion:
    """새 드라이버를 만들지 않고 기존 LabMotion·LabVision을 재사용한다."""
    def __init__(self, motion, vision, calibration, dialog, operator, pusher=None):
        self.motion, self.vision, self.calibration = motion, vision, calibration
        self.dialog, self._confirmation = dialog, operator
        self.pusher = pusher
        self._return_scene, self._return_scene_tcp = None, None
        self._return_tray = None

    def require_confirmation(self):
        if not callable(self._confirmation):
            raise RuntimeError("실제 파지·개방·서랍 완료 확인이 연결되지 않았습니다. 동작을 시작하지 않습니다.")

    def operator(self, prompt):
        self.require_confirmation()
        if self._confirmation(prompt) is not True:
            raise RuntimeError("실제 상태 확인이 완료되지 않았습니다.")
        return True

    def observe_return_drawer(self, floor):
        import cv2
        import lab_entry as lab
        import lab_drawer_space as space

        self.motion.joint("서랍 반환 관측 자세", floor["observe_joints"])
        time.sleep(lab.DRAWER_OBSERVE_SETTLE_SECONDS)
        observation, detections = self.vision.observe_return_scene(self.motion.robot, self.calibration, floor)
        # PR #17과 같은 서랍 정책: 깊이 구멍은 비우고 측정된 높이·물품 윤곽은 유지한다.
        occupancy = space.build_occupancy(floor, observation, unknown_blocks=False)
        self.motion.save_occupancy_image(floor.get("level", "return"), floor, occupancy, tag="return")
        self.motion.save_observation(floor.get("level", "return"), observation)
        polygon = np.ascontiguousarray(np.asarray(floor["corners_base_mm"], dtype=np.float32)[:, :2])
        detections = [d for d in detections
                      if cv2.pointPolygonTest(polygon, tuple(d.xyz[:2]), False) >= 0]
        self._return_scene = occupancy, detections
        self._return_scene_tcp = self.motion.robot.tcp()[0]
        print(f"[반환 관측] {occupancy.detail} · 같은 관측 묶음으로 물품 선정/집기", flush=True)
        return self._return_scene

    def prepare_return_tray(self):
        """사용자 합의: 작업 시작 트레이는 비어 있다. 이후 배치 영역을 누적한다."""
        import lab_drawer_space as space

        if self._return_tray is not None:
            return self._return_tray
        m = self.motion
        ta, tb = (m.teaching[key]["tcp"] for key in ("tray_corner_a", "tray_corner_b"))
        left, right = min(ta[0], tb[0]), max(ta[0], tb[0])
        front, back = min(ta[1], tb[1]), max(ta[1], tb[1])
        tray_z = min(ta[2], tb[2])
        floor = dict(source="existing_tray_teaching_bounds", corners_base_mm=[
            [left, front, tray_z], [right, front, tray_z], [right, back, tray_z], [left, back, tray_z]])
        corners = np.asarray(floor["corners_base_mm"], dtype=float)
        space.validate_corners(corners)
        grid = space.make_grid(corners[:, :2])
        quad = grid.fill(corners[:, :2])
        occupancy = space.Occupancy(grid, quad, np.zeros_like(quad, dtype=bool), 1., True,
                                    "사용자 합의: 작업 시작 시 빈 트레이, 이후 반환 배치 누적")
        self._return_tray = occupancy, tray_z
        print("[반환 트레이] 시작 시 빈 상태로 계획합니다. 반환 전 촬영은 생략합니다.", flush=True)
        return self._return_tray

    def return_items(self, items, kept, floor, on_result, checkpoint):
        from lab_return_sequence import DrawerReturnSequence

        DrawerReturnSequence(self, items, kept, floor, on_result, checkpoint).run()

    def return_item(self, item, floor, *, allow_push=True, scene=None, tray=None):
        import cv2
        import lab_entry as lab
        import lab_drawer_space as space

        m, touched = self.motion, False
        try:
            label = item.name if item.name in lab.ITEMS else item.item_id
            if label not in lab.ITEMS:
                raise RuntimeError(f"물품 ID와 인식 클래스 연결을 확인해야 합니다: {item.item_id}")
            if scene is not None and (tray is None or scene is not self._return_scene):
                raise RuntimeError("현재 관측과 연결되지 않은 집기 자료입니다. 이전 좌표로 실행하지 않습니다.")
            tray_occupancy, tray_z = self.prepare_return_tray() if tray is None else tray
            if scene is not None:
                m.robot.require_path_start(self._return_scene_tcp)
                self._return_scene = None  # 한 번 사용한 관측은 같은 자세로 돌아와도 재사용하지 않는다.
            push_available = allow_push and self.pusher is not None
            last_press_xy = None
            for attempt in range(lab.MAX_PUSHES_PER_LEVEL + 1):
                occupancy, detections = self.observe_return_drawer(floor) if scene is None else scene
                scene = None  # 밀기가 발생하면 다음 반복은 반드시 새 관측을 사용한다.
                matches = [d for d in detections if d.label == label]
                if len(matches) != 1:
                    raise RuntimeError(f"서랍에서 {label}의 현재 위치를 하나로 확인하지 못했습니다.")
                detected = matches[0]
                if last_press_xy is not None and math.dist(last_press_xy, detected.xyz[:2]) < space.RASTER_MM:
                    print("[밀기 후 재인식] 물품의 이동을 확인하지 못했습니다. 높이 자동 보정이나 추가 누르기를 하지 않습니다.", flush=True)
                    push_available = False
                opening, angles = grasp_parameters(detected, m.teaching)
                reason = grasp_clearance_reason(occupancy, detected, opening / 10., angles)
                if reason is None:
                    break
                if not push_available or attempt == lab.MAX_PUSHES_PER_LEVEL:
                    raise RuntimeError(f"{label} 집기 불가: {reason} · 벌림 {opening / 10.:.1f} mm · 물품 위치 {list(detected.xyz)}")
                from lab_push_monitor import PushUnavailable
                try:
                    push_available = self.pusher.push(floor, detected, occupancy, angles)
                except PushUnavailable as error:
                    print(f"[밀기 비활성 재계획] {error}", flush=True)
                    push_available = False
                finally:
                    touched = touched or self.pusher.contact_started
                    last_press_xy = detected.xyz[:2] if self.pusher.contact_started else None
                # 성공·중단·감시 불가 모두 다음 반복에서 재관측한다. 이동 전 좌표를 재사용하지 않는다.
            plan = return_pick_plan(detected, floor, m)
            height, depth, pick, above = (plan[key] for key in ("height", "depth", "pick", "above"))
            axis = Rotation.from_euler("ZYZ", angles, degrees=True).apply([1., 0., 0.])
            closing = math.degrees(math.atan2(axis[1], axis[0]))
            shape = space.ItemShape(label, np.asarray(detected.footprint), opening / 10., closing, detected.width_mm)

            def tray_pose(placement, lift=0.):
                place_angles = [math.remainder(angles[0] + placement.rotation_deg, 360.), 180., 0.]
                return [*placement.xy, tray_z + height - depth + lab.PLACE_GAP_MM + lift, *place_angles]

            placement, reason = space.plan_slot(tray_occupancy, shape, accept=lambda p: all(
                m.pose_reachable(tray_pose(p, lift)) for lift in (0., lab.PLACE_ABOVE_MM)))
            if placement is None:
                raise RuntimeError("반환 트레이에 겹치지 않는 배치 영역이 없습니다: " + reason)
            place = tray_pose(placement)
            hover = [*place[:2], place[2] + lab.PLACE_ABOVE_MM, *place[3:]]
            if not all(m.pose_reachable(p) for p in (pick, above, place, hover)):
                raise RuntimeError("물품 반환 접근·파지·배치 자세의 도달 가능성을 확인하지 못했습니다.")
            print(f"[반환 집기 계획] {label} · 바닥 Z {plan['bottom']:.1f} mm · 윗면 Z {detected.xyz[2]:.1f} mm · "
                  f"높이 {height:.1f} mm · 집기 깊이 {depth:.1f} mm · 목표 {pick} · 상공 +80 mm · 벌림 {opening / 10.:.1f} mm", flush=True)
            m.robot.move_camera_view(m.robot.tcp()[0], above)
            m.open_for_item(opening, label)
            time.sleep(1.)  # 출근 store_items_planned와 같은 그리퍼 벌림 안정 대기.
            touched = True  # 접촉 가능 구간 진입 요청부터 위치 불확실 실패로 구분한다.
            m.line(pick, speed=25.)
            m.grip_item(label)
            self.operator(f"{label} 파지 명령이 정상 처리됐습니다. 별도 파지 센서 확인은 생략합니다.")
            m.line(above)
            m.joint("서랍 Safe Point", lab.SAFE)
            m.taught("tray_scan")
            m.robot.move_camera_view(m.robot.tcp()[0], hover)
            m.line(place, speed=lab.PLACE_FINAL_SPEED_MM_S)
            time.sleep(lab.PLACE_SETTLE_SECONDS)
            m.robot.gripper(str(opening))
            time.sleep(lab.PLACE_SETTLE_SECONDS)
            m.line(hover)
            m.taught("tray_scan")
            placed = [d for d in self.vision.scan_items(m.robot, self.calibration)
                      if d.label == label and inside_tray(d, m.teaching)
                      and math.dist(d.xyz[:2], place[:2]) <= 30.]
            if len(placed) != 1:
                raise RuntimeError("반환 트레이의 실제 물품 배치를 확인하지 못했습니다.")
            self.operator(f"{label}의 반환 트레이 배치가 확인됐습니다. 사용자 수령과 구분해 기록합니다.")
            tray_occupancy.add_item(placement.polygon, label, height)
        except BaseException as error:
            if isinstance(error, (KeyboardInterrupt, SystemExit)):
                raise ItemMotionError("반환 취소: 물품 현재 위치를 확인해야 합니다.", "UNKNOWN" if touched else "FAILED_UNCHANGED") from error
            raise ItemMotionError(str(error), "UNKNOWN" if touched else "FAILED_UNCHANGED") from error


class CardDelivery:
    """이름별 고정 카드 자리 회수와 사용자별 실제 인수 자세에서의 직접 전달."""
    def __init__(self, storage, user_id, hardware, pose_file, *, threshold_n=3.):
        self.storage, self.user_id, self.hardware = storage, user_id, hardware
        self.pose_file, self.threshold_n = pose_file, threshold_n
        self.poses, self.receipt = None, None

    def prepare_services(self):
        robot = self.hardware.motion.robot
        prepare_pose_capture(robot, self.storage)
        from dsr_msgs2.srv import GetToolForce

        add_read_service(robot, "departure_force", GetToolForce, "/aux_control/get_tool_force")
        force_vector(robot.request("departure_force", ref=0, timeout=.8))

    def require_settings_match(self):
        robot, saved = self.hardware.motion.robot, self.receipt
        if (saved.get("tcp_name") != "grip" or saved.get("tool_name") != ""
                or saved.get("reference_frame") != "BASE" or saved.get("position_unit") != "mm"
                or saved.get("angle_unit") != "deg" or saved.get("orientation_convention") != "ZYZ"
                or robot.request("tcp_name").info != "grip" or robot.request("tool_name").info != ""):
            raise RuntimeError("저장된 카드 인수 자세와 현재 TCP·Tool·좌표계가 다릅니다.")
        tcp, _ = robot.tcp()
        flange = robot.flange()
        rotation = Rotation.from_euler("ZYZ", flange[3:], degrees=True)
        translation = rotation.inv().apply(np.subtract(tcp[:3], flange[:3]))
        relative = rotation.inv() * Rotation.from_euler("ZYZ", tcp[3:], degrees=True)
        try:
            saved_translation = np.asarray(saved["flange_to_tcp_xyz"], dtype=float)
            saved_rotation = Rotation.from_quat(saved["flange_to_tcp_quat"])
            if (saved_translation.shape != (3,) or not np.isfinite(saved_translation).all()
                    or np.linalg.norm(translation - saved_translation) > .5
                    or (saved_rotation.inv() * relative).magnitude() > math.radians(.25)):
                raise ValueError("TCP 설정 불일치")
        except (KeyError, TypeError, ValueError) as error:
            raise RuntimeError("grip TCP 이름은 같아도 실제 설정이 다르거나 저장 정보가 없습니다. 임의 자세로 대체하지 않습니다.") from error

    def preflight(self, item):
        self.hardware.require_confirmation()
        if item.owner_id != self.user_id or item.kind != "ACCESS_CARD" or item.status != "STORED":
            raise RuntimeError("인증 사용자 본인의 보관 출입증이 아닙니다.")
        if self.pose_file is None:
            raise RuntimeError("--card-holder-poses로 기존 측정 원본 파일을 지정해 주세요.")
        self.poses = read_card_retrieval_poses(Path(self.pose_file), self.user_id)
        self.receipt = self.storage.card_handover_pose(self.user_id, item.item_id)
        self.prepare_services()
        self.require_settings_match()
        robot = self.hardware.motion.robot
        for key in ("view", "pre_pick", "pick"):
            pose = self.poses[key]
            robot.validate_view_target(np.asarray(pose["posj"], dtype=float), pose["posx"])
        robot.validate_view_target(np.asarray(self.receipt["actual_joints"], dtype=float), self.receipt["actual_tcp"])

    def choose_entry_mode(self):
        """양방향 사전 검사 뒤 결정한다. 실제 이동 오류에 대한 자동 재시도는 하지 않는다."""
        from track_card_v2 import PathRejected

        robot = self.hardware.motion.robot
        pre, pick = self.poses["pre_pick"]["posx"], self.poses["pick"]["posx"]
        try:
            checked = robot.check_segments(pre, (pick, pre), time.monotonic() + 12., wrist_margin_deg=8.)
        except PathRejected as error:
            print(f"[카드 회수] MoveL 사전 검사 부적합 → 교시 MoveJ 사용: {error}", flush=True)
            return "movej"
        if not checked:
            print("[카드 회수] MoveL 사전 검사 미완료 → 교시 MoveJ 사용.", flush=True)
            return "movej"
        print("[카드 회수] 양방향 MoveL 사전 검사 통과. 실제 충돌 안전 검증을 뜻하지는 않습니다.", flush=True)
        return "movel"

    def deliver(self, item):
        import lab_entry as lab

        m, robot, touched = self.hardware.motion, self.hardware.motion.robot, False
        self.tray_released = False
        try:
            self.preflight(item)
            current = {row["item_id"]: row for row in self.storage.list_items(self.user_id)}.get(item.item_id)
            if current is None or current["updated_at"] != item.updated_at or current["status"] != "STORED":
                raise RuntimeError("카드 회수 전에 보관 기록이 변경됐습니다.")
            robot.require_standby()
            robot.gripper("o")  # 자세 파일의 gripper_state와 분리한 명시적 제어
            self.hardware.operator("그리퍼 개방 명령이 정상 처리돼 카드 회수를 진행합니다.")
            if m.soft_grip:
                m.set_grip_force(lab.CARD_GRIP_FORCE_N)
            m.joint("card_holder_view", self.poses["view"]["posj"])
            robot.require_path_start(self.poses["view"]["posx"])
            observation = self.hardware.vision.observe_holder_card(
                robot, self.hardware.calibration, self.poses["holders"], self.user_id)
            if observation["user_id"] != self.user_id:
                raise RuntimeError("지정된 카드 꽂이의 관측 결과가 인증 사용자와 다릅니다.")
            print(f"[카드 꽂이] {self.poses['person']} · 정면 {self.poses['front_location']} · 본인 카드 확인", flush=True)
            m.joint("사용자 card_pre_pick", self.poses["pre_pick"]["posj"])
            robot.require_path_start(self.poses["pre_pick"]["posx"])
            mode = self.choose_entry_mode()
            touched = True
            if mode == "movel":
                m.line(self.poses["pick"]["posx"], speed=25.)
            else:
                m.joint("사용자 card_pick", self.poses["pick"]["posj"])
            robot.gripper("c")
            time.sleep(lab.GRIP_CONTACT_SECONDS)
            self.hardware.operator("본인 출입증 파지 명령이 정상 처리됐습니다. 파지는 합의한 동작 기준으로 판단합니다.")
            if mode == "movel":
                m.line(self.poses["pre_pick"]["posx"], speed=25.)
            else:
                m.joint("사용자 card_pre_pick 이탈", self.poses["pre_pick"]["posj"])
            # 합의한 대로 두 번째 card_holder_view 없이 저장된 인수 자세로 이동한다.
            self.require_settings_match()
            m.joint("사용자 출근 카드 인수 자세", self.receipt["actual_joints"])
            robot.require_path_start(self.receipt["actual_tcp"])
            wait_for_card_pull(robot, threshold_n=self.threshold_n, timeout_seconds=10.,
                               confirm_samples=2,
                               ready=lambda: self.hardware.dialog.say("출입증을 받아주세요."))
            robot.require_standby()
            robot.gripper("o")
            self.hardware.operator("그리퍼 개방 명령이 정상 처리됐습니다. 합의한 기준에 따라 출입증 수령 완료로 처리합니다.")
        except BaseException as error:
            raise ItemMotionError(str(error), "UNKNOWN" if touched else "FAILED_UNCHANGED") from error


def run_departure(storage, session, intent, dialog, hardware, *, floors=None, card_handler=None):
    """성공한 항목은 즉시 보존하고, 모든 서랍 닫힘 전에는 카드 처리로 진행하지 않는다."""
    from lockerbot_return_selection.selection import ItemSnapshot, ReturnRequest, validate_session
    from lockerbot_return_selection.storage_adapter import select_from_storage

    if intent not in ("GO_OUT", "CHECK_OUT"):
        raise RuntimeError("외출 또는 퇴근 업무만 처리합니다.")
    task_id = str(uuid4())
    request = ReturnRequest(session.session_id, task_id, intent)
    validate_session(request, session, now())
    storage.initialize_handover()
    storage.require_no_pending_departure()
    records = storage.list_items(session.user_id)
    selected = dialog.ask_return_items(records, session.user_id)
    if selected is None:
        raise RuntimeError("반환 물품 선택이 불명확해 작업을 시작하지 않았습니다.")
    belongings = [r for r in records if r["kind"] == "BELONGING"]
    request = ReturnRequest(session.session_id, task_id, intent, tuple(selected),
                            tuple(r["item_id"] for r in belongings if r["item_id"] not in selected))
    plan = select_from_storage(storage, request, session, now=now())
    if plan.issues:
        raise RuntimeError("보관 기록 확인이 필요합니다: " + "; ".join(issue.message for issue in plan.issues))
    targets = [item for item in plan.targets if item.kind == "BELONGING"]
    cards = [item for item in plan.targets if item.kind == "ACCESS_CARD"]
    if intent == "CHECK_OUT":
        if len(cards) != 1:
            raise RuntimeError("본인 출입증을 하나로 확인해야 합니다.")
        if card_handler is None:
            raise RuntimeError("퇴근 카드 회수·직접 전달 실행부가 연결돼 있지 않습니다.")
        card_handler.preflight(cards[0])  # 자세 누락이면 소지품 이동 전 안내한다.
    grouped = {}
    for item in targets:
        import re
        # 이 lab 실행기의 기존 drawer:<층>과 main만 처리한다. 다른 수납함으로 해석하지 않는다.
        match = re.fullmatch(r"drawer:(?:main:level:)?([12])", item.location or "")
        if not match:
            raise RuntimeError(f"{item.item_id}: 실제 보관 층과 서랍 관측/바닥 교시를 확인해야 합니다.")
        import lab_entry as lab
        label = item.name if item.name in lab.ITEMS else item.item_id
        if label not in lab.ITEMS:
            raise RuntimeError(f"{item.item_id}: 등록 물품과 CV 클래스 연결이 없습니다.")
        storage.require_unique_stored_class(session.user_id, item.item_id, item.location, label)
        grouped.setdefault(int(match[1]), []).append(item)
    if grouped:
        hardware.require_confirmation()
        if callable(floors):
            floors = floors(tuple(grouped))
        if not floors or any(level not in floors for level in grouped):
            raise RuntimeError("반환할 층의 실제 서랍 관측/바닥 교시를 확인해야 합니다.")
    for level, items in grouped.items():
        validate_session(request, session, now())
        storage.set_departure_pending(task_id, session.user_id, f"{level}층 서랍 개방/반환 진행 중")
        hardware.motion.drawer(level, True)
        hardware.operator(f"{level}층 서랍 열림이 확인됐습니다.")
        kept = [ItemSnapshot.from_record(row) for row in records
                if row["kind"] == "BELONGING" and row["status"] == "STORED"
                and row["item_id"] not in selected and row["name"] in lab.ITEMS
                and row["location"] in (f"drawer:{level}", f"drawer:main:level:{level}")]
        kept_by_id = {item.item_id: item for item in kept}
        selected_ids = {item.item_id for item in items}

        def checkpoint(detail):
            import json

            if detail.get("before_motion"):
                validate_session(request, session, now())
            for entry in detail["temporary_moves"]:
                item = kept_by_id[entry["item_id"]]
                storage.require_unique_stored_class(session.user_id, item.item_id, item.location, item.name)
                current = next(row for row in storage.list_items(session.user_id) if row["item_id"] == item.item_id)
                if current["updated_at"] != item.updated_at:
                    raise RuntimeError("임시 이동할 보관 물품의 DB 상태가 변경됐습니다.")
            storage.set_departure_pending(task_id, session.user_id,
                json.dumps(dict(level=level, **detail), ensure_ascii=False, allow_nan=False))

        def on_result(item, error):
            returning = item.item_id in selected_ids
            try:
                storage.record_item_result(session.user_id, item.item_id, "RETURN" if returning else "STORE",
                    outcome="SUCCESS" if error is None else error.outcome,
                    target_location="tray:1" if returning else item.location,
                    event_id=str(uuid4()), occurred_at=now(), expected_updated_at=item.updated_at,
                    reason=str(error) if error is not None else
                    "사용자 합의: 명령 정상 응답·이동 도착 및 트레이 영상 배치 확인. 사용자 수령 확인은 아님")
            except Exception as db_error:
                raise RuntimeError(f"{item.item_id}: 물리 동작 결과의 DB 저장에 실패했습니다. 전체 완료로 처리하지 않습니다.") from db_error

        hardware.return_items(items, kept, floors[level], on_result, checkpoint)
        hardware.motion.drawer(level, False)
        hardware.motion.robot.require_standby()
        hardware.operator(f"{level}층 서랍 닫기 이동이 완료됐습니다. 닫힘은 센서 대신 합의한 동작 기준으로 판단합니다.")
        storage.clear_departure_pending(task_id)
    if intent == "CHECK_OUT":
        validate_session(request, session, now())
        storage.set_departure_pending(task_id, session.user_id,
                                      "출입증 회수/직접 전달 진행 중")
        try:
            card_handler.deliver(cards[0])
        except ItemMotionError as error:
            storage.record_item_result(session.user_id, cards[0].item_id, "RETURN", outcome=error.outcome,
                target_location="user:" + session.user_id, event_id=str(uuid4()), occurred_at=now(),
                expected_updated_at=cards[0].updated_at, reason=str(error))
            raise
        try:
            storage.record_card_handover(session.user_id, cards[0].item_id, event_id=str(uuid4()),
                                        occurred_at=now(), expected_updated_at=cards[0].updated_at)
        except Exception as error:
            raise RuntimeError("그리퍼 개방은 확인됐지만 출입증 DB 저장에 실패했습니다. 퇴근 성공으로 처리하지 않습니다.") from error
        storage.clear_departure_pending(task_id)
    storage.record_attendance(session.user_id, intent, event_id=str(uuid4()), occurred_at=now())
    dialog.say("요청하신 외출 업무를 완료했습니다. 출입증은 계속 보관합니다."
               if intent == "GO_OUT" else
               "출입증 전달과 기록까지 마쳤습니다. 퇴근을 완료했습니다.")
    return plan
