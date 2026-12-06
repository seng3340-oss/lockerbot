"""한 시점의 정지 RGB-D 처리. 기존 추론/정지 판정/평면 판정을 재사용한다."""
from dataclasses import replace
import math
import time
from copy import deepcopy
import cv2
import numpy as np

from .geometry import camera_pose, transform_points, project, rigid
from .types import Detection, Frame, Intrinsics, Surface, View
from lab_tray_types import TrayPolicy, TrayUncertain, SurfaceSample
from lab_tray_overlap import fit_surface, surface_stability_reason, detect_overlap


def grouped_medians(ids, values):
    """셀별 실측 중앙값. Python에서 셀마다 np.median을 호출하지 않고 같은 값을 계산한다."""
    ids, values = np.asarray(ids), np.asarray(values)
    if len(ids) != len(values):
        raise ValueError("셀 ID와 높이 개수가 다릅니다.")
    if not len(ids):
        return np.array([],dtype=int), np.array([],dtype=float)
    order = np.lexsort((values,ids))
    keys, counts = np.unique(ids[order],return_counts=True)
    starts = np.cumsum(counts)-counts
    ordered = values[order]
    return keys, (ordered[starts+(counts-1)//2]+ordered[starts+counts//2])*.5


def foreground_cells(points, stage):
    """원본 서랍 공간의 2mm 래스터/연결 면적 기준만 재사용한다. 간섭 검사는 호출하지 않는다."""
    from lab_drawer_space import make_grid, RASTER_MM, SPECK_AREA_MM2
    if len(points) == 0:
        return frozenset()
    grid = make_grid(stage.local(stage.corners)[:,:2],pad_mm=0.)
    local = stage.local(points)[:,:2]
    pixels = np.floor(grid.to_px(local)+.5).astype(int)
    inside = ((pixels >= 0).all(axis=1) & (pixels[:,0] < grid.width) & (pixels[:,1] < grid.height))
    pixels, points = pixels[inside], np.asarray(points)[inside]
    tall = np.zeros((grid.height,grid.width),np.uint8)
    tall[pixels[:,1],pixels[:,0]] = 1
    tall = cv2.morphologyEx(tall,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    count,labels,stats,_ = cv2.connectedComponentsWithStats(tall,connectivity=8)
    accepted = np.zeros(count,bool)
    accepted[1:] = stats[1:,cv2.CC_STAT_AREA]*RASTER_MM*RASTER_MM >= SPECK_AREA_MM2
    supported = accepted[labels[pixels[:,1],pixels[:,0]]]
    return frozenset(int(cell) for cell in stage.cell_ids(points[supported]) if cell >= 0)


def process_view(observation_id, candidate_id, frames, stage, calibration, calibration_source, policy):
    """원자료를 바꾸지 않고 실측 격자에 요약한다. 여러 면의 점/법선은 합치지 않는다."""
    started = time.perf_counter()
    if not calibration_source or len(frames) != policy.frames_per_view:
        raise ValueError("보정 출처와 설정한 수의 정지 프레임이 필요합니다.")
    rigid(calibration)
    def frozen_copy(value):
        if value is None:
            return None
        result = np.array(value, copy=True)
        result.flags.writeable = False
        return result
    frames = tuple(replace(f, depth_mm=frozen_copy(f.depth_mm), rgb=frozen_copy(f.rgb),
                           gripper_mask=frozen_copy(f.gripper_mask), interpolated_mask=frozen_copy(f.interpolated_mask),
                           scan_settings=dict(f.scan_settings), sensor_metadata=deepcopy(f.sensor_metadata),
                           raw_detections=tuple(replace(d,mask=frozen_copy(d.mask)) for d in f.raw_detections),
                           detections=tuple(replace(d, mask=frozen_copy(d.mask)) for d in f.detections)) for f in frames)
    if any(f.intrinsics != frames[0].intrinsics for f in frames):
        raise ValueError("한 시점의 내부 파라미터가 바뀌었습니다.")
    if len({f.frame_id for f in frames}) != len(frames):
        raise ValueError("프레임 ID 중복")
    if any(b.captured_at < a.captured_at for a, b in zip(frames, frames[1:])):
        raise ValueError("촬영 시각 역전")
    copied_at = time.perf_counter()
    poses, clouds, valids, surfaces, relation_frames = [], [], [], [], []
    cell_count = len(stage.grid)
    observed_counts, empty_counts = np.zeros(cell_count,int), np.zeros(cell_count,int)
    foreground_counts = np.zeros(cell_count,int)
    height_ids, height_values = [], []
    intr = frames[0].intrinsics
    rr, cc = np.indices((intr.height,intr.width))
    rays = np.stack(((cc-intr.cx)/intr.fx, (rr-intr.cy)/intr.fy, np.ones(rr.shape)), axis=-1)
    issues = set()
    tray_policy = TrayPolicy()  # 기존 표면 기준/깊이 범위를 완화하지 않는다.
    from lab_drawer_space import OCCUPIED_HEIGHT_MM
    for frame in frames:
        intr, depth = frame.intrinsics, np.asarray(frame.depth_mm)
        times = [frame.captured_at, *frame.capture_interval, frame.pose_at]
        native_stationary = (frame.timestamp_source == "native_stationary_before_after_flange"
                             and frame.scan_settings.get("native_stationary_verified") is True)
        sdk_verified = (frame.exposure_sync_verified and
                        frame.sensor_metadata.get("verification") == "sdk_exposure_pose_bracket")
        if (not frame.stationary or not np.isfinite(times).all()
                or frame.capture_interval[1] < frame.capture_interval[0]
                or (not native_stationary and not sdk_verified and
                    (not frame.capture_interval[0] <= frame.captured_at <= frame.capture_interval[1]
                     or frame.capture_interval[1] - frame.capture_interval[0] > policy.max_pose_skew_s
                     or abs(frame.pose_at - frame.captured_at) > policy.max_pose_skew_s))):
            raise ValueError("정지 프레임/촬영 당시 flange 대응을 확인할 수 없습니다.")
        if depth.shape != (intr.height, intr.width):
            raise ValueError("정렬 깊이 크기/카메라 내부 파라미터 불일치")
        if not frame.exposure_sync_verified and not native_stationary:
            issues.add("exposure_pose_sync_unverified")
        pose = camera_pose(frame.flange_pose, calibration)
        poses.append(pose)
        gripper = np.zeros(depth.shape, bool)
        if frame.gripper_mask is None or not frame.gripper_source:
            issues.add("gripper_occlusion_unverified")
        if frame.gripper_mask is not None:
            if np.asarray(frame.gripper_mask).shape != depth.shape:
                raise ValueError("그리퍼 마스크 크기 불일치")
            gripper = np.asarray(frame.gripper_mask, bool)
        interpolated = np.zeros(depth.shape, bool)
        if frame.interpolated_mask is not None:
            if np.asarray(frame.interpolated_mask).shape != depth.shape:
                raise ValueError("보간 마스크 크기 불일치")
            interpolated = np.asarray(frame.interpolated_mask, bool)
        valid = np.isfinite(depth) & (depth >= 150.) & (depth <= 1000.) & ~gripper & ~interpolated
        valids.append(valid.copy())
        z = np.where(valid, depth, 0.)
        camera_points = np.stack(((cc-intr.cx)/intr.fx*z, (rr-intr.cy)/intr.fy*z, z), axis=-1)
        # 기존 transform_points에 실제 flange를 전달한다. TCP 오프셋은 더하지 않는다.
        all_base = transform_points(camera_points.reshape(-1, 3), frame.flange_pose, calibration)
        ceiling=frame.scan_settings.get("max_base_z_mm")
        if ceiling is not None:
            valid &= (all_base[:,2].reshape(depth.shape)<=ceiling)
            valids[-1]=valid.copy()
        directions = rays @ pose[:3,:3].T
        normal = stage.surface_normal
        denominator = directions @ normal
        distance = np.divide((stage.surface_origin-pose[:3,3])@normal, denominator,
                             out=np.zeros(depth.shape), where=np.abs(denominator)>1e-8)
        floor_hits = pose[:3,3] + directions*distance[...,None]
        stage_ray = (stage.cell_ids(floor_hits.reshape(-1,3)).reshape(depth.shape)>=0) & (distance>0)
        grid_ids = stage.cell_ids(all_base).reshape(depth.shape)
        local_height = stage.heights(all_base).reshape(depth.shape)
        keep = valid & (grid_ids >= 0) & (local_height >= -policy.floor_tolerance_mm)
        clouds.append(all_base[keep.ravel()].copy())
        ids, medians = grouped_medians(grid_ids[keep], local_height[keep])
        observed = medians > policy.floor_tolerance_mm
        observed_counts[ids[observed]] += 1
        empty_counts[ids[~observed]] += 1
        height_ids.append(ids)
        height_values.append(medians)
        found = []
        labelled = np.zeros(depth.shape, bool)
        if len({d.local_id for d in frame.detections}) != len(frame.detections):
            raise ValueError("프레임 안 instance ID 중복")
        for detection in frame.detections:
            mask = np.asarray(detection.mask)
            if mask.shape != depth.shape or not math.isfinite(detection.confidence):
                raise ValueError("검출 마스크/점수 오류")
            original = mask > 0
            # 실측 영역 밖의 다른 물품을 stage 물품으로 가져오지 않는다.
            labelled |= original
            visible = original & ~gripper
            good = visible & valid & (grid_ids >= 0)
            pts = all_base[good.ravel()]
            if not original.any():
                continue
            fraction = float(good.sum() / original.sum())
            if len(pts) == 0:
                if (original & stage_ray).any():
                    issues.add(f"depth_missing:{detection.label}:{detection.local_id}")
                continue
            center = np.median(pts, axis=0)
            contours, _ = cv2.findContours(visible.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            boundary = max(contours, key=cv2.contourArea).reshape(-1, 2) if contours else np.empty((0, 2))
            normal = plane_center = rms = None
            reason = ""
            try:
                plane_center, normal, _, rms = fit_surface(pts, tray_policy)
            except TrayUncertain as error:
                reason = str(error)
            ids = frozenset(int(i) for i in grid_ids[good])
            surfaces.append(Surface(frame.frame_id, detection.local_id, detection.label, frame.captured_at,
                                    center, pts.copy(), normal, plane_center, rms, fraction, boundary.copy(), ids,
                                    reason=reason))
            cleaned = np.where(good, 255, 0).astype(np.uint8)
            found.append({"label": detection.label, "conf": detection.confidence, "mask": cleaned})
        foreground = foreground_cells(all_base[(keep & ~labelled & (local_height > max(policy.floor_tolerance_mm,OCCUPIED_HEIGHT_MM))).ravel()],stage)
        if foreground:
            foreground_counts[list(foreground)] += 1
        # 완성본 관계 계산은 종류당 하나만 지원한다. 중복 종류는 그 함수에 넘기지 않는다.
        labels = [d["label"] for d in found]
        from lab_tray_types import DIMENSIONS_MM
        if len(labels) != len(set(labels)):
            issues.add("duplicate_class_relations_unsupported")
        if not set(labels) <= DIMENSIONS_MM.keys():
            issues.add("unregistered_object")
        relation_frames.append((np.where(valid, depth, 0.), frame.flange_pose, found, frame.captured_at))
    needed = math.ceil(len(frames) * policy.min_fraction)
    stable_foreground = np.flatnonzero(foreground_counts >= needed).tolist()
    if stable_foreground:
        issues.add("unlabelled_foreground")
    # 같은 시점 안에서도 label/공간/면 일관성을 확인한다. 옆면 법선을 섞지 않는다.
    stable_surfaces = []
    for sample in surfaces:
        peers = [s for s in surfaces if s.label == sample.label and s.normal is not None
                 and sample.normal is not None and s.stage_cells & sample.stage_cells
                 and np.linalg.norm(s.center - sample.center) <= policy.association_mm
                 and float(s.normal @ sample.normal) >= math.cos(math.radians(policy.same_face_angle_deg))
                 and abs((s.plane_center - sample.plane_center) @ sample.normal) <= policy.same_face_plane_mm]
        frames_seen = {s.frame_id for s in peers}
        ambiguous = len(frames_seen) != len(peers)
        reason = sample.reason
        stable = False
        if len(frames_seen) >= needed and not ambiguous:
            spread = max(np.linalg.norm(s.center - sample.center) for s in peers)
            normal_spread = max(math.degrees(math.acos(np.clip(s.normal @ sample.normal, -1, 1))) for s in peers)
            proxy = SurfaceSample(sample.label, sample.center, sample.points, np.zeros(3), np.empty((0, 3)),
                                  len(frames_seen), normal_spread, float(spread))
            reason = surface_stability_reason(proxy, tray_policy)
            stable = not reason
        if not stable and not reason:
            reason = "같은 면의 5/8 프레임 공간·법선 일관성 부족"
        stable_surfaces.append(replace(sample, stable=stable, reason=reason))
    cell_states = np.full(cell_count,"unknown",dtype="U8")
    cell_states[(observed_counts >= needed)&(empty_counts == 0)] = "observed"
    cell_states[(empty_counts >= needed)&(observed_counts == 0)] = "empty"
    cells = {i:str(state) for i,state in enumerate(cell_states)}
    ids, medians = grouped_medians(np.concatenate(height_ids),np.concatenate(height_values))
    heights = {int(i):float(h) for i,h in zip(ids,medians) if cell_states[i] != "unknown"}
    geometry_finished = time.perf_counter()
    known = not ({"duplicate_class_relations_unsupported", "unregistered_object"} & issues)
    # 관계 계산에 실제 상판 Z를 전달한다. rotated stage 바깥은 이미 마스크에서 제외됨.
    relations = ()
    if known:
        relations = detect_overlap(relation_frames, frames[0].intrinsics, transform_points, calibration,
                                   stage.corners[:, :2].min(axis=0), stage.corners[:, :2].max(axis=0),
                                   min_fraction=policy.min_fraction, policy=tray_policy, return_relations=True)
    return View(observation_id, candidate_id, tuple(frames), tuple(poses), tuple(clouds), tuple(valids),
                tuple(stable_surfaces), cells, heights, relations, known, calibration_source,
                {"policy": vars(policy).copy(), "stage_source": stage.source,
                 "unlabelled_foreground_cells": stable_foreground,
                 "foreground_height_mm":OCCUPIED_HEIGHT_MM,
                 "surface_reference": {"point_base_mm":stage.surface_origin.tolist(),
                     "normal_base":stage.surface_normal.tolist(),
                     "source":"teaching operating plane; physical surface unconfirmed"
                         if stage.surface_reference is None else stage.surface_reference["source"]},
                 "T_flange_camera_mm": np.asarray(calibration).tolist(), "depth_range_mm": [150., 1000.], "surface_policy": vars(tray_policy).copy(),
                 "processing_seconds": {"frame_freeze_s": copied_at-started,
                     "depth_surface_s": geometry_finished-copied_at,
                     "overlap_s": time.perf_counter()-geometry_finished,
                     "total_s": time.perf_counter()-started}}, tuple(sorted(issues)))


def capture_shared(vision, robot, calibration, policy, *, gripper_mask=None, gripper_source="", scan_record=None,
                   teaching=None,purpose="grasp",opening_mm=None,gripper_projection=None,sensor_observer=None):
    """이미 열린 LabVision을 빌려 같은 scan_items 추론·정지 프레임만 추출한다.

    생성/종료/이동/그리퍼/DB 호출 없음. scan_items의 최종 파지 계산 오류는 overview의
    오류 정보로 보존한다. 정지 프레임 수 부족/센서 오류는 예외 그대로 반환한다.
    """
    from lab_tray_vision import _RobotCapture, _ScanCapture, _ScanDiagnostics
    from lab_entry_vision import LabVision, LabVisionError, LabVisionTimeout
    from contextlib import nullcontext
    frames = []
    clock = time.monotonic if sensor_observer is None else sensor_observer.monotonic
    deadline = clock() + policy.capture_timeout_s

    class TimedRobot(_RobotCapture):
        def flange(self):
            start = clock()
            value = super().flange()
            self.pose_at = clock()
            self.query_interval = (start, self.pose_at)
            return value

    diagnostic = _ScanDiagnostics()
    captured_robot = TimedRobot(robot,diagnostic)

    class TimedScan(_ScanCapture):
        def _read(self):
            self.capture_start = clock()
            self.before_query = captured_robot.query_interval
            self.before_flange = tuple(captured_robot.latest)
            if sensor_observer is None:
                rgb, depth = super()._read()
            else:
                rgb, depth, self.sensor_packet = sensor_observer.read_fresh(super()._read,
                    fresh_after=max(self.capture_start,self.before_query[1]),deadline=deadline)
            self.capture_end = clock()
            self.rgb = rgb.copy()
            return rgb, depth

    captured = TimedScan(vision, captured_robot, None,diagnostic)

    def collect(depth, flange, found, _preview_stamp):
        intr = vision._source.intr
        intrinsics = Intrinsics(depth.shape[1], depth.shape[0], intr.fx, intr.fy, intr.cx, intr.cy)
        detections = tuple(Detection(d.get("local_id",str(i)), d["label"], d["mask"].copy(), d["conf"]) for i, d in enumerate(found))
        raw=tuple(Detection(str(i),d["label"],d["mask"].copy(),d["conf"]) for i,d in enumerate(captured.raw_found or ()))
        mask=None if gripper_mask is None else gripper_mask.copy()
        source=gripper_source
        if captured.gripper_pixels is not None:
            mask=captured.gripper_pixels.copy() if mask is None else mask|captured.gripper_pixels
            source=(source+"; " if source else "")+"native tray_finger_regions + measured depth (operational approximation)"
        settings={**options,"purpose":purpose}
        if gripper_projection is not None:
            settings.update(gripper_projection_source=gripper_projection.source,
                            gripper_projection_verified=gripper_projection.verified)
            # 미검증 모델은 후보 예측에만 사용하며 실측 물품을 지우는 근거로 쓰지 않는다.
            if gripper_projection.verified:
                projected=gripper_projection.measured_mask(depth,intrinsics)
                mask=projected if mask is None else mask|projected
                source=(source+"; " if source else "")+gripper_projection.source+"; measured depth"
        metadata = {}
        stamp, timestamp_source, verified = captured.capture_end, 'native_stationary_before_after_flange', False
        settings["native_stationary_verified"] = True
        metadata = dict(verification="native_stationary_before_after_flange",
                        before_flange_pose=captured.before_flange, after_flange_pose=tuple(flange),
                        pose_before_query_interval=captured.before_query,
                        pose_after_query_interval=captured_robot.query_interval)
        if sensor_observer is not None:
            metadata = sensor_observer.verify(captured.sensor_packet, captured.before_query,
                captured_robot.query_interval,max_pose_skew_s=policy.max_pose_skew_s)
            metadata.update(before_flange_pose=captured.before_flange, after_flange_pose=tuple(flange))
            # 가장 오래된 노출 구간의 하한. read/추론 완료 시각으로 나이를 갱신하지 않는다.
            stamp = metadata['exposure_monotonic_interval'][0]
            timestamp_source, verified = 'librealsense_sdk_global_exposure_lower_bound', True
        frames.append(Frame(f"frame-{len(frames)}", stamp,
                            (captured.capture_start, captured.capture_end), captured_robot.pose_at,
                            tuple(flange), intrinsics, depth.copy(), detections, True,
                            mask, source,rgb=captured.rgb.copy(),raw_detections=raw,
                            detection_decisions=tuple((str(i),d["reason"]) for i,d in captured.decisions.items()),
                            scan_settings=settings,sensor_metadata=metadata,
                            exposure_sync_verified=verified,timestamp_source=timestamp_source))
    captured.observer = collect
    scan_error = ""
    scan_detections = None
    scan_exception = None
    # scan_items가 원래 vision._lock을 한 번 소유한다. 외부에서 중첩 획득하지 않는다.
    vision._require_open()
    from lab_tray_scan_contract import observed_scan,scan_options
    options={} if teaching is None else scan_options(teaching,purpose=purpose,opening_mm=opening_mm)
    try:
        with nullcontext() if sensor_observer is None else sensor_observer:
            if sensor_observer is not None:
                sensor_observer.warmup(deadline=deadline)
            remaining = policy.capture_timeout_s if sensor_observer is None else deadline-clock()
            if remaining <= 0:
                raise LabVisionTimeout('SDK clock 준비 후 정량 관측을 위한 시간이 남지 않았습니다.')
            scan_detections = observed_scan(captured, captured_robot, calibration, samples=policy.frames_per_view,
                                 min_fraction=policy.min_fraction, timeout=remaining,**options)
    except LabVisionTimeout as error:
        scan_exception = error
        raise
    except LabVisionError as error:
        scan_exception = error
        if len(frames) != policy.frames_per_view:
            raise
        scan_error = str(error)
    except BaseException as error:
        scan_exception = error
        raise
    finally:
        if scan_record is not None:
            scan_record["diagnostics"] = diagnostic.report(scan_exception)
            scan_record["diagnostics"].update(device=str(getattr(vision,"_device",None)),
                imgsz=getattr(vision,"_imgsz",None),network_inference_reused=True)
            if sensor_observer is not None:
                scan_record["diagnostics"].update(sdk_option_warmup=sensor_observer.warmup_report,
                    sensor_raw_reads=sensor_observer.raw_reads,sensor_option_restore_errors=sensor_observer.restore_errors)
    if scan_record is not None:
        scan_record.update(frames=tuple(frames), detections=scan_detections, scan_error=scan_error,
                           source="original LabVision.scan_items; same stationary frame batch",
                           grasp_checks=tuple(captured.grasp_checks))
    return tuple(frames), scan_error
