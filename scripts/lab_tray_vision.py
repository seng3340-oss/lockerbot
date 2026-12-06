"""겹침 전용 영상 어댑터. Git의 LabVision/scan_items 원본은 수정하지 않는다."""
import math
import time
import json
from dataclasses import replace
import cv2
import numpy as np
import lab_drawer_space as drawer_space
from lab_entry_vision import (LabVision, LabVisionError, LabVisionTimeout, _model_names,
                              STATIONARY_MM, STATIONARY_DEG)


class _ScanDiagnostics:
    """호출을 추가하지 않는 시도별 계측. 미계측 구간은 나머지로 표시한다."""
    def __init__(self):
        self.started = time.perf_counter()
        self.seconds, self.calls = {}, {}
        self.completed_frames = self.stationary_rejected = self.stationary_passed = 0
        self.before = None
        self.after_pending = self.depth_valid = False
        self.await_angle = False

    def call(self, name, function, *args, **kwargs):
        started = time.perf_counter()
        try:
            return function(*args, **kwargs)
        finally:
            self.seconds[name] = self.seconds.get(name, 0.) + time.perf_counter() - started
            self.calls[name] = self.calls.get(name, 0) + 1

    def pose_pair(self, after):
        if not self.after_pending:
            return
        self.after_pending = False
        if not self.depth_valid:
            return
        # 원본의 단락 평가처럼 위치 차이가 크면 각도 함수를 호출하지 않는다.
        try:
            self.await_angle = math.dist(self.before[:3], after[:3]) <= STATIONARY_MM
            if not self.await_angle:
                self.stationary_rejected += 1
        except (TypeError, ValueError):
            pass  # 진단 재계산 실패로 원본 관측의 반환값/예외를 바꾸지 않는다.

    def report(self, error=None):
        total = time.perf_counter() - self.started
        return {"total_s": round(total, 4), "seconds": {k: round(v, 4) for k, v in self.seconds.items()},
                "calls": dict(self.calls), "completed_frames": self.completed_frames,
                "stationary_passed": self.stationary_passed, "stationary_rejected": self.stationary_rejected,
                "other_s": round(max(0., total - sum(self.seconds.values())), 4),
                "reason": "" if error is None else str(error)}


class _TrackerCapture:
    """원본이 실제 사용한 angular_error 반환값만 관찰한다. 중복 호출하지 않는다."""
    def __init__(self, tracker, diagnostics):
        self.tracker, self.diagnostics = tracker, diagnostics

    def __getattr__(self, name):
        return getattr(self.tracker, name)

    def angular_error(self, *args, **kwargs):
        result = self.tracker.angular_error(*args, **kwargs)
        if self.diagnostics.await_angle:
            self.diagnostics.await_angle = False
            if result > STATIONARY_DEG:
                self.diagnostics.stationary_rejected += 1
            else:
                self.diagnostics.stationary_passed += 1
        return result


class _ModelCapture:
    """model.predict의 실제 호출 구간만 측정한다. 추론 결과/인자는 그대로 전달한다."""
    def __init__(self, model, diagnostics):
        self.model, self.diagnostics = model, diagnostics

    def __getattr__(self, name):
        return getattr(self.model, name)

    def predict(self, *args, **kwargs):
        return self.diagnostics.call("model_predict_s", self.model.predict, *args, **kwargs)


class _RobotCapture:
    def __init__(self, robot, diagnostics=None):
        self.robot, self.latest, self.diagnostics = robot, None, diagnostics

    def flange(self):
        result = (self.robot.flange() if self.diagnostics is None else
                  self.diagnostics.call("flange_rpc_s", self.robot.flange))
        self.latest = tuple(result)
        if self.diagnostics is not None:
            self.diagnostics.pose_pair(self.latest)
        return result

    def __getattr__(self, name):
        return getattr(self.robot, name)

    def tcp(self):
        value=self.robot.tcp()
        self.latest_tcp=value[0]
        return value


class _ScanCapture:
    """원본 스캐너의 읽기/출력 인자를 관찰한다. 추론이나 프레임을 추가하지 않는다."""
    def __init__(self, vision, robot, observer, diagnostics=None):
        self.vision, self.robot, self.observer = vision, robot, observer
        self.diagnostics = diagnostics
        if diagnostics is not None:
            self._item_model = _ModelCapture(vision._item_model, diagnostics)
            self._tracker = _TrackerCapture(vision._tracker, diagnostics)
        self.depth = None
        self.raw_found=None
        self.active_detection=None
        self.decisions={}
        self.scan_options={}
        self.finger_regions=None
        self.gripper_pixels=None
        self.native_clusters = None
        self.grasp_checks = []

    def _mask_point(self, mask, depth, intr, min_depth, max_depth):
        point=self.vision._mask_point(mask,depth,intr,min_depth,max_depth)
        if self.raw_found is not None and self.active_detection is not None:
            raw=self.raw_found[self.active_detection]
            removed=np.count_nonzero((raw["mask"]>0)&(mask==0))
            mostly=2*removed>=max(1,cv2.countNonZero(raw["mask"]))
            reason="depth_missing" if point is None else "grasp_unavailable"
            if mostly and point is None:
                reason="gripper_excluded"
            if point is not None and self.scan_options.get("max_base_z_mm") is not None:
                base=self.vision._tracker.transform_points(point,self.robot.latest,self.scan_calibration)
                if base[2]>self.scan_options["max_base_z_mm"]:
                    reason="height_excluded"
            self.decisions[self.active_detection]={"mask":mask.copy(),"reason":reason,"mostly_gripper":mostly}
        return point

    def _nearest_cluster(self,*args):
        self.native_clusters = args[0]  # 원본이 갱신하는 같은 list를 읽기 전용으로 보존한다.
        if self.raw_found is not None and self.active_detection is not None:
            self.decisions[self.active_detection]["reason"]="accepted"
        return self.vision._nearest_cluster(*args)

    def _stable_grasp(self, samples):
        cluster = next((value for value in self.native_clusters or () if value["grasps"] is samples), None)
        proof = dict(label=None if cluster is None else cluster["label"], grasps_id=id(samples),
                     success=False, result=None, error=None, detection=None,
                     source="original LabVision._stable_grasp; same cluster grasps list")
        self.grasp_checks.append(proof)
        try:
            result = self.vision._stable_grasp(samples)
        except BaseException as error:
            proof["error"] = error
            raise  # require_axis=False의 원래 fallback도 그대로 실행한다.
        proof.update(success=cluster is not None, result=result)
        return result

    def bind_grasp_checks(self, detections):
        # 기존 수납의 종류당 한 개 범위만 연결한다. 중복 종류는 임의 병합하지 않는다.
        for proof in self.grasp_checks:
            matches = [item for item in detections if item.label == proof["label"]]
            same_label = [value for value in self.grasp_checks if value["label"] == proof["label"]]
            if len(matches) == len(same_label) == 1:
                proof["detection"] = matches[0]

    def _structured_found(self):
        result=[]
        for index,raw in enumerate(self.raw_found):
            decision=self.decisions.get(index,{"reason":"not_requested","mask":raw["mask"]})
            self.decisions[index]=decision
            # 폭/윤곽 계산에 실패한 손가락 오검출도 최신 본체의 제외 규칙을 따른다.
            if decision.get("mostly_gripper") and decision["reason"]=="grasp_unavailable":
                decision["reason"]="gripper_excluded"
            if decision["reason"] not in ("gripper_excluded","height_excluded","not_requested"):
                result.append({**raw,"local_id":str(index),"mask":decision["mask"]})
        opening=self.scan_options.get("finger_opening_mm")
        if opening is not None and getattr(self.robot,"latest_tcp",None) is not None:
            if self.finger_regions is None:
                from lab_entry_vision import tray_finger_regions
                self.finger_regions=tray_finger_regions(self.depth.shape,self.vision._source.intr,
                    self.robot.latest_tcp,self.robot.latest,self.scan_calibration,opening)
            pixels=np.zeros(self.depth.shape,bool)
            for region,far in self.finger_regions:
                pixels |= region & (~np.isfinite(self.depth)|(self.depth<=far))
            self.gripper_pixels=pixels
        return result

    def __getattr__(self, name):
        return getattr(self.vision, name)

    def _read(self):
        image, depth = (self.vision._read() if self.diagnostics is None else
                        self.diagnostics.call("camera_read_s", self.vision._read))
        if self.diagnostics is None:
            self.depth = None if depth is None else depth.copy()
        else:
            self.depth = None if depth is None else self.diagnostics.call("capture_copy_s", depth.copy)
            self.diagnostics.before = self.robot.latest
            self.diagnostics.depth_valid = depth is not None
            self.diagnostics.after_pending = True
        return image, depth

    def _preview(self, image, lines, **kwargs):
        if self.raw_found is not None:
            if self.diagnostics is not None:
                self.diagnostics.completed_frames+=1
            self.observer(self.depth,self.robot.latest,self._structured_found(),time.monotonic())
            if self.diagnostics is None:
                return self.vision._preview(image,lines,**kwargs)
            return self.diagnostics.call("preview_s",self.vision._preview,image,lines,**kwargs)
        # 원본 scan_items의 고정 ITEM SCAN 출력: '<class> <score> [w=.../(no depth)]'.
        # 모델명이 정확히 일치하는 토큰만 수집한다. 표시 문자열 변경을 임의 추측하지 않는다.
        if not lines or lines[0] != "ITEM SCAN":
            raise LabVisionError("원본 물품 스캔의 관측 연결점을 확인할 수 없습니다.")
        if self.diagnostics is not None:
            self.diagnostics.completed_frames += 1
        names = set(_model_names(self.vision._item_model).values())
        found = []
        for mask, text in kwargs.get("outlines", ()):
            parts = text.split()
            if len(parts) < 2 or parts[0] not in names:
                raise LabVisionError("원본 물품 스캔의 물품 표기 형식이 변경되었습니다.")
            try:
                confidence = float(parts[1])
            except ValueError as error:
                raise LabVisionError("원본 물품 스캔의 신뢰도 표기 형식이 변경되었습니다.") from error
            # 이미 원본 모델의 confidence 필터를 통과한 mask다. 이 점수로 재필터링하지 않는다.
            found.append({"label": parts[0], "conf": confidence, "mask": mask})
        self.observer(self.depth, self.robot.latest, found, time.monotonic())
        if self.diagnostics is None:
            return self.vision._preview(image, lines, **kwargs)
        return self.diagnostics.call("preview_s", self.vision._preview, image, lines, **kwargs)


class TrayVision(LabVision):
    """새 실행기에서만 사용하는 확장. 일반 출근은 원본 LabVision을 사용한다."""
    tray_trace = None

    def _trace(self, kind, **values):
        if self.tray_trace is not None:
            try:
                self.tray_trace(kind, **values)
            except OSError:
                pass  # 부가 진단 저장 실패가 원본 관측 예외를 가리지 않는다.
    def __init__(self, *args, load_card=True, **kwargs):
        self._tray_load_card = load_card
        super().__init__(*args, **kwargs)

    def _load_card_model(self, weights):
        if not self._tray_load_card:
            return None
        return super()._load_card_model(weights)

    def scan_items(self, robot, calibration, *args, frame_observer=None, diagnostics=None, **kwargs):
        if frame_observer is None:
            return super().scan_items(robot, calibration, *args, **kwargs)
        captured_robot = _RobotCapture(robot, diagnostics)
        captured_vision = _ScanCapture(self, captured_robot, frame_observer, diagnostics)
        # 시그니처/바디가 Git과 동일한 원본 함수를 직접 실행한다. 새 일반 스캔 복사본은 없다.
        from lab_tray_scan_contract import observed_scan
        return observed_scan(captured_vision, captured_robot, calibration, *args, **kwargs)

    def observe_tray(self, robot, calibration, teaching, *, timeout=15., samples=8,
                     min_fraction=.6, conf=.6, policy=None, diagnostics=True, method="center_normal"):
        """기존 scan_items()를 한 번 실행하고 같은 8프레임에 겹침 판정 자료만 추가한다.

        카메라 읽기·정지 판정·물품 추론·대표 깊이·평면 파지는 모두 scan_items()가 수행한다.
        정상 수납에는 그 함수가 반환한 ItemDetection 객체를 그대로 전달한다.
        """
        from lab_tray_types import DIMENSIONS_MM, SurfaceSample, TrayObservation, TrayPolicy, TrayUncertain
        from lab_tray_overlap import (detect_overlap, fit_surface, estimate_item_pose, tray_reference_plane,
                                      plane_z_at, reflection_boundary_geometry)
        from lab_entry import item_grasp_angles
        from scipy.spatial.transform import Rotation

        policy = policy or TrayPolicy()
        if method not in ("center_normal", "reflection"):
            raise ValueError(f"지원하지 않는 트레이 방식: {method}")
        diagnostic = _ScanDiagnostics() if diagnostics else None
        self._last_tray_scan_diagnostics = None
        corners = np.array([teaching[n]["tcp"][:3] for n in ("tray_corner_a", "tray_corner_b")])
        low, high, table_z = corners[:, :2].min(axis=0), corners[:, :2].max(axis=0), corners[:, 2].min()
        needed = math.ceil(samples * min_fraction)
        with self._lock:
            self._require_open()
            intr, transform = self._source.intr, self._tracker.transform_points
            records, issues, coverage, depthless = {}, set(), [], {}
            detected_counts = {}
            retry_reasons = []
            scan_started = time.monotonic()
            frames = []
            def collect(depth, flange, found, stamp):
                # 다음 프레임의 센서/모델 버퍼 재사용에 영향받지 않는 같은 관측 자료.
                def save():
                    detections = tuple({**item, "mask": item["mask"].copy()} for item in found)
                    frames.append((depth.copy(), tuple(flange), detections, stamp))
                if diagnostic is None:
                    save()
                else:
                    diagnostic.call("capture_copy_s", save)

            scan_error = ""
            scan_detections = None
            scan_exception = None
            try:
                from lab_tray_scan_contract import scan_options
                options=scan_options(teaching,require_latest=False)
                scan_detections = self.scan_items(
                    robot, calibration, timeout=timeout, samples=samples,
                    min_fraction=min_fraction, conf=conf, frame_observer=collect, diagnostics=diagnostic,**options)
            except LabVisionTimeout as error:
                scan_exception = error
                raise  # 카메라/정지 프레임 제한은 기존 스캔 오류 그대로 전달.
            except LabVisionError as error:
                scan_exception = error
                if len(frames) != samples:
                    raise  # 8프레임 전에 생긴 카메라 오류는 정상 관측으로 바꾸지 않는다.
                # 겹침으로 하부 윤곽의 평면 파지가 실패할 수 있다. 같은 8프레임으로
                # 상부를 판단하되, 정상 분기에서 기존 스캔 오류를 무시하지 않는다.
                scan_error = str(error)
            except BaseException as error:
                scan_exception = error
                raise
            finally:
                if diagnostic is not None:
                    self._last_tray_scan_diagnostics = diagnostic.report(scan_exception)
                    self._trace("scan_diagnostics", method=method, **self._last_tray_scan_diagnostics)
                    try:
                        print("[트레이 스캔 진단] " + json.dumps(self._last_tray_scan_diagnostics, ensure_ascii=False), flush=True)
                    except OSError:
                        pass  # 부가 진단 출력 실패로 원본 관측 반환/예외를 가리지 않는다.
            common_scan_finished = time.monotonic()
            if scan_error:
                print(f"[기존 물품 스캔 판정] {scan_error}", flush=True)
            overlap_relations = detect_overlap(
                frames, intr, transform, calibration, low, high,
                min_fraction=min_fraction, policy=policy, return_relations=True)
            overlap_detected = bool(overlap_relations)
            if not overlap_detected:
                # 이전에는 아래 겹침용 표면/치수/미인식 영역 계산을 모든 물품에 적용했다.
                # 기존 스캔이 성공해도 그 추가 계산 때문에 정상 수납을 차단하므로 사용하지 않는다.
                finished = time.monotonic()
                print(f"[트레이 스캔 시간] 정지 프레임 {len(frames)}/{samples}, 합계 {finished - scan_started:.2f}초 "
                      f"(기존 스캔 {common_scan_finished - scan_started:.2f}초, "
                      f"겹침 확인 {finished - common_scan_finished:.2f}초)", flush=True)
                if scan_detections is None:
                    # 원래 스캔 오류로 반환값이 없을 때 안내할 종류만 보존한다. 수납 허용에는 쓰지 않는다.
                    counts = {}
                    for _, _, found, _ in frames:
                        for label in {item["label"] for item in found}:
                            counts[label] = counts.get(label, 0) + 1
                    labels = tuple(sorted(label for label, count in counts.items() if count >= needed))
                else:
                    labels = tuple(item.label for item in scan_detections)
                return TrayObservation(
                    (), np.empty((0, 3)), np.array([], dtype=str), frames[-1][3], 0.,
                    detected_labels=labels,
                    scan_detections=scan_detections, scan_error=scan_error,
                    overlap_detected=False, method=method)
            upper_labels = {upper for upper, _ in overlap_relations}
            taken = 0
            scene = np.empty((0, 3))
            scene_labels = np.array([], dtype=str)
            rows = cols = rays = None
            ray_shape = None
            for taken, (depth, after, found, stamp) in enumerate(frames, start=1):
                origin = np.asarray(transform(np.zeros(3), after, calibration), float)
                # 픽셀 광선은 카메라 내부 파라미터·영상 크기가 같으면 8프레임 동안 같다.
                # BASE 방향/점군은 각 프레임의 실제 flange 자세로 계속 새로 계산한다.
                if ray_shape != depth.shape:
                    rows, cols = np.mgrid[0:depth.shape[0]:policy.cloud_stride, 0:depth.shape[1]:policy.cloud_stride]
                    rays = np.column_stack(((cols.ravel() - intr.cx) / intr.fx,
                                            (rows.ravel() - intr.cy) / intr.fy, np.ones(cols.size)))
                    ray_shape = depth.shape
                directions = np.asarray(transform(rays, after, calibration), float) - origin
                downward = directions[:, 2] < -.05
                distance = np.divide(table_z - origin[2], directions[:, 2],
                                     out=np.zeros(cols.size), where=downward)
                table_hits = origin + directions * distance[:, None]
                roi = (downward & (distance > 0) & (table_hits[:, :2] >= low).all(axis=1)
                       & (table_hits[:, :2] <= high).all(axis=1))
                zs = depth[rows, cols].ravel().astype(float)
                valid = (zs >= 150.) & (zs <= 1000.)
                coverage.append(float((valid & roi).sum() / max(1, roi.sum())))
                positions = origin + directions * zs[:, None]
                keep = (valid & (positions[:, :2] >= low - 30.).all(axis=1)
                        & (positions[:, :2] <= high + 30.).all(axis=1))
                labels_at_pixels = np.full(depth.shape, "", dtype="U32")
                # found는 실제 scan_items()가 이 프레임에서 추론한 결과 그대로다.
                seen = set()
                frame_detected = set()
                for item in sorted(found, key=lambda i: i["conf"]):
                    mask, label = item["mask"], item["label"]
                    point = self._mask_point(mask, depth, intr, 150., 1000.)
                    if point is None:
                        depthless[label] = depthless.get(label, 0) + 1
                        frame_detected.add(label)
                        continue
                    center = np.asarray(transform(point, after, calibration), float)
                    if not ((center[:2] >= low).all() and (center[:2] <= high).all()):
                        continue
                    frame_detected.add(label)
                    if label not in DIMENSIONS_MM:
                        issues.add(f"지원하지 않는 물품: {label}")
                    if label in seen:
                        issues.add(f"{label}: 동일 종류가 여러 개 탐지됐습니다.")
                    seen.add(label)
                    inner = cv2.erode(mask, np.ones((5, 5), np.uint8))
                    rr, cc = np.nonzero(inner if cv2.countNonZero(inner) >= 30 else mask)
                    dz = depth[rr, cc].astype(float)
                    good = (dz >= 150.) & (dz <= 1000.)
                    cloud = np.asarray(transform(np.column_stack(((cc[good] - intr.cx) / intr.fx * dz[good],
                                                                   (rr[good] - intr.cy) / intr.fy * dz[good], dz[good])),
                                                 after, calibration), float)
                    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    boundary = max(contours, key=cv2.contourArea).reshape(-1, 2)
                    if label in upper_labels and ((boundary.min(axis=0) <= 1).any() or (boundary.max(axis=0) >= [depth.shape[1] - 2, depth.shape[0] - 2]).any()):
                        issues.add(f"{label}: 윤곽이 영상 가장자리에 걸렸습니다.")
                    uv_rays = np.column_stack(((boundary[:, 0] - intr.cx) / intr.fx,
                                               (boundary[:, 1] - intr.cy) / intr.fy, np.ones(len(boundary))))
                    sample = SurfaceSample(label, center, cloud, origin,
                                           np.asarray(transform(uv_rays, after, calibration), float) - origin)
                    if method == "reflection" and label in upper_labels:
                        _, boundary_rays, boundary_points = reflection_boundary_geometry(
                            mask, depth, intr, transform, after, calibration, origin=origin)
                        sample = replace(sample, boundary_rays=boundary_rays, boundary_points=boundary_points)
                    records.setdefault(label, []).append(sample)
                    labels_at_pixels[mask > 0] = label
                for label in frame_detected:
                    detected_counts[label] = detected_counts.get(label, 0) + 1
                scene, scene_labels = positions[keep], labels_at_pixels[rows, cols].ravel()[keep]
                # 미리보기도 기존 scan_items()의 ITEM SCAN 출력을 사용한다.
            result = []
            original_centers = {item.label: np.asarray(item.xyz) for item in (scan_detections or ())}
            original_axes = {}
            for item in scan_detections or ():
                grasp_angles = item_grasp_angles(item.short_axis_deg, teaching["tray_pick_axis"]["tcp"][3:], item.axis_period_deg)
                axis = Rotation.from_euler("ZYZ", grasp_angles, degrees=True).apply([1., 0., 0.])
                original_axes[item.label] = math.degrees(math.atan2(axis[1], axis[0]))
            for label, count in depthless.items():
                if label in upper_labels and len(records.get(label, ())) < needed:
                    issues.add(f"{label}: 유효 깊이가 부족합니다(깊이 실패 {count}/{samples}프레임).")
                    retry_reasons.append(f"{label}: 유효 깊이를 다시 관측합니다.")
            for label, entries in records.items():
                if len(entries) < needed:
                    if label in upper_labels:
                        issues.add(f"{label}: {len(entries)}/{samples}프레임만 인식됐습니다.")
                    continue
                centers = np.array([e.center for e in entries])
                spread = float(np.linalg.norm(centers - np.median(centers, axis=0), axis=1).max())
                normals, poses = [], []
                last_surface_diagnostic = None
                for entry in entries:
                    try:
                        fitted = fit_surface(entry.points, policy)
                        normals.append(fitted[1])
                        # 동일 점군을 다시 RANSAC/SVD 하지 않고 방금 얻은 표면을 재사용한다.
                        poses.append(estimate_item_pose(
                            replace(entry, closing_axis_deg=original_axes.get(label)), policy, fitted=fitted,
                            method=method if label in upper_labels else "center_normal"))
                    except TrayUncertain as error:
                        last_surface_diagnostic = getattr(error, "diagnostic", last_surface_diagnostic)
                        pass  # 하부 물체의 평면 실패가 상부 물체의 관측을 버리지 않게 한다.
                if label in upper_labels and len(poses) < needed and last_surface_diagnostic is not None:
                    self._trace("surface_rejected", method=method, diagnostic=last_surface_diagnostic)
                    try:
                        print("[트레이 표면 진단] " + json.dumps(last_surface_diagnostic, ensure_ascii=False), flush=True)
                    except OSError:
                        pass
                if label in upper_labels and poses:
                    self._trace("item_model", method=method, diagnostic=poses[-1].size_diagnostic)
                    try:
                        print("[트레이 명목 모델] " + json.dumps(poses[-1].size_diagnostic, ensure_ascii=False), flush=True)
                    except OSError:
                        pass
                angle_spread = (max(math.degrees(math.acos(np.clip(n @ normals[-1], -1., 1.))) for n in normals)
                                if len(normals) >= needed else float("inf"))
                axis_spread, width_spread = 0., 0.
                if len(poses) >= needed:
                    reference_axis = poses[-1].closing
                    same_sides = abs(poses[-1].width - poses[-1].length) < 1e-6
                    axis_spread = max(math.degrees(math.acos(np.clip(
                        max(abs(p.closing @ reference_axis), abs(np.cross(p.normal, p.closing) @ reference_axis))
                        if same_sides else abs(p.closing @ reference_axis), -1., 1.))) for p in poses)
                    width_spread = max(p.observed_width_mm for p in poses) - min(p.observed_width_mm for p in poses)
                else:
                    axis_spread = float("inf")
                last = entries[-1]
                # 마지막 프레임 자료를 함께 사용: 이전 마스크/현재 깊이를 혼합하지 않는다.
                if label in upper_labels and label not in seen:
                    retry_reasons.append(f"{label}: 마지막 프레임의 유효 깊이/인식을 다시 확인합니다.")
                # 기존 스캔에 파지 가능한 대표점이 있으면 8프레임 중앙값을 그대로 쓴다.
                # 하부 가림으로 기존 평면 파지만 실패한 경우에는 같은 프레임의 점군을 사용.
                center = original_centers.get(label, last.center)
                result.append(SurfaceSample(label, center, last.points, last.ray_origin,
                                            last.boundary_rays, len(entries), angle_spread, spread, axis_spread, width_spread,
                                            boundary_points=last.boundary_points,
                                            closing_axis_deg=original_axes.get(label)))
            # 추가 겹침 자료의 바닥 판정만 실제 관측 트레이 면에 맞춘다.
            # 원래 scan_items의 대표 깊이와 기존 prepare_picks의 table_z는 그대로 둔다.
            tray_plane = tray_reference_plane(scene[scene_labels == ""], table_z, policy, allow_nominal=False)
            foreground = np.zeros(len(scene), dtype=bool)
            if tray_plane is not None:
                foreground = ((scene[:, 2] > plane_z_at(tray_plane, scene[:, :2]) + drawer_space.OCCUPIED_HEIGHT_MM)
                              & (scene[:, :2] >= low).all(axis=1) & (scene[:, :2] <= high).all(axis=1)
                              & (scene_labels == ""))
            # 센서 픽셀 수가 아닌 BASE 2 mm 격자의 면적으로 작은 잡음을 제외한다.
            cells = np.unique(np.floor(scene[foreground, :2] / 2.).astype(int), axis=0)
            unlabelled = False
            if len(cells):
                cells -= cells.min(axis=0)
                grid = np.zeros(tuple(cells.max(axis=0)[::-1] + 1), np.uint8)
                grid[cells[:, 1], cells[:, 0]] = 1
                _, _, stats, _ = cv2.connectedComponentsWithStats(grid, connectivity=8)
                unlabelled = any(area * 4. >= drawer_space.SPECK_AREA_MM2 for area in stats[1:, cv2.CC_STAT_AREA])
            # 8프레임 중 최소 5프레임의 신뢰도를 적용. 마지막 장면이 불량이면 과거 자료로 집지 않는다.
            stable_coverage = sorted(coverage, reverse=True)[needed - 1]
            finished = time.monotonic()
            print(f"[트레이 스캔 시간] 정지 프레임 {taken}/{samples}, 합계 {finished - scan_started:.2f}초 "
                  f"(기존 스캔 {common_scan_finished - scan_started:.2f}초, "
                  f"겹침 자료 계산 {finished - common_scan_finished:.2f}초)", flush=True)
            return TrayObservation(tuple(result), scene, scene_labels, stamp, stable_coverage,
                                   tuple(sorted(issues)), unlabelled, "; ".join(retry_reasons),
                                   tuple(sorted(label for label, count in detected_counts.items() if count >= needed)),
                                   scan_detections, scan_error, tray_plane, overlap_detected=True,
                                   overlap_relations=overlap_relations, method=method)
