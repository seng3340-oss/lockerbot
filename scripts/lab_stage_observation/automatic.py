"""첫 정지 RGB-D의 거리/FoV/운영 영역에서 추가 관측 후보를 계산한다.

실물 반경/회전 승인값을 보유하지 않는다. 계산한 작은 이동도 경로 안전 증거가
아니며 선택 후 원본 controller IK/FK/MoveJ 검사를 거친다. 카메라/추론/RPC 생성 없음.
"""
from dataclasses import replace
import math
import numpy as np

from .adaptive import AdaptiveCandidates
from .geometry import rigid


class AutomaticCandidates:
    """추가 후보 수에는 기준 관측을 포함하지 않는다.

    initial_slots는 Session의 슬롯 계약만 만든다. 첫 기준 관측이 수집되기 전에는
    추가 자세/이동을 만들지 않는다. 이후 그 첫 실제 촬영 자세에 후보 위치를 고정하고
    매번 새 장면의 unknown/물품/그리퍼 가림을 AdaptiveCandidates로 재평가한다.
    """
    def __init__(self, baseline, policy, gripper_projection=None):
        rigid(baseline.camera_pose)
        self.baseline = baseline
        self.policy = policy
        self.gripper_projection = gripper_projection
        self._adaptive = None
        self.last_metadata = {"status":"awaiting_baseline_rgbd", "candidate_count":policy.candidate_count,
                              "baseline_in_candidate_count":False, "physical_path_validated":False,
                              "source":"first stationary aligned RGB-D; no field motion parameters invented"}

    def initial_slots(self):
        return tuple(replace(self.baseline, candidate_id=f"view-{i+1}",
                             camera_pose=self.baseline.camera_pose.copy(), target_joints=None, via_joints=(),
                             source="automatic placeholder; baseline RGB-D not collected; not a movement target")
                     for i in range(self.policy.candidate_count))

    def _reject(self, reason):
        self.last_metadata = {**self.last_metadata,"status":"unavailable", "reason":reason,
                              "physical_path_validated":False}
        raise ValueError("자동 관측 후보 계산 불가: "+reason)

    def _derive(self, scene, current):
        if not scene.views:
            self._reject("initial_stationary_baseline_required")
        view = scene.views[0]
        frames = tuple(view.frames)
        if not frames or not (len(frames)==len(view.camera_poses)==len(view.points_base)==len(view.valid_depth)):
            self._reject("baseline_frame_pose_depth_correspondence_missing")
        stamps = [frame.captured_at for frame in frames]
        if (not math.isfinite(current.observed_at)
                or any(not math.isfinite(stamp) or stamp>current.observed_at for stamp in stamps)):
            self._reject("baseline_timestamp_nonfinite_or_future")
        if any(not frame.stationary for frame in frames):
            self._reject("baseline_not_stationary")
        actual = rigid(view.camera_poses[-1]).copy()
        stage = scene.stage
        height = float((actual[:3,3]-stage.surface_origin) @ stage.surface_normal)
        divisor = float(actual[:3,2] @ stage.surface_normal)
        if height<=0 or abs(divisor)<np.finfo(float).eps:
            self._reject("camera_not_above_or_not_facing_operating_plane")
        ray_distance = -height/divisor
        intersection = actual[:3,3]+ray_distance*actual[:3,2]
        if ray_distance<=0 or not np.isfinite(intersection).all():
            self._reject("camera_forward_ray_does_not_intersect_operating_plane")
        intr = frames[-1].intrinsics
        if any(frame.intrinsics!=intr for frame in frames):
            self._reject("baseline_intrinsics_changed")
        depths, support = [], []
        for frame, pose, points, mask in zip(frames,view.camera_poses,view.points_base,view.valid_depth):
            mask, raw = np.asarray(mask,bool), np.asarray(frame.depth_mm)
            if mask.shape!=(intr.height,intr.width) or raw.shape!=mask.shape:
                self._reject("baseline_aligned_depth_shape_mismatch")
            measured = raw[mask]
            if len(measured) and (not np.isfinite(measured).all() or np.any(measured<=0)):
                self._reject("baseline_valid_mask_contains_invalid_depth")
            cloud = np.asarray(points,float)
            if cloud.size==0 or not len(measured):
                continue
            if cloud.ndim!=2 or cloud.shape[1]!=3 or not np.isfinite(cloud).all():
                self._reject("baseline_stage_cloud_invalid")
            camera = rigid(pose)
            optical_z = ((cloud-camera[:3,3]) @ camera[:3,:3])[:,2]
            if np.any(optical_z<=0) or not np.isfinite(optical_z).all():
                self._reject("baseline_stage_points_not_in_front_of_camera")
            depths.append(float(np.median(optical_z)))
            support.append(len(cloud))
        if not depths:
            self._reject("no_measured_stage_depth; distance not replaced with model or test value")
        standoff = float(np.median(depths))
        fov = np.array([2.*math.atan2(intr.width,2.*intr.fx),
                        2.*math.atan2(intr.height,2.*intr.fy)])
        sides = np.array([np.linalg.norm(stage.corners[i]-stage.corners[0]) for i in (1,3)])
        count = self.policy.candidate_count
        angle = float(fov.min()/(2.*count))
        radius = float(min(sides.min()/count,standoff*math.tan(angle)))
        self.last_metadata = {"status":"derived", "source_observation_id":view.observation_id,
            "source_candidate_id":view.candidate_id, "source_frame_ids":[frame.frame_id for frame in frames],
            "source_captured_at":stamps, "candidate_count":count,"baseline_in_candidate_count":False,
            "measured_standoff_mm":standoff,"standoff_definition":"median of per-frame optical-Z medians from valid measured stage Base points",
            "measured_stage_point_counts":support,"fov_rad":fov.tolist(),"angle_budget_rad":angle,
            "angle_budget_deg":math.degrees(angle),"radius_mm":radius,"operating_sides_mm":sides.tolist(),
            "derivation":"angle=min(FoV)/(2*N); radius=min(min(operating sides)/N, measured_standoff*tan(angle))",
            "path_reference_mm":stage.observation_center.tolist(),"geometric_center_mm":stage.geometric_center.tolist(),
            "actual_baseline_camera_pose":actual.tolist(),"baseline_forward_plane_intersection_mm":intersection.tolist(),
            "stage_source":stage.source,"calibration_source":view.calibration_source,
            "physical_boundary_confirmed":False,"physical_path_validated":False,
            "source":"first actual stationary RGB-D + aligned intrinsics + caller operating teaching; geometric heuristic, not validated motion envelope",
            "motion_checks":"selected candidate uses original controller IK/FK/MoveJ; swept path, exit and mounted-tool clearance not verified"}
        if not math.isfinite(radius) or radius<=self.policy.duplicate_position_mm:
            self._reject("derived_radius_not_distinct_under_existing_duplicate_position_mm")
        mask = self.baseline.gripper_mask
        if self.gripper_projection is not None:
            mask = self.gripper_projection.mask(intr)
        elif mask is not None and np.asarray(mask).shape!=(intr.height,intr.width):
            self._reject("baseline_gripper_mask_intrinsics_mismatch")
        # 사각형의 변/모서리 방향. 직사각형 비율을 반영하며 45도/360도 방문을 강제하지 않는다.
        corners = np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]]) * (sides/2.)
        seeds, directions = [], []
        for i in range(count):
            perimeter = 4.*i/count
            edge = int(perimeter)
            fraction = perimeter-edge
            direction = corners[edge]*(1.-fraction)+corners[(edge+1)%4]*fraction
            direction /= np.linalg.norm(direction)
            directions.append(direction.tolist())
            offset = stage.basis[:,:2] @ direction * radius
            target = actual.copy()
            # 명시된 경로 기준점은 유지한다. 물품 더미/영역 기하학적 중심으로 대체하지 않는다.
            target[:3,3] = stage.observation_center+(actual[:3,3]-stage.observation_center)+offset
            seeds.append(replace(self.baseline,candidate_id=f"view-{i+1}",camera_pose=target,
                intrinsics=intr,target_joints=None,via_joints=(),gripper_mask=mask,
                source=f"automatic from {view.observation_id}; measured standoff={standoff:.6g} mm; derived radius={radius:.6g} mm; angle budget={math.degrees(angle):.6g} deg; physical path unverified"))
        self.last_metadata["stage_local_directions"] = directions
        self._adaptive = AdaptiveCandidates(tuple(seeds),max_aim_shift_mm=radius,
            max_rotation_deg=math.degrees(angle),prepare=lambda candidate,current:candidate,
            gripper_projection=self.gripper_projection)

    def __call__(self, scene, current):
        if self._adaptive is None:
            self._derive(scene,current)
        candidates = self._adaptive(scene,current)
        self.last_metadata = {**self.last_metadata,"regenerated_from_observation_ids":[v.observation_id for v in scene.views],
                              "status":"derived", "physical_path_validated":False}
        return candidates
