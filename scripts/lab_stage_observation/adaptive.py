"""스테이지 기준 후보 슬롯을 유지하며 장면에 따라 조준 자세를 다시 만든다."""
from dataclasses import replace
import math
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import project, rigid
from .occlusion import occlusion_fractions


class AdaptiveCandidates:
    """명시적 현장 한계 안에서만 자세를 갱신한다. 각도/이동 허용값 기본값 없음.

    seed 카메라 위치는 기존 스테이지 기준으로 유지한다. unknown 격자와 현재 실제
    물품 표면의 가중 중심으로 조준점을 갱신한다. 물품 미검출 시에도 동작한다.
    prepare(candidate, current)는 새 자세의 IK 관절/검사 경유점을 준비하는 읽기 전용
    콜백이다. 순위/이동 검사는 이 콜백과 별도로 매번 수행한다.
    """
    def __init__(self, seeds, *, max_aim_shift_mm, max_rotation_deg, prepare,
                 min_stage_fov_fraction=.5, gripper_projection=None):
        if (not math.isfinite(max_aim_shift_mm) or max_aim_shift_mm < 0
                or not math.isfinite(max_rotation_deg) or not 0 <= max_rotation_deg < 90
                or not 0 < min_stage_fov_fraction <= 1 or not callable(prepare)):
            raise ValueError("명시적 조준 이동/각도 한계와 새 IK 준비 콜백이 필요합니다.")
        self.seeds = tuple(seeds)
        self.max_aim_shift_mm = max_aim_shift_mm
        self.max_rotation_deg = max_rotation_deg
        self.min_stage_fov_fraction = min_stage_fov_fraction
        self.prepare = prepare
        self.gripper_projection = gripper_projection

    def __call__(self, scene, current):
        if self.max_aim_shift_mm == 0 and self.max_rotation_deg == 0:
            # 현장 교시 후보만 사용하는 경우 새 물리 조준/회전을 만들지 않는다.
            # 후보 선택 순위는 매 관측마다 scene을 사용해 계속 갱신한다.
            return tuple(self.prepare(seed,current) for seed in self.seeds)
        grid = scene.stage.grid
        weights = np.array([1. if scene.cells[i] == "unknown" else .02 for i in range(len(grid))])
        for track in scene.tracks.values():
            for cell in track.samples[-1][1].stage_cells if track.samples else ():
                weights[cell] += 3. if track.representative is None or track.face_conflict else .5
        for pair, state in scene.relations.items():
            if state == "uncertain":
                for key in pair:
                    if key in scene.tracks:
                        for cell in scene.tracks[key].samples[-1][1].stage_cells:
                            weights[cell] += 2.
        # 기준점은 teaching의 지정 중심 그대로. 영역 중심/물품 중심으로 덮어쓰지 않는다.
        reference = scene.stage.observation_center
        offset = np.average(grid, axis=0, weights=weights)-reference
        length = np.linalg.norm(offset)
        if length > self.max_aim_shift_mm:
            offset *= self.max_aim_shift_mm/length
        requested_aim = reference+offset
        interests = [t.samples[-1][1].points[::max(1,len(t.samples[-1][1].points)//128)]
                     for t in scene.tracks.values() if t.samples]
        result = []
        for seed in self.seeds:
            model = self.gripper_projection
            mask = model.mask(seed.intrinsics) if model is not None else seed.gripper_mask
            mask_source = (model.source if model.verified else "") if model is not None else seed.gripper_source
            # 카메라 위치는 유지하고 관심 물품의 영상 위치를 바꿔 고정 그리퍼 뒤를 피한다.
            aims = [requested_aim]
            if mask is not None:
                span = self.max_aim_shift_mm
                aims += [requested_aim+scene.stage.basis[:,:2]@np.array([x,y])*span
                         for x,y in ((-1,0),(1,0),(0,-1),(0,1),(-.5,-.5),(-.5,.5),(.5,-.5),(.5,.5))]
            options=[]
            for requested in aims:
                offset=requested-reference
                norm=np.linalg.norm(offset)
                if norm > self.max_aim_shift_mm:
                    offset=offset*self.max_aim_shift_mm/norm
                requested=reference+offset
                local=scene.stage.local(requested)
                lengths=[np.linalg.norm(scene.stage.corners[i]-scene.stage.corners[0]) for i in (1,3)]
                local[:2]=np.clip(local[:2],0.,lengths);local[2]=0.
                requested=local@scene.stage.basis.T+scene.stage.corners[0]
                pose=rigid(seed.camera_pose).copy()
                z=requested-pose[:3,3]
                if np.linalg.norm(z)<1.:
                    continue
                z/=np.linalg.norm(z)
                x=pose[:3,0]-z*float(pose[:3,0]@z)
                if np.linalg.norm(x)<1e-6:
                    continue
                x/=np.linalg.norm(x)
                wanted=np.column_stack((x,np.cross(z,x),z))
                delta=Rotation.from_matrix(pose[:3,:3].T@wanted).as_rotvec()
                angle=np.linalg.norm(delta)
                if angle>math.radians(self.max_rotation_deg):
                    delta*=math.radians(self.max_rotation_deg)/angle
                pose[:3,:3]=pose[:3,:3]@Rotation.from_rotvec(delta).as_matrix()
                uv,_,visible=project(grid,pose,seed.intrinsics)
                if visible.mean()<self.min_stage_fov_fraction:
                    continue
                if mask is None:
                    score=(0.,0.,0.)
                else:
                    object_fraction,stage_fraction=occlusion_fractions(pose,seed.intrinsics,mask,grid,interests)
                    clear=visible.copy()
                    clear[visible]&=~mask[uv[visible,1],uv[visible,0]]
                    score=(object_fraction,stage_fraction,-float(weights[clear].sum()))
                options.append((score,pose))
            if not options:
                result.append(replace(seed,gripper_mask=mask,gripper_source=mask_source))
                continue
            _,pose=min(options,key=lambda option:option[0])
            # 제한된 회전의 실제 광축과 상판 교점. 요청점에 정확히 조준했다고 꾸미지 않는다.
            normal = scene.stage.basis[:,2]
            divisor = float(pose[:3,2]@normal)
            distance = float((scene.stage.corners[0]-pose[:3,3])@normal)/divisor if abs(divisor)>1e-8 else -1.
            if distance <= 0:
                result.append(seed)
                continue
            aim = pose[:3,3]+distance*pose[:3,2]
            changed = not np.allclose(pose,seed.camera_pose,atol=1e-8)
            candidate = replace(seed,camera_pose=pose,aim_point_base_mm=tuple(aim),
                                gripper_mask=mask,gripper_source=mask_source,
                                target_joints=None if changed else seed.target_joints,
                                via_joints=() if changed else seed.via_joints,
                                source=seed.source+"; scene-adaptive aim within explicit limits"
                                    +(f"; predicted gripper:{model.source}; verified={model.verified}" if model is not None else ""))
            prepared = self.prepare(candidate,current)
            if prepared.candidate_id != seed.candidate_id or not np.allclose(prepared.camera_pose,pose):
                raise ValueError("IK 준비 콜백이 후보 ID/카메라 목표를 바꿨습니다.")
            result.append(prepared)
        return tuple(result)
