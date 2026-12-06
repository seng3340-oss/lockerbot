"""명시적 합성 장면. 모든 이동/각도/관절값은 시험용이며 현장 설정으로 사용하지 않는다."""
from dataclasses import replace
import warnings
import numpy as np
from scipy.spatial.transform import Rotation
from .config import build_candidates
from .geometry import Stage
from .types import Candidate, Detection, Frame, Intrinsics
from .recording import Replay


def synthetic_frames(candidate, stage, policy, stamp, *, item=True, missing_depth=False):
    intr = candidate.intrinsics
    rr, cc = np.indices((intr.height, intr.width))
    rays = np.stack(((cc-intr.cx)/intr.fx, (rr-intr.cy)/intr.fy, np.ones(rr.shape)), axis=-1)
    rotation, origin = candidate.camera_pose[:3, :3], candidate.camera_pose[:3, 3]
    directions = rays @ rotation.T
    normal = stage.basis[:, 2]
    denom = directions @ normal
    floor_z = ((stage.corners[0]-origin) @ normal) / denom
    floor_points = origin + directions*floor_z[..., None]
    local = stage.local(floor_points)
    cx, cy = stage.local(stage.geometric_center)[:2]
    object_plane = stage.corners[0] + normal*20.
    item_z = ((object_plane-origin) @ normal) / denom
    item_points = origin + directions*item_z[..., None]
    obj = stage.local(item_points)
    mask = (abs(obj[..., 0]-cx) < 20.) & (abs(obj[..., 1]-cy) < 38.) & item
    depth = np.where(mask, item_z, floor_z).astype(np.float32)
    if missing_depth:
        depth[:] = 0.
    detections = (Detection("instance-0", "candy_can", mask.astype(np.uint8)*255, .95),) if item else ()
    # 합성 시험은 flange=camera, hand-eye=identity. 실제 보정 변환은 별도로 시험한다.
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)  # 수직 ZYZ 표기의 비유일성
        pose = (*origin, *Rotation.from_matrix(rotation).as_euler("ZYZ", degrees=True))
    return tuple(Frame(f"frame-{i}", stamp+i*.01, (stamp+i*.01-.001, stamp+i*.01), stamp+i*.01,
                       tuple(pose), intr, depth.copy(), detections, True,
                       np.zeros(depth.shape, bool), "synthetic clear gripper only", exposure_sync_verified=True, timestamp_source="synthetic exact") for i in range(policy.frames_per_view))


def make_demo(teaching, policy, *, item=True, missing_depth=False):
    stage = Stage.from_teaching(teaching, "synthetic use of caller teaching", policy.grid_mm)
    intr = Intrinsics(160, 120, 180., 180., 80., 60.)
    base_pose = np.eye(4)
    base_pose[:3, :3] = np.diag([1., -1., -1.])
    base_pose[:3, 3] = stage.geometric_center + [0., 0., 500.]
    base = Candidate("baseline", base_pose, intr, (0.,)*6,
                     gripper_mask=np.zeros((120, 160), bool), gripper_source="synthetic", source="synthetic baseline")
    # 예제 이동 수치는 합성 시험 전용이다.
    specs = [{"id": f"candidate-{i+1}", "rotation_base_xyz_deg": [0., 0., 0.],
              "translation_base_mm": [float((i//2+1)*25*(1 if i%2 else -1)), 0., 0.],
              "aim_offset_mm": None, "target_joints": [float(i+1)]*6,
              "gripper_mask": np.zeros((120, 160), bool), "gripper_source": "synthetic"}
             for i in range(policy.candidate_count)]
    candidates = build_candidates(teaching, base, specs, policy, source="synthetic translation candidates only")
    views = {c.candidate_id: synthetic_frames(c, stage, policy, 100.+i*.4, item=item, missing_depth=missing_depth)
             for i, c in enumerate((base, *candidates))}
    return base, candidates, Replay((base, *candidates), views), np.eye(4)
