"""기존 teaching 로딩과 운영자 지정 후보 생성. 실물 각도/반지름 기본값 없음."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import Stage, rigid, pose_matrix, project
from .types import Candidate, Intrinsics


def load_teaching(path, *, model_layout=False, robot=None, card_view=None, calibration=None):
    # 기존 실행 경로의 함수를 그대로 사용한다. 외부 파일을 덮어쓰지 않는다.
    import lab_entry as lab
    if model_layout:
        if robot is not None:
            if card_view is None or calibration is None:
                raise ValueError("기존 model_teaching에는 card_view와 보정이 필요합니다.")
            return lab.model_teaching(robot, card_view, calibration,
                                      include_drawer_center=False, include_card_drop=False), "lab_entry.model_teaching (runtime)"
        # 장비 없는 모델 영역 계획에서는 기존 모델 함수만 사용. tray_scan을 가짜로 만들지 않음.
        from lab_model_layout import cabinet_positions, REFERENCE_UPPER_GRIP
        return cabinet_positions(REFERENCE_UPPER_GRIP), "lab_model_layout.cabinet_positions (nominal offline model)"
    return lab.load_teaching(Path(path)), f"lab_entry.load_teaching:{Path(path).resolve()}"


def baseline_from_teaching(teaching, calibration, flange_tcp, intrinsics, *, source):
    if "tray_scan" not in teaching:
        raise ValueError("teaching에 tray_scan이 없습니다. 실물값/시험값으로 조용히 대체하지 않습니다.")
    scan = teaching["tray_scan"]
    camera = pose_matrix(scan["tcp"]) @ np.linalg.inv(rigid(flange_tcp)) @ rigid(calibration)
    joints = scan.get("joints")
    return Candidate("baseline", camera, intrinsics, None if joints is None else tuple(joints), source=source)


def build_candidates(teaching, baseline, specs, policy, *, source):
    """8개 추가 후보: 지정 기준점 주변의 명시적 작은 기울기/이동 설정을 적용한다.

    회전/이동의 크기·구간은 현장 설정이다. 어느 경우도 기본 360도 경로를 생성하지 않는다.
    aim_offset_mm이 None이면 광축 방향 유지, 값이 있으면 운영 관측 중심+offset을 조준.
    """
    stage = Stage.from_teaching(teaching, source, policy.grid_mm)
    if len(specs) != policy.candidate_count:
        raise ValueError("후보 설정 수가 candidate_count와 다릅니다.")
    result = []
    for spec in specs:
        rotation = np.asarray(spec["rotation_base_xyz_deg"], float)
        translation = np.asarray(spec["translation_base_mm"], float)
        if rotation.shape != (3,) or translation.shape != (3,) or not np.isfinite([rotation, translation]).all():
            raise ValueError("현장에서 결정할 후보 회전/이동 3개 값이 필요합니다.")
        r = Rotation.from_euler("xyz", rotation, degrees=True).as_matrix()
        target = baseline.camera_pose.copy()
        target[:3, :3] = r @ target[:3, :3]
        reference = stage.observation_center
        target[:3, 3] = reference + r @ (baseline.camera_pose[:3, 3]-reference) + translation
        aim = spec.get("aim_offset_mm")
        if aim is not None:
            aim = np.asarray(aim, float)
            if aim.shape != (3,) or not np.isfinite(aim).all():
                raise ValueError("조준점 offset은 BASE mm 3개가 필요합니다.")
            direction = reference + aim - target[:3, 3]
            if np.linalg.norm(direction) < 1.:
                raise ValueError("카메라와 조준점이 같습니다.")
            z = direction / np.linalg.norm(direction)
            x = target[:3, 0] - z * float(target[:3, 0] @ z)
            if np.linalg.norm(x) < 1e-6:
                raise ValueError("조준점에서 카메라 roll을 정할 수 없습니다.")
            x /= np.linalg.norm(x)
            target[:3, :3] = np.column_stack((x, np.cross(z, x), z))
        mask = spec.get("gripper_mask")
        result.append(Candidate(spec["id"], target, baseline.intrinsics,
                                None if spec.get("target_joints") is None else tuple(spec["target_joints"]),
                                tuple(tuple(v) for v in spec.get("via_joints", ())), mask,
                                spec.get("gripper_source", ""), source,
                                None if aim is None else tuple(reference+aim)))
    return tuple(result)


def config_report(teaching, source, policy, specs, adaptive=None, gripper=None):
    stage = Stage.from_teaching(teaching, source, policy.grid_mm)
    return {"teaching_source": source, "operating_corners_mm": stage.corners.tolist(),
            "path_reference_mm": stage.observation_center.tolist(),
            "geometric_center_mm": stage.geometric_center.tolist(),
            "physical_stage_size_mm": [250, 250], "physical_boundary_confirmed": False,
            "physical_boundary_base_mm": None, "baseline_teaching_present": "tray_scan" in teaching,
            "candidate_count": policy.candidate_count, "configured_candidate_slots": len(specs),
            "candidate_motion_parameters_complete": bool(specs) and all(
                s.get("rotation_base_xyz_deg") is not None and s.get("translation_base_mm") is not None for s in specs),
            "adaptive_limits": dict(adaptive or {}),
            "adaptive_limits_configured": bool(adaptive) and adaptive.get("max_aim_shift_mm") is not None
                and adaptive.get("max_rotation_deg") is not None,
            "gripper_occlusion_config": dict(gripper or {}),
            "gripper_opening_configured": bool(gripper) and gripper.get("opening_mm") is not None,
            "baseline_in_max_visits": True, "policy": vars(policy),
            "hardware_motion_enabled": False}
