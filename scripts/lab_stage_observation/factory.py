"""기존 객체/teaching/명시적 현장 설정으로 교체용 능동 관측 Session을 만든다."""
from dataclasses import replace
import time
import warnings
import numpy as np
from scipy.spatial.transform import Rotation
from .adaptive import AdaptiveCandidates
from .config import baseline_from_teaching, build_candidates
from .geometry import tcp_for_camera
from .session import Session
from .types import Policy


def prepare_existing_ik(robot, candidate, current, calibration, flange_tcp):
    """새 후보 자세의 기존 v5 IK/FK를 읽기 전용으로 계산한다. 경로 안전 증거는 아니다."""
    if candidate.target_joints is not None:
        # 실제 교시 관절을 다른 손목 IK 해로 바꾸지 않는다. native 평가/MoveJ가 FK를 확인한다.
        from track_card_v5 import view_joint_angles
        joints = view_joint_angles(candidate.target_joints)
        return replace(candidate,target_joints=tuple(joints))
    matrix = tcp_for_camera(candidate.camera_pose,calibration,flange_tcp)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore",UserWarning)
        pose = [*matrix[:3,3],*Rotation.from_matrix(matrix[:3,:3]).as_euler("ZYZ",degrees=True)]
    _,solution = robot.tcp()
    joints = robot.camera_target_joints(pose,np.asarray(current.joints),solution)
    return replace(candidate,target_joints=tuple(joints))


def active_session_factory(config, *, backend_factory, intrinsics, flange_tcp, calibration_source,
                           teaching_source="caller teaching", prepare_candidate=None, writer_factory=None,
                           gripper_projection=None):
    """run_entry_tray_active(session_factory=...)에 전달하는 구체적인 factory.

    backend_factory(context, policy)는 이미 열린 자원을 빌리는 관측 backend를 반환한다.
    실제 이동 각도/거리와 적응형 회전 한계는 config에 명시해야 하며 누락 시 거부한다.
    실물 이동/그리퍼/서랍/DB를 이 factory가 생성하거나 실행하지 않는다.
    """
    policy = Policy(**config.get("policy",{}))
    automatic = config.get("candidate_generation",{}).get("mode") == "from_baseline_rgbd"
    limits = config.get("adaptive",{})
    if not automatic and (limits.get("max_aim_shift_mm") is None or limits.get("max_rotation_deg") is None):
        raise ValueError("adaptive.max_aim_shift_mm/max_rotation_deg의 명시적 현장 설정이 필요합니다.")
    specs = config.get("candidates",())
    if not automatic and (len(specs) != policy.candidate_count or any(s.get("rotation_base_xyz_deg") is None or
                                                  s.get("translation_base_mm") is None for s in specs)):
        raise ValueError("스테이지 기준 관측 후보의 회전/이동 설정이 필요합니다.")

    def factory(context):
        backend = backend_factory(context,policy)
        from .borrowed import BorrowedBackend
        if isinstance(backend,BorrowedBackend):
            backend.teaching=context["teaching"]
            from lab_tray_scan_contract import scan_options
            # 기준 자세로 이동하기 전에 최신 필터 API와 교시 입력을 확인한다.
            scan_options(context["teaching"],purpose="overview",opening_mm=backend.opening_mm)
        baseline = baseline_from_teaching(context["teaching"],context["calibration"],flange_tcp,intrinsics,
                                          source=teaching_source+":tray_scan")
        model = gripper_projection
        gripper_config = config.get("gripper_occlusion",{})
        if model is None and gripper_config.get("opening_mm") is not None:
            from .occlusion import GripperProjection
            model = GripperProjection.from_existing_rg2(context["calibration"],flange_tcp,
                gripper_config["opening_mm"],verified=gripper_config.get("mounting_verified",False),
                margin_px=gripper_config.get("margin_px",2))
        if model is not None:
            mask=model.mask(intrinsics)
            baseline=replace(baseline,gripper_mask=mask,gripper_source=model.source if model.verified else "")
            if isinstance(backend,BorrowedBackend):
                # 계획의 보수적 2D 마스크와 실제 프레임의 깊이별 제외를 분리한다.
                backend.gripper_projection=model
        seeds = () if automatic else build_candidates(context["teaching"],baseline,specs,policy,source=teaching_source)
        def prepare(candidate,current):
            if prepare_candidate is not None:
                return prepare_candidate(candidate,current,context)
            return prepare_existing_ik(context["robot"],candidate,current,context["calibration"],flange_tcp)
        native = config.get("runtime",{}).get("validation_mode") == "native"
        if native:
            # 후보 전체/매 갱신마다 controller IK를 반복하지 않는다. 선택 뒤에만 준비한다.
            backend.geometric_ranking = True
            backend.prepare_candidate = prepare
        else:
            current = backend.current()
            seeds = tuple(prepare(c,current) for c in seeds)
        if automatic:
            from .automatic import AutomaticCandidates
            candidates = AutomaticCandidates(baseline,policy,gripper_projection=model)
            seeds = candidates.initial_slots()
        else:
            candidates = AdaptiveCandidates(seeds,max_aim_shift_mm=limits["max_aim_shift_mm"],
                                           max_rotation_deg=limits["max_rotation_deg"],prepare=(lambda c,current:c) if native else prepare,
                                           min_stage_fov_fraction=limits.get("min_stage_fov_fraction",.5),gripper_projection=model)
        return Session(context["teaching"],seeds,baseline,context["calibration"],calibration_source,backend,
                       policy=policy,teaching_source=teaching_source,candidate_provider=candidates,
                       surface_reference=config.get("surface_reference"),
                       clock=getattr(backend,"clock",time.monotonic),
                       writer=None if writer_factory is None else writer_factory(context))
    return factory
