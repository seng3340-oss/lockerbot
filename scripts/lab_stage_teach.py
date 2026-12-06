"""관측 후보의 수동 교시 보관/변환. 기본·help·변환은 장비를 열지 않는다.

--capture-view만 현재 정지 자세를 읽는다. TCP 설정·이동·그리퍼·카메라·DB 명령은 없다.
각 자세로 팔을 옮기는 일은 운영자가 별도로 수행하며 이 도구가 경로를 검증하지 않는다.
"""
import argparse
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
VIEW_IDS = tuple(f"view-{i}" for i in range(1, 9))
SCHEMA = "lockerbot-stage-taught-view-v1"


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    modes = p.add_mutually_exclusive_group()
    modes.add_argument("--capture-view", choices=("baseline", *VIEW_IDS), help="명시적 controller 읽기만: 현재 정지 grip TCP/flange/관절 저장")
    modes.add_argument("--build-config", action="store_true", help="보관한 8후보를 오프라인 설정으로 변환")
    p.add_argument("--snapshot-dir", type=Path, default=ROOT / "config/local/stage-views")
    p.add_argument("--config", type=Path, default=ROOT / "config/lab/stage-observation.json")
    p.add_argument("--teaching", type=Path, default=ROOT / "config/lab/lab-teaching.json")
    p.add_argument("--model-layout", action="store_true", help="기존 모델의 운영 영역 생성 함수 재사용; 실제 경계 확정 아님")
    p.add_argument("--calibration", type=Path, default=ROOT / "ws_cobot2/src/lockerbot_perception/config/handover_hand_eye.json")
    p.add_argument("--prefix", default="/dsr01/dsr_controller2")
    p.add_argument("--output-config", type=Path, help="새 설정 파일. 기존 파일 덮어쓰기 금지")
    p.add_argument("--output-teaching", type=Path, help="새 teaching 파일. 전달받은 tray_scan 우선 보존")
    return p


def _new_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def open_readonly_robot(prefix):
    """기존 RPC 읽기 구현만 재사용하고 읽기 서비스만 생성한다."""
    tracker = str(ROOT / "scripts/card_tracker")
    if tracker not in sys.path:
        sys.path.insert(0, tracker)
    from track_card import Robot
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from dsr_msgs2.srv import (GetCurrentPosj, GetCurrentPosx, GetCurrentToolFlangePosx,
                              GetCurrentTcp, GetRobotState, Fkin)

    class ReadOnlyRobot(Robot):
        def __init__(self):
            self.rclpy = rclpy
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            self.node = rclpy.create_node("lockerbot_stage_teaching_readonly")
            self.client = {}
            try:
                for key, service, suffix in (
                    ("tcp", GetCurrentPosx, "aux_control/get_current_posx"),
                    ("flange", GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx"),
                    ("joints", GetCurrentPosj, "aux_control/get_current_posj"),
                    ("tcp_name", GetCurrentTcp, "tcp/get_current_tcp"),
                    ("state", GetRobotState, "system/get_robot_state"),
                    ("view_fk", Fkin, "motion/fkin"),
                ):
                    client = self.node.create_client(service, f"{prefix.rstrip('/')}/{suffix}")
                    if not client.wait_for_service(timeout_sec=3.):
                        raise RuntimeError(f"읽기 서비스에 연결하지 못했습니다: {client.srv_name}")
                    self.client[key] = client, service
            except BaseException:
                self.close()
                raise
    return ReadOnlyRobot()


def capture_snapshot(robot, view_id, calibration, *, calibration_source, prefix, clock=time.monotonic):
    """이미 열린 읽기 객체를 빌린다. 객체 종료와 움직임 명령은 호출하지 않는다."""
    import numpy as np
    from lab_stage_observation.geometry import pose_matrix, rigid, different
    from lab_entry_vision import STATIONARY_MM, STATIONARY_DEG
    if view_id not in ("baseline", *VIEW_IDS) or not calibration_source:
        raise ValueError("유효한 관측 ID와 보정 출처가 필요합니다.")
    calibration = rigid(calibration)
    def state():
        if robot.request("state").robot_state != 1:
            raise ValueError("정지 대기 상태에서 직접교시를 해제한 뒤 다시 읽으세요.")
        if robot.request("tcp_name").info != "grip":
            raise ValueError("현재 TCP는 grip이어야 합니다. 이 도구는 TCP 설정을 바꾸지 않습니다.")
    state()
    started = clock()
    before = robot.flange()
    tcp, solution = robot.tcp()
    joints = np.asarray(robot.request("joints").pos, float)
    after = robot.flange()
    ended = clock()
    state()
    before_m, after_m = pose_matrix(before), pose_matrix(after)
    if different(before_m, after_m, STATIONARY_MM, STATIONARY_DEG):
        raise ValueError("자세를 읽는 동안 flange가 움직였습니다. 정지 후 다시 저장하세요.")
    if joints.shape != (6,) or not np.isfinite(joints).all():
        raise ValueError("현재 관절 6개(deg)를 읽지 못했습니다.")
    tcp_m = pose_matrix(tcp)
    model_anchor = None
    if view_id == "baseline":
        from lab_entry import DRAWERS, MODEL_ANCHOR_LEVEL
        anchor = list(robot.request("view_fk", pos=DRAWERS[MODEL_ANCHOR_LEVEL][0], ref=0).conv_posx)
        pose_matrix(anchor)
        model_anchor = {"level": MODEL_ANCHOR_LEVEL, "closed_handle_tcp_base_xyz_zyz_deg": anchor,
                        "source": "native DRAWERS[MODEL_ANCHOR_LEVEL][0] controller Fkin; no motion"}
    return {"schema": SCHEMA, "view_id": view_id,
            "recorded_utc": datetime.now(timezone.utc).isoformat(),
            "read_interval_monotonic_s": [started, ended], "prefix": prefix,
            "tcp_name": "grip", "tcp_base_xyz_zyz_deg": list(tcp),
            "flange_before_base_xyz_zyz_deg": list(before),
            "flange_base_xyz_zyz_deg": list(after), "joints_deg": joints.tolist(),
            "solution_space": solution, "T_base_camera_mm": (after_m @ calibration).tolist(),
            "T_flange_tcp_mm": (np.linalg.inv(after_m) @ tcp_m).tolist(),
            "T_flange_camera_mm": calibration.tolist(), "calibration_source": calibration_source,
            "model_anchor": model_anchor,
            "source": "controller current grip/flange/joints read only; operator manually positioned",
            "camera_created": False, "motion_executed": False,
            "physical_path_verified": False, "physical_boundary_confirmed": False}


def build_from_snapshots(teaching, config, snapshots, calibration, *, source):
    """build_candidates의 회전·이동식을 역변환하며 촬영 자세를 그대로 재구성한다."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    from lab_stage_observation.config import baseline_from_teaching, build_candidates
    from lab_stage_observation.geometry import Stage, rigid, pose_matrix, different
    from lab_stage_observation.types import Policy
    from lab_entry_vision import STATIONARY_MM, STATIONARY_DEG
    policy = Policy(**config.get("policy", {}))
    if policy.candidate_count != len(VIEW_IDS):
        raise ValueError("이 교시 도구는 기준 제외 추가 8개 후보를 보관합니다.")
    calibration = rigid(calibration)
    copied_teaching, result = deepcopy(teaching), deepcopy(config)
    records = {}
    for view_id in VIEW_IDS:
        if view_id not in snapshots:
            raise ValueError(f"현재 자세 교시가 필요합니다: {view_id}")
    for key, record in snapshots.items():
        if key not in ("baseline", *VIEW_IDS) or record.get("schema") != SCHEMA or record.get("view_id") != key:
            raise ValueError(f"교시 snapshot ID/형식 불일치: {key}")
        if record.get("tcp_name") != "grip" or not record.get("source"):
            raise ValueError(f"grip TCP/출처가 확인되지 않은 교시: {key}")
        if not np.allclose(rigid(record["T_flange_camera_mm"]), calibration, atol=1e-7):
            raise ValueError(f"현재 보정과 다른 snapshot입니다: {key}")
        camera = rigid(record["T_base_camera_mm"])
        flange_tcp = rigid(record["T_flange_tcp_mm"])
        flange = pose_matrix(record["flange_base_xyz_zyz_deg"])
        if (not np.allclose(camera, flange @ calibration, atol=1e-7)
                or not np.allclose(flange_tcp, np.linalg.inv(flange) @ pose_matrix(record["tcp_base_xyz_zyz_deg"]), atol=1e-7)):
            raise ValueError(f"snapshot 내부 좌표 변환이 일치하지 않습니다: {key}")
        joints = np.asarray(record["joints_deg"], float)
        if joints.shape != (6,) or not np.isfinite(joints).all():
            raise ValueError(f"snapshot 관절 6개가 필요합니다: {key}")
        records[key] = record
    reference = records.get("baseline", records[VIEW_IDS[0]])
    flange_tcp = rigid(reference["T_flange_tcp_mm"])
    if any(different(rigid(r["T_flange_tcp_mm"]), flange_tcp, STATIONARY_MM, STATIONARY_DEG) for r in records.values()):
        raise ValueError("snapshot 간 grip TCP 보정이 다릅니다. 같은 grip 설정으로 다시 교시하세요.")
    # 기존 실제 호출부의 tray_scan을 우선한다. 없을 때만 명시적으로 읽은 baseline 사용.
    if "tray_scan" not in copied_teaching:
        if "baseline" not in records:
            raise ValueError("teaching에 tray_scan이 없습니다. baseline을 직접 읽어 저장하세요.")
        copied_teaching["tray_scan"] = {"tcp": deepcopy(reference["tcp_base_xyz_zyz_deg"]),
                                       "joints": deepcopy(reference["joints_deg"]), "source": source+":baseline"}
    # 카메라를 열지 않는 순수 외부자세 변환에는 intrinsics가 필요하지 않다.
    baseline = baseline_from_teaching(copied_teaching, calibration, flange_tcp, None, source=source)
    stage = Stage.from_teaching(copied_teaching, source, policy.grid_mm)
    specs = []
    for key in VIEW_IDS:
        record = records[key]
        target = rigid(record["T_base_camera_mm"])
        rotation = target[:3, :3] @ baseline.camera_pose[:3, :3].T
        translation = (target[:3, 3] - stage.observation_center
                       - rotation @ (baseline.camera_pose[:3, 3] - stage.observation_center))
        specs.append({"id": key, "rotation_base_xyz_deg": Rotation.from_matrix(rotation).as_euler("xyz", degrees=True).tolist(),
                      "translation_base_mm": translation.tolist(), "aim_offset_mm": None,
                      "target_joints": deepcopy(record["joints_deg"]), "via_joints": [],
                      "teaching_source": source+":"+key, "path_verified": False})
    rebuilt = build_candidates(copied_teaching, baseline, specs, policy, source=source)
    if any(not np.allclose(c.camera_pose, records[c.candidate_id]["T_base_camera_mm"], atol=1e-7) for c in rebuilt):
        raise ValueError("원본 후보 생성 함수로 교시 자세를 재구성하지 못했습니다.")
    result["candidates"] = specs
    adaptive = result.setdefault("adaptive", {})
    if adaptive.get("max_aim_shift_mm") is None or adaptive.get("max_rotation_deg") is None:
        adaptive.update(max_aim_shift_mm=0., max_rotation_deg=0.,
                        limits_status="manual_taught_views_only; adaptive aim/rotation disabled")
    result["validation_status"] = "manual_current_pose_records; motion_paths_not_field_verified"
    result["manual_teaching"] = {"source": source, "baseline_source": "caller teaching tray_scan" if "tray_scan" in teaching else "captured baseline",
                                 "views": list(VIEW_IDS), "camera_created": False,
                                 "physical_path_verified": False, "physical_boundary_confirmed": False}
    return copied_teaching, result


def main(argv=None, *, robot_factory=None):
    p = parser()
    args = p.parse_args(argv)
    if not args.capture_view and not args.build_config:
        p.print_help()
        return 0
    from lab_stage_observation.geometry import load_calibration
    calibration = load_calibration(args.calibration)
    if args.capture_view:
        output = args.snapshot_dir / (args.capture_view+".json")
        if output.exists():
            raise FileExistsError(f"기존 snapshot을 덮어쓰지 않습니다: {output}")
        robot = (robot_factory or open_readonly_robot)(args.prefix)
        try:
            record = capture_snapshot(robot, args.capture_view, calibration,
                                      calibration_source=str(args.calibration.resolve()), prefix=args.prefix)
        finally:
            robot.close()
        record["calibration_file_sha256"] = hashlib.sha256(args.calibration.read_bytes()).hexdigest()
        _new_json(output, record)
        print(f"[읽기 교시 저장 · 이동 없음] {output}")
        return 0
    if args.output_config is None or args.output_teaching is None:
        p.error("--build-config에는 --output-config와 --output-teaching 새 파일이 필요합니다.")
    if args.output_config.resolve() == args.output_teaching.resolve():
        p.error("설정과 teaching 출력 파일은 서로 달라야 합니다.")
    for path in (args.output_config, args.output_teaching):
        if path.exists():
            raise FileExistsError(f"기존 파일을 덮어쓰지 않습니다: {path}")
    snapshots = {key: json.loads((args.snapshot_dir / (key+".json")).read_text(encoding="utf-8"))
                 for key in ("baseline", *VIEW_IDS) if (args.snapshot_dir / (key+".json")).exists()}
    from lab_stage_observation.config import load_teaching
    teaching, teaching_source = load_teaching(args.teaching, model_layout=False)
    area_keys = ("tray_corner_a", "tray_corner_b", "tray_pick_axis")
    if not all(key in teaching for key in area_keys) and args.model_layout:
        if any(key in teaching for key in area_keys):
            raise ValueError("기존 teaching의 운영 영역이 일부만 있습니다. 모델 영역과 조용히 혼합하지 않습니다.")
        anchor = snapshots.get("baseline", {}).get("model_anchor")
        if anchor is not None:
            from lab_entry import MODEL_ANCHOR_LEVEL
            from lab_model_layout import cabinet_positions
            from lab_stage_observation.geometry import pose_matrix
            if anchor.get("level") != MODEL_ANCHOR_LEVEL or not anchor.get("source"):
                raise ValueError("native 모델 기준 FK의 층/출처가 올바르지 않습니다.")
            pose_matrix(anchor["closed_handle_tcp_base_xyz_zyz_deg"])
            modeled = cabinet_positions(anchor["closed_handle_tcp_base_xyz_zyz_deg"])
            teaching_source += "; lab_model_layout.cabinet_positions(captured native upper handle FK); operating model, physical boundary unconfirmed"
        else:
            modeled, model_source = load_teaching(args.teaching, model_layout=True)
            teaching_source += "; "+model_source+"; nominal model, physical boundary unconfirmed"
        teaching = {**modeled, **teaching}
    new_teaching, new_config = build_from_snapshots(teaching, json.loads(args.config.read_text(encoding="utf-8")),
                                                   snapshots, calibration, source=f"{teaching_source}; snapshots:{args.snapshot_dir.resolve()}")
    new_config["module_test"] = {"teaching_file":str(args.output_teaching.resolve()), "model_layout":False,
                                "source":"offline manual snapshot conversion; preserve caller tray_scan; no runtime model regeneration"}
    _new_json(args.output_teaching, new_teaching)
    _new_json(args.output_config, new_config)
    print(f"[오프라인 교시 변환 · 이동 없음] {args.output_config}\n[전달할 teaching] {args.output_teaching}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
