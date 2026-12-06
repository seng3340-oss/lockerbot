"""기본은 spec·파일만 읽는 무장비 점검. 명시 live 조회도 이동/그리퍼 명령·DB 접속 없음."""
import argparse
import ast
import importlib.machinery
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import lab_entry as lab

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PYTHON = ROOT.parent / "lockerbot_checkout/runtime/app/.venv/bin/python"
DEFAULT_DSR = Path("/home/rokey/ws_cobot_pjt/ws_dsr")
DEFAULT_RUNTIME = "lab_stage_observation.runtime:build"


def default_config():
    configured = os.environ.get("LOCKERBOT_STAGE_CONFIG")
    if configured:
        return Path(configured).expanduser()
    local = ROOT / "config/local/stage-observation.json"
    return local if local.is_file() else ROOT / "config/lab/stage-observation.json"


def default_test_config():
    configured = os.environ.get("LOCKERBOT_STAGE_TEST_CONFIG") or os.environ.get("LOCKERBOT_STAGE_CONFIG")
    if configured:
        return Path(configured).expanduser()
    local = ROOT / "config/local/stage-observation-test.json"
    bundled = ROOT / "config/lab/stage-observation-test.json"
    return local if local.is_file() else bundled if bundled.is_file() else default_config()


class _ExplicitPath(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        setattr(namespace, self.dest, values)
        setattr(namespace, "_" + self.dest + "_explicit", True)


class _ExplicitModelLayout(argparse.BooleanOptionalAction):
    def __call__(self, parser, namespace, values, option_string=None):
        super().__call__(parser, namespace, values, option_string)
        namespace._model_layout_explicit = True


def resolve_module_profile(args):
    """등록 profile의 실제 teaching/model 선택만 재사용한다. 파일/좌표를 생성하지 않는다."""
    if not getattr(args, "module_only", False):
        return args
    explicit_config = getattr(args, "_config_explicit", getattr(args, "config", None) is not None)
    if not explicit_config:
        args.config = default_test_config()
    path = Path(args.config).expanduser()
    if not path.is_file():
        return args  # collect의 기존 파일 검사가 누락을 보고한다.
    try:
        value = json.loads(path.read_text())
    except (ValueError, OSError):
        return args  # collect의 JSON 검사가 원래 오류를 표시한다.
    if not isinstance(value, dict):
        return args
    profile = value.get("module_test", {})
    if not isinstance(profile, dict):
        raise ValueError("module_test는 teaching_file/model_layout 설정 object여야 합니다.")
    explicit_teaching = getattr(args, "_teaching_explicit", getattr(args, "teaching", None) is not None)
    if not explicit_teaching and "teaching_file" in profile:
        supplied = profile["teaching_file"]
        if not isinstance(supplied, str) or not supplied.strip() or "\0" in supplied:
            raise ValueError("module_test.teaching_file에 실제 teaching 파일 경로가 필요합니다.")
        teaching = Path(supplied).expanduser()
        args.teaching = teaching if teaching.is_absolute() else path.parent / teaching
    explicit_model = getattr(args, "_model_layout_explicit", getattr(args, "model_layout", None) is not None)
    if not explicit_model:
        selected_model = False if explicit_teaching else profile.get("model_layout",not bool(profile.get("teaching_file")))
        if type(selected_model) is not bool:
            raise ValueError("module_test.model_layout은 true/false여야 합니다.")
        args.model_layout = selected_model
    if getattr(args, "teaching", None) is None:
        args.teaching = lab.LAB_CONFIG / "lab-teaching.json"
    if getattr(args, "model_layout", None) is None:
        args.model_layout = True
    args.module_profile_source = str(path)
    return args


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--module-only", action="store_true", help="얼굴·배지·근태·마이크 없는 별도 관측 모듈 시험")
    p.add_argument("--observation-only", action="store_true", help="module-only 중 수납·서랍 바닥 검사는 제외")
    p.add_argument("--check", action="store_true", help="파일·의존성만 점검(기본); 실제 연결은 확인하지 않음")
    p.add_argument("--json", action="store_true", help="기계 판독 가능한 보고서")
    p.add_argument("--import-check", action="store_true", help="별도 장비 금지 자식에서 실제 import/서비스 type-support ABI만 검사")
    p.add_argument("--live-check", action="store_true", help="명시적 연결 조회: ROS 읽기 RPC/서비스 및 RS 장치목록만; 이동·그리퍼 명령·DB 없음")
    p.add_argument("--connect-timeout", type=float, default=3.)
    p.add_argument("--hardware-only", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--controller-only", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--python", type=Path, default=Path(os.environ.get("LOCKERBOT_LAB_PYTHON", DEFAULT_PYTHON)))
    p.add_argument("--dsr-ws", type=Path, default=Path(os.environ.get("LOCKERBOT_DSR_WS", DEFAULT_DSR)))
    p.add_argument("--domain-id", type=int, default=int(os.environ.get("LOCKERBOT_LAB_DOMAIN_ID", "30")))
    p.add_argument("--config", type=Path, default=default_config(), action=_ExplicitPath)
    p.add_argument("--runtime", default=DEFAULT_RUNTIME)
    p.add_argument("--robot-host", default=os.environ.get("LOCKERBOT_ROBOT_HOST", ""))
    p.add_argument("--driver-mode", choices=("auto", "reuse", "start"), default="reuse")
    p.add_argument("--driver-wait", type=int, default=150)
    p.add_argument("--teaching", type=Path, default=lab.LAB_CONFIG / "lab-teaching.json", action=_ExplicitPath)
    p.add_argument("--poses", type=Path, default=lab.PERCEPTION_CONFIG / "handover_poses_v5.json")
    p.add_argument("--calibration", type=Path, default=lab.PERCEPTION_CONFIG / "handover_hand_eye.json")
    p.add_argument("--space-file", type=Path, default=lab.SPACE_FILE)
    p.add_argument("--card-holder-file", type=Path, default=ROOT / "return_selection_dev/config/card_holder_poses.yaml")
    p.add_argument("--card-weights", type=Path, default=lab.CARD_WEIGHTS)
    p.add_argument("--item-weights", type=Path, default=lab.ITEM_WEIGHTS)
    p.add_argument("--face-models", type=Path, default=lab.FACE_MODELS)
    p.add_argument("--prefix", default="/dsr01/dsr_controller2")
    p.add_argument("--model-layout", action=_ExplicitModelLayout, default=True)
    p.set_defaults(_config_explicit=False, _teaching_explicit=False, _model_layout_explicit=False)
    return p


def _finite_vector(value, size):
    return (isinstance(value, (list, tuple)) and len(value) == size and all(
        type(x) in (int, float) and math.isfinite(x) for x in value))


def _rigid_metadata(matrix):
    if not (isinstance(matrix, list) and len(matrix) == 4 and all(_finite_vector(row, 4) for row in matrix)):
        return False
    if any(abs(a-b) > 1e-6 for a,b in zip(matrix[3], [0,0,0,1])):
        return False
    rotation = [row[:3] for row in matrix[:3]]
    if any(abs(sum(a*b for a,b in zip(rotation[i],rotation[j])) - (1 if i == j else 0)) > .01
           for i in range(3) for j in range(3)):
        return False
    a,b,c = rotation
    determinant = a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
    return abs(determinant-1.) <= .01


def _certificate_metadata(evidence):
    if not isinstance(evidence, dict):
        return False
    try:
        return (evidence["verified"] is True and isinstance(evidence["source"], str) and bool(evidence["source"].strip())
            and evidence["tcp_name"] == "grip" and evidence["controller_path"] == "HandoverRobot.move_camera_view/MoveJ"
            and isinstance(evidence["candidate_id"], str) and bool(evidence["candidate_id"])
            and all(_finite_vector(evidence[k], 6) for k in ("start_joints_deg", "target_joints_deg"))
            and all(isinstance(evidence[k], list) and all(_finite_vector(v, 6) for v in evidence[k])
                    for k in ("via_joints_deg", "exit_joints_deg")) and bool(evidence["exit_joints_deg"])
            and all(_rigid_metadata(evidence[k]) for k in ("calibration_mm", "flange_tcp_mm"))
            and type(evidence["opening_mm"]) in (int, float) and math.isfinite(evidence["opening_mm"]) and evidence["opening_mm"] >= 0
            and all(evidence["checks"][k]["verified"] is True and isinstance(evidence["checks"][k]["source"], str)
                    and bool(evidence["checks"][k]["source"].strip()) for k in ("swept_path", "exit_path", "tool_clearance")))
    except (KeyError, TypeError, ValueError):
        return False


def _runtime_source(reference):
    """부모 package를 import하지 않고 source만 찾는다. runtime factory는 실행하지 않는다."""
    module, colon, builder = reference.partition(":")
    if not colon or not builder.isidentifier() or not all(v.isidentifier() for v in module.split(".")):
        raise ValueError("runtime は MODULE:FACTORY 형식이 필요합니다.")
    parts = module.split(".")
    spec = None
    paths = [str(ROOT / "scripts"), *sys.path]
    for index, part in enumerate(parts):
        fullname = ".".join(parts[:index + 1])
        spec = importlib.machinery.PathFinder.find_spec(fullname, paths)
        if spec is None:
            raise ValueError(f"runtime 소스 없음: {fullname}")
        paths = spec.submodule_search_locations or []
    if spec.origin is None or not Path(spec.origin).is_file():
        raise ValueError("runtime의 확인 가능한 source 파일이 필요합니다.")
    tree = ast.parse(Path(spec.origin).read_text())
    if not any(isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and n.name == builder for n in tree.body):
        raise ValueError(f"runtime 소스에 최상위 factory {builder}가 없습니다.")
    return str(Path(spec.origin).resolve())


def collect(args, *, find_spec=importlib.util.find_spec):
    module_only = getattr(args, "module_only", False)
    observation_only = getattr(args, "observation_only", False)
    if observation_only and not module_only:
        raise ValueError("--observation-only는 --module-only와 함께 사용합니다.")
    resolve_module_profile(args)
    checks = []
    def add(name, state, detail, **extra):
        checks.append(dict(name=name, state=state, detail=detail, **extra))
    def file(name, path, *, directory=False):
        path = Path(path).expanduser()
        good = path.is_dir() if directory else path.is_file()
        add(name, "ok" if good else "blocked", str(path), readable=os.access(path, os.R_OK))
        return path if good else None
    def json_file(name, path):
        present = file(name, path)
        if present:
            try:
                value = json.loads(present.read_text())
                if not isinstance(value, dict):
                    raise ValueError("최상위 JSON object가 필요합니다.")
                return value
            except (ValueError, OSError) as error:
                add(name + ".json", "blocked", str(error))
        return None

    python = Path(args.python).expanduser()
    add("python", "ok" if python.is_file() and os.access(python, os.X_OK) else "blocked", str(python),
        running_interpreter=sys.executable, version=sys.version.split()[0], kernel=os.uname().release,
        execution_note="현재 점검 프로세스만 실행됨. 이 검사는 noexec/ABI 전체 호환을 증명하지 않음")
    add("domain", "ok" if 0 <= args.domain_id <= 232 else "blocked", str(args.domain_id),
        scope="실행 자식 프로세스만; 전역 환경 변경 없음")
    file("existing_launcher", ROOT / "scripts/run_lockerbot_lab.sh")
    file("existing_driver_launcher", ROOT / "scripts/start_lockerbot_lab_driver.sh")
    add("driver_policy", "unchecked", f"{args.driver_mode}; robot={args.robot_host or '미설정(새 기동에 명시 필요)'}; timeout={args.driver_wait}s; 실제 실행에서만 재사용/필요시 기동. 현재 Docker/로봇 접속 없음")
    file("ros_jazzy_setup", Path("/opt/ros/jazzy/setup.bash"))
    file("dsr_local_setup", args.dsr_ws / "install/local_setup.bash")
    from lab_stage_import_check import required_modules
    for name in required_modules(module_only=module_only):
        try:
            spec = find_spec(name)
            add("dependency." + name, "ok" if spec else "blocked", "spec 존재(모듈·모델 미초기화)" if spec else "선택한 Python에서 package spec 없음")
        except (ImportError, ValueError) as error:
            add("dependency." + name, "blocked", str(error))
    # ROS 패키지는 기존 실행기가 source한 뒤 import한다. 여기서는 source/노드 생성을 하지 않는다.
    for name in ("rclpy", "dsr_msgs2", "onrobot_rg_msgs"):
        try:
            spec = find_spec(name)
        except (ImportError, ValueError):
            spec = None
        add("ros_dependency." + name, "ok" if spec else "source_pending",
            "현재 spec 확인" if spec else "기존 ROS/DSR setup source 뒤 확인 필요; 지금은 미검증")
    try:
        add("runtime_source", "ok", _runtime_source(args.runtime), factory_invoked=False)
    except (ValueError, OSError, SyntaxError) as error:
        add("runtime_source", "blocked", str(error), factory_invoked=False)
    config = json_file("stage_config", args.config)
    if config is not None:
        from lab_stage_observation.entry import resolve_existing_settings
        config = resolve_existing_settings(config)
        specs = config.get("candidates", ())
        policy = config.get("policy", {})
        count = policy.get("candidate_count", 8)
        generation = config.get("candidate_generation", {})
        mode = generation.get("mode", "explicit") if isinstance(generation, dict) else None
        if mode == "from_baseline_rgbd":
            count_valid = type(count) is int and count > 0
            template_valid = specs is None or (isinstance(specs, (list, tuple)) and all(isinstance(s, dict) for s in specs))
            add("candidate_settings", "runtime_pending" if count_valid and template_valid else "blocked",
                "초기 실제 RGB-D의 시야·깊이·보정·가림으로 후보를 생성; 지금 각도/거리/안전 경로를 확정하지 않음" if count_valid and template_valid else
                "자동 생성 candidate_count는 양의 정수, 선택적 후보 template는 목록이어야 함")
            limits = config.get("adaptive", {})
            valid = isinstance(limits, dict) and all(limits.get(k) is None or
                (type(limits[k]) in (int, float) and math.isfinite(limits[k]) and limits[k] >= 0)
                for k in ("max_aim_shift_mm", "max_rotation_deg"))
            add("adaptive_settings", "runtime_pending" if valid else "blocked",
                "초기 실측 영역으로 조준/변경 범위를 도출; 추가 수동 기울기·반경 설정은 요구하지 않음" if valid else
                "자동 관측 한계의 선택적 값은 null 또는 유한한 음수 아닌 값이어야 함")
        else:
            if mode != "explicit":
                add("candidate_generation", "blocked", "candidate_generation.mode은 explicit/from_baseline_rgbd여야 함")
            valid = isinstance(specs, (list, tuple)) and len(specs) == count and all(isinstance(s, dict) and _finite_vector(s.get("rotation_base_xyz_deg"), 3)
                and _finite_vector(s.get("translation_base_mm"), 3) for s in specs)
            add("candidate_settings", "ok" if valid else "blocked",
                "명시 후보 설정 존재; 실물 경로 승인은 별도" if valid else "후보 이동/회전 설정 미확정(null 등); 가짜 값으로 대체하지 않음")
            limits = config.get("adaptive", {})
            valid = all(type(limits.get(k)) in (int, float) and math.isfinite(limits[k]) and limits[k] >= 0
                        for k in ("max_aim_shift_mm", "max_rotation_deg"))
            add("adaptive_settings", "ok" if valid else "blocked", "명시 한계 존재" if valid else "적응형 관측 한계 미설정")
        grip = config.get("gripper_occlusion", {})
        runtime = config.get("runtime", {})
        native = runtime.get("validation_mode") == "native"
        good = type(grip.get("opening_mm")) in (int, float) and math.isclose(grip["opening_mm"], lab.RG2_IDLE_OPENING / 10.)
        good = good and (native or grip.get("mounting_verified") is True)
        add("gripper_occlusion", "ok" if good else "blocked",
            "원본 개방 폭 재사용; 미검증 형상 예측은 순위 참고용" if native and good else
            "설정 선언 확인; 실물 검증 미실행" if good else "실제 개방 폭/장착 설정 필요")
        if native:
            add("runtime_joint_limits", "ok", "원본 camera_target_joints/MoveJ의 관절·시작·FK·도착 검사 재사용; 추가 구간 한계 없음")
            add("route_geometry_evidence", "unchecked", "원본 이동 경로 사용; 별도 swept/exit/tool 형상 검증을 수행했다고 표시하지 않음")
        else:
            changes = runtime.get("max_segment_joint_change_deg")
            good = _finite_vector(changes, 6) and all(v > 0 for v in changes)
            add("runtime_joint_limits", "ok" if good else "blocked", "명시 구간별 관절 변화 한계 존재" if good else "runtime.max_segment_joint_change_deg 실물 한계 6개 필요")
            certs = runtime.get("route_certificates", [])
            add("route_geometry_evidence", "ok" if isinstance(certs, list) and certs and all(_certificate_metadata(c) for c in certs) else "blocked",
                "경로 증거 기록 존재; 현재 IK/경로와의 대응은 실행 중 재검증" if certs else "중간 경로/탈출/장착물 경로 증거 미설정")
        try:
            reference = config.get("surface_reference")
            if reference is not None:
                from lab_stage_observation.geometry import validate_surface_reference
                validate_surface_reference(reference)
            add("surface_reference", "ok" if reference is not None else "unchecked",
                "명시 상판 평면 입력 형식 확인; 운영 경계/관측 중심은 유지" if reference is not None else
                "기존 teaching 평면 재사용; 실제 상판 정합은 현장 확인, +10mm 자동 적용 없음")
        except (TypeError,ValueError) as error:
            add("surface_reference", "blocked", str(error))
        try:
            from lab_stage_observation.eventlog import build_event_writer_factory
            writer = build_event_writer_factory(config)
            add("event_logging", "ok", "이벤트 통계만 저장; 지금 파일 생성/장비 연결 없음" if writer is not None else
                "이벤트 파일 저장 비활성; 메모리 통계만 유지")
        except (TypeError,ValueError) as error:
            add("event_logging", "blocked",str(error))
        mode = runtime.get("frame_metadata_mode", "sdk_exposure_pose_bracket")
        add("frame_sync_mode", "ok" if mode in ("sdk_exposure_pose_bracket", "native_stationary") else "blocked",
            "원본 scan_items의 촬영 전후 실제 flange 정지 판정 재사용; SDK 옵션/warmup 추가 없음" if mode == "native_stationary" else
            "SDK 노출 시각/실제 자세 bracket은 연결 후 실제 프레임에서 검증; 현재 미확인")
    if module_only and args.model_layout:
        # 기존 load_teaching는 저장 파일이 없어도 {}를 반환하고 model_teaching에서 실제 FK를 사용한다.
        if Path(args.teaching).is_file():
            json_file("teaching", args.teaching)
        else:
            add("teaching", "source_pending", "기존 model_teaching 생성 경로 사용; 저장 파일 없음은 허용, 가짜 좌표 생성 없음")
        add("teaching_poses", "source_pending", "tray_scan·작업 영역은 기존 model_teaching/실제 robot으로 생성; 서랍 view 교시는 여기서 요구하지 않음")
    else:
        teaching = json_file("teaching", args.teaching)
        if teaching is not None:
            required = ("drawer_view_1", "drawer_view_2") if args.model_layout else lab.TRAY_POINTS
            good = all(_finite_vector(teaching.get(n, {}).get("tcp"), 6) for n in required)
            add("teaching_poses", "ok" if good else "blocked", "기존 교시 사용; 모델 tray_scan은 원래 실행 경로에서 실제 robot으로 생성" if args.model_layout else "저장된 tray 교시 사용")
            if module_only:
                good = _finite_vector(teaching.get("tray_scan", {}).get("joints"), 6)
                add("tray_scan_joints", "ok" if good else "blocked", "저장된 기준 관측 관절 6개 확인")
    poses = json_file("poses", args.poses)
    if poses is not None:
        add("view_names", "ok" if all(_finite_vector(poses.get(n), 6) for n in ("waiting", "greeting", "card_view")) else "blocked", "기존 v5 자세 6개 유한값 확인")
    calibration = json_file("calibration", args.calibration)
    if calibration is not None:
        matrix = calibration.get("T_flange_camera_mm")
        good = _rigid_metadata(matrix)
        add("calibration_matrix", "ok" if good else "blocked", "기존 flange→camera 4×4 mm 자료(변경 없음); 실제 정합 검증 별도")
    if not (module_only and observation_only):
        floors = json_file("drawer_space", args.space_file)
        if floors is not None:
            add("drawer_floors", "ok" if set(floors.get("floors", {})) >= {"1", "2"} else "blocked", "두 층 교시·work_areas 최신 파일 유지; 경계 임의 생성 없음")
    else:
        add("drawer_space", "excluded", "관측 전용 모듈 시험은 서랍 열기/수납/바닥 자료를 사용하지 않음")
    if not module_only:
        for name in ("card_holder_file", "card_weights", "item_weights"):
            file(name, getattr(args, name))
        face = lab.face_settings(SimpleNamespace(face_models=args.face_models, test_unknown_face=False))
        if not Path(face["db"]).is_file() and args.face_models == lab.FACE_MODELS:
            from lab_stage_assets import inspect_assets
            assets = inspect_assets()
            if assets["state"] == "verified_cache":
                face = lab.face_settings(SimpleNamespace(face_models=Path(assets["face_models"]), test_unknown_face=False))
                add("face_asset_cache", "ok", "검증된 원본 바이트 재포장 캐시 재사용; 새 등록/정책 변경 없음")
                file("face_db", face["db"])
            elif assets["state"] == "recoverable":
                add("face_db", "recoverable", "원본 등록 NPY 자료 있음; --prepare-assets로 형식 복원 가능(이번 점검은 쓰기 없음)")
            else:
                file("face_db", face["db"])
        else:
            file("face_db", face["db"])
        if face["backend"] == "insightface":
            # 원본 InsightFaceBackend는 ~/.insightface cache를 사용한다. 자동 다운로드는 하지 않는다.
            cache = file("face_model_cache", Path.home() / ".insightface/models/buffalo_l", directory=True)
            if cache:
                add("face_model_files", "ok" if list(cache.glob("*.onnx")) else "blocked", "기존 InsightFace ONNX cache 파일 확인(모델 로드 없음)")
        else:
            file("face_models", args.face_models, directory=True)
    else:
        file("item_weights", args.item_weights)
        add("entry_identity_assets", "excluded", "얼굴·배지·카드 꽂이·얼굴 캐시·마이크·근태 의존성 제외; item YOLO만 사용")
    file("model_layout_source", ROOT / "scripts/lab_model_layout.py")
    add("controller", "connection_wait", args.prefix + "/system/get_robot_state; --check에서는 service/네트워크 접속 없음")
    add("gripper_service", "connection_wait", "/onrobot/sendCommand; 명령 전송 없음, --execute에서 기존 소유자 확인 필요")
    add("camera", "connection_wait", "RealSense D435i; USB/pipeline/노출 동기화 미확인")
    add("database", "excluded" if module_only else "unchecked",
        "모듈 단독 시험은 근태/운영 DB를 사용하지 않음" if module_only else "운영 DB 열기/쓰기 없음. 실제 실행 시 기존 출근/복귀 소유자가 담당")
    blocked = [c["name"] for c in checks if c["state"] == "blocked"]
    recoverable = [c["name"] for c in checks if c["state"] == "recoverable"]
    pending = [c["name"] for c in checks if c["state"] == "runtime_pending"]
    status = "blocked" if blocked else "asset_preparation_required" if recoverable else "runtime_pending" if pending else "static_ready_connection_unchecked"
    return {"schema": "lockerbot-stage-preflight-v1", "status": status, "preparation_required": recoverable, "runtime_pending": pending,
        "execution_scope": "module_observation_only" if observation_only else "module_observation_storage" if module_only else "full_entry",
        "selected_config": str(args.config), "selected_teaching": str(args.teaching), "selected_model_layout": args.model_layout,
        "blocked": blocked, "checks": checks, "hardware_or_db_opened": False, "drivers_started": False,
        "physical_motion_validated": False, "ros_sourced": False, "settings_written": False,
        "connection_note": "현재 연결 대기는 정상적인 미검증 상태이며 장비 준비 완료를 의미하지 않습니다."}


def live_report(args, *, modules=None):
    """명시 --live-check/미래 --execute 경계만 호출한다. 장비 명령·DB·pipeline 생성 없음."""
    if not math.isfinite(args.connect_timeout) or not 0 < args.connect_timeout <= 30:
        raise ValueError("연결 조회 제한은 0초 초과 30초 이하여야 합니다.")
    checks = []
    def add(name, good, detail, **extra):
        checks.append({"name": name, "state": "ok" if good else "connection_wait", "detail": detail, **extra})
    node, owned = None, False
    rclpy = None
    try:
        if modules is None:
            import rclpy
            from dsr_msgs2.srv import GetRobotState, GetCurrentTcp
            from onrobot_rg_msgs.srv import SetCommand
        else:
            rclpy, GetRobotState, GetCurrentTcp, SetCommand = modules[:4]
        if not rclpy.ok():
            rclpy.init(args=None)
            owned = True
        node = rclpy.create_node("lockerbot_stage_readiness")
        deadline = time.monotonic() + args.connect_timeout
        for name, kind, address in (("controller_state", GetRobotState, args.prefix.rstrip("/")+"/system/get_robot_state"),
                                    ("active_tcp", GetCurrentTcp, args.prefix.rstrip("/")+"/tcp/get_current_tcp"),
                                    ("gripper_service", SetCommand, "/onrobot/sendCommand")):
            client = node.create_client(kind, address)
            if not client.wait_for_service(timeout_sec=max(0., deadline-time.monotonic())):
                add(name, False, address + " 응답 대기 중")
                continue
            if name == "gripper_service":
                add(name, True, "서비스 발견만 확인; 그리퍼 명령/Modbus 응답 시험은 보내지 않음")
                continue
            future = client.call_async(kind.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=max(0., deadline-time.monotonic()))
            if not future.done():
                future.cancel()
                add(name, False, address + " 읽기 응답 시간 상한")
                continue
            response = future.result()
            if response is None or not getattr(response, "success", False):
                add(name, False, address + " 읽기 응답 실패")
            elif name == "controller_state":
                state = response.robot_state
                add(name, state == 1, f"로봇 상태={state}; 대기 상태1만 허용, 자동 해제/이동 없음")
            elif getattr(args, "module_only", False):
                current_tcp = getattr(response, "info", None)
                valid = isinstance(current_tcp, str)
                pending = valid and current_tcp != "grip"
                add(name, valid, f"활성 TCP={current_tcp}; 읽기만 확인. 원본 open_robot의 select_grip_tcp가 준비 이동 전에 grip 선택·검증",
                    current_tcp=current_tcp, native_selection_pending=pending)
            else:
                add(name, response.info == "grip", f"활성 TCP={response.info}; 자동 TCP 전환 없음")
    except Exception as error:
        add("ros_connection", False, type(error).__name__ + ": " + str(error))
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception as error:
                add("ros_cleanup", False, type(error).__name__ + ": " + str(error))
        if owned:
            try:
                rclpy.shutdown()
            except Exception as error:
                add("ros_cleanup", False, type(error).__name__ + ": " + str(error))
    if not args.controller_only:
        try:
            if modules is None:
                import pyrealsense2 as rs
            else:
                rs = modules[4]
            context = rs.context()
            names = [device.get_info(rs.camera_info.name) for device in context.query_devices()]
            add("camera_inventory", any("d435i" in name.lower() for name in names),
                "RealSense 장치=" + repr(names) + "; 영상/pipeline/노출 동기화는 시작하지 않음")
        except Exception as error:
            add("camera_inventory", False, type(error).__name__ + ": " + str(error))
    return {"ready": bool(checks) and all(c["state"] == "ok" for c in checks), "checks": checks,
            "motion_command_sent": False, "gripper_command_sent": False, "camera_pipeline_opened": False,
            "database_opened": False, "frame_sync_verified": False}


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if args.observation_only and not args.module_only:
        p.error("--observation-only는 --module-only와 함께 사용합니다.")
    if args.import_check:
        if args.live_check or args.hardware_only or args.controller_only:
            p.error("import-check는 live-check와 별개인 무장비 점검입니다.")
        from lab_stage_import_check import run_check
        report = run_check(module_only=args.module_only, observation_only=args.observation_only)
        if args.json:
            print(json.dumps(report, ensure_ascii=False, indent=2))
        else:
            print("무장비 import/ABI 검사: " + ("ok" if report["ready"] else "blocked"))
            for item in report["checks"]:
                print(f'[{item["state"]}] {item["module"]}: {item.get("error", item.get("version", "service types checked"))}')
            if report.get("error"):
                print(report["error"])
        return 0 if report["ready"] else 2
    if (args.hardware_only or args.controller_only) and not args.live_check:
        p.error("hardware/controller-only는 명시 --live-check에서만 사용합니다.")
    report = ({"schema": "lockerbot-stage-preflight-v1", "blocked": [], "checks": [],
               "status": "connection_unchecked", "connection_note": "명시적 읽기 전용 연결 점검"}
              if args.hardware_only else collect(args))
    if args.live_check:
        report.pop("hardware_or_db_opened", None)
        report["hardware_query_requested"] = True
        report["database_opened"] = False
        report["camera_pipeline_opened"] = False
        report["live"] = live_report(args)
        report["status"] = ("live_checks_passed_motion_unverified" if report["live"]["ready"]
                            else "connection_wait")
        if report["blocked"]:
            report["status"] += "_static_blocked"
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print("LockerBot 무장비 점검: " + report["status"])
        for check in report["checks"]:
            print(f'[{check["state"]}] {check["name"]}: {check["detail"]}')
        if "live" in report:
            for check in report["live"]["checks"]:
                print(f'[live:{check["state"]}] {check["name"]}: {check["detail"]}')
        print(report["connection_note"])
    return 2 if report["blocked"] or report.get("preparation_required") or ("live" in report and not report["live"]["ready"]) else 0


if __name__ == "__main__":
    raise SystemExit(main())
