"""명시적으로 요청한 import/ABI만 별도 프로세스에서 검사한다. 모델·장비·DB·네트워크 없음."""
import argparse
import ast
import builtins
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MODULES = ("numpy", "scipy", "cv2", "torch", "ultralytics", "pyrealsense2", "yaml", "insightface", "onnxruntime")
MODULE_ONLY_MODULES = tuple(name for name in MODULES if name not in ("insightface", "onnxruntime"))
MARKER = "LOCKERBOT_STAGE_IMPORT_REPORT="


def required_modules(*, module_only=False):
    """얼굴·배지 없이 item YOLO/RealSense만 사용하는 별도 시험의 정확한 import 범위."""
    return MODULE_ONLY_MODULES if module_only else MODULES


def _guard_imports():
    import sqlite3
    import sqlite3.dbapi2
    def forbidden(*args, **kwargs):
        raise RuntimeError("IMPORT_CHECK_FORBIDDEN_DEVICE_MODEL_DATABASE_OR_NETWORK")
    sqlite3.connect = forbidden
    sqlite3.dbapi2.connect = forbidden
    original_import = builtins.__import__
    def guard_attribute(module_name, name, *, keep_type=False):
        module = sys.modules.get(module_name)
        value = vars(module).get(name) if module is not None else None
        if value is None or getattr(value, "_lockerbot_import_guard", False):
            return
        replacement = forbidden
        if keep_type and isinstance(value, type):
            try:
                replacement = type("ImportCheckBlocked" + name, (value,), {"__init__": forbidden,
                    "_lockerbot_import_guard": True})
            except TypeError:
                pass
        replacement._lockerbot_import_guard = True
        setattr(module, name, replacement)
    def apply():
        for module, names in {
            "cv2": ("VideoCapture",), "cv2.dnn": ("readNet", "readNetFromONNX", "readNetFromCaffe"),
            "pyrealsense2": ("context", "pipeline"), "rclpy": ("init", "create_node"),
            "torch": ("load",), "torch.hub": ("load", "load_state_dict_from_url"),
        }.items():
            for name in names:
                guard_attribute(module, name)
        for module, name in (("ultralytics", "YOLO"), ("ultralytics.models.yolo.model", "YOLO"),
                             ("insightface.app", "FaceAnalysis"), ("insightface.app.face_analysis", "FaceAnalysis"),
                             ("onnxruntime", "InferenceSession"), ("onnxruntime.capi.onnxruntime_inference_collection", "InferenceSession")):
            guard_attribute(module, name, keep_type=True)
    def guarded_import(name, *args, **kwargs):
        module = original_import(name, *args, **kwargs)
        apply()
        return module
    def audit(event, args):
        if event in {"socket.connect", "socket.bind", "socket.sendto", "socket.getaddrinfo", "os.system"}:
            forbidden()
        if event in {"subprocess.Popen", "os.posix_spawn"}:
            text = str(args[:2]).lower()
            if any(token in text for token in ("pip", " apt", "sudo", "conda", "curl", "wget", "docker", "git clone", " uv ")):
                forbidden()
    sys.addaudithook(audit)
    builtins.__import__ = guarded_import
    apply()
    return apply


def _services(*, module_only=False, observation_only=False):
    paths = [ROOT / "scripts/card_tracker" / name for name in
             ("track_card.py", "track_card_v2.py", "track_card_v3.py", "track_card_v4.py", "track_card_v5.py")]
    if not (module_only and observation_only):
        paths.insert(0, ROOT / "scripts/lab_entry.py")
    names = set()
    for path in paths:
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.ImportFrom) and node.module == "dsr_msgs2.srv":
                names.update(alias.name for alias in node.names)
    return sorted(names)


def child_report(modules, include_ros, *, module_only=False, observation_only=False):
    apply = _guard_imports()
    checks = []
    for name in modules:
        try:
            module = importlib.import_module(name)
            apply()
            checks.append({"module": name, "state": "ok", "version": str(getattr(module, "__version__", "not_exposed"))})
        except Exception as error:
            checks.append({"module": name, "state": "blocked", "error": type(error).__name__ + ": " + str(error)})
    if include_ros:
        for name in ("rclpy", "dsr_msgs2.srv", "onrobot_rg_msgs.srv"):
            try:
                module = importlib.import_module(name)
                apply()
                if name.endswith(".srv"):
                    from rclpy.type_support import check_for_type_support
                    required = _services(module_only=module_only, observation_only=observation_only) if name == "dsr_msgs2.srv" else ["SetCommand"]
                    for kind in required:
                        check_for_type_support(getattr(module, kind))  # CDylib ABI 읽기, Request/노드 생성 없음.
                    checks.append({"module": name, "state": "ok", "service_classes": required})
                else:
                    checks.append({"module": name, "state": "ok"})
            except Exception as error:
                checks.append({"module": name, "state": "blocked", "error": type(error).__name__ + ": " + str(error)})
    return {"ready": all(c["state"] == "ok" for c in checks), "checks": checks,
        "mode": "guarded_imports_only", "module_only": module_only, "observation_only": observation_only, "robot_initialized": False, "camera_opened": False,
        "model_created": False, "database_opened": False, "network_opened": False,
        "settings_scope": "temporary child directories only", "physical_motion_validated": False}


def run_check(*, modules=None, include_ros=True, timeout=90, module_only=False, observation_only=False):
    if observation_only and not module_only:
        raise ValueError("observation-only 검사는 module-only 선택과 함께 사용합니다.")
    modules = required_modules(module_only=module_only) if modules is None else modules
    # user HOME/venv/global settings는 바꾸지 않는다. 패키지가 쓰는 설정/캐시 위치만 이 자식의 /tmp로 격리한다.
    with tempfile.TemporaryDirectory(prefix="lockerbot-import-check-", dir="/tmp") as folder:
        env = {**os.environ, "PYTHONDONTWRITEBYTECODE": "1", "YOLO_CONFIG_DIR": folder + "/yolo",
               "MPLCONFIGDIR": folder + "/matplotlib", "XDG_CONFIG_HOME": folder + "/config",
               "XDG_CACHE_HOME": folder + "/cache", "NUMBA_CACHE_DIR": folder + "/numba",
               "TORCH_HOME": folder + "/torch", "HF_HOME": folder + "/hf",
               "HF_HUB_OFFLINE": "1", "TRANSFORMERS_OFFLINE": "1", "NO_ALBUMENTATIONS_UPDATE": "1",
               "YOLO_OFFLINE": "true", "YOLO_AUTOINSTALL": "false"}
        command = [sys.executable, "-B", str(Path(__file__).resolve()), "--child", json.dumps(list(modules))]
        if include_ros:
            command.append("--ros")
        if module_only:
            command.append("--module-only")
        if observation_only:
            command.append("--observation-only")
        try:
            process = subprocess.run(command, env=env, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            return {"ready": False, "mode": "guarded_imports_only", "checks": [], "error": "import 시간 상한", "hardware_or_db_opened": False}
        lines = [line for line in process.stdout.splitlines() if line.startswith(MARKER)]
        if not lines:
            return {"ready": False, "mode": "guarded_imports_only", "checks": [], "returncode": process.returncode,
                    "error": process.stderr[-4000:] or "자식 import 검사 비정상 종료", "hardware_or_db_opened": False}
        report = json.loads(lines[-1][len(MARKER):])
        report["returncode"] = process.returncode
        return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="장비 금지 guard를 둔 실제 import/ABI 검사")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--module-only", action="store_true", help="얼굴·배지·근태 없는 모듈 시험 import 범위")
    parser.add_argument("--observation-only", action="store_true", help="module-only 중 서랍 수납 서비스 타입도 제외")
    parser.add_argument("--child", help=argparse.SUPPRESS)
    parser.add_argument("--ros", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.observation_only and not args.module_only:
        parser.error("--observation-only는 --module-only와 함께 사용합니다.")
    if args.child is not None:
        report = child_report(json.loads(args.child), args.ros, module_only=args.module_only, observation_only=args.observation_only)
        print(MARKER + json.dumps(report, ensure_ascii=False))
        return 0 if report["ready"] else 2
    if not args.check:
        parser.print_help()
        return 0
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


if __name__ == "__main__":
    raise SystemExit(main())
