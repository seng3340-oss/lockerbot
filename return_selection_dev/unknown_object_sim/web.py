"""Serve the offline workcell scanner and its live TSDF viewer on loopback."""

from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import os
import signal
from pathlib import Path
from random import Random, SystemRandom
import sys
from threading import Lock, Thread

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import numpy as np
from plotly.offline import get_plotlyjs

from . import experiment, objects


SHAPES = objects.EVERYDAY_KINDS  # everyday objects; the abstract test shapes stay available from the CLI
ASSETS = Path(__file__).with_name("web_assets")
logger = logging.getLogger(__name__)


class ScanBusy(RuntimeError):
    pass


class ScanSession:
    """One generated object and at most one scan worker, shared by local browser tabs."""

    def __init__(self, *, seed=None, shape=None, on_move=None):
        self._lock = Lock()
        self._on_move = on_move
        self.worker = None
        self._state = {"object_id": 0}
        self.new_object(seed=seed, shape=shape)

    def new_object(self, *, seed=None, shape=None):
        with self._lock:
            self._require_idle()
            if seed is None:
                seed = SystemRandom().randrange(2**31)
                while seed == self._state.get("seed"):
                    seed = SystemRandom().randrange(2**31)
            shape = shape or Random(seed).choice(SHAPES)
            world = experiment.make_world(shape, seed)
            placement = world.placements[0]
            mesh = placement.mesh()
            origin = np.array([placement.x, placement.y, placement.z])
            self._world, self._origin = world, origin
            self._frame = None
            self._points = np.empty((0, 3))
            self._state = {
                "object_id": self._state["object_id"] + 1,
                "shape": shape,
                "seed": seed,
                "object": {
                    "vertices": self._to_display(np.asarray(mesh.vertices)),
                    "triangles": np.asarray(mesh.triangles).tolist(),
                },
                "status": "ready",
                "phase": "ready",
                "frames": 0,
                "cloud": [],
                "surface": None,
                "filled": None,
                "grasp": None,
                "coverage": None,
                "result": None,
                "stop_reason": None,
            }

    def _require_idle(self):
        if self._state.get("status") == "scanning":
            raise ScanBusy("스캔이 진행 중이에요.")

    def _to_display(self, points):
        # Both displays use the same millimetre coordinates relative to the tray contact point.
        return np.round((points - self._origin) * 1000, 3).tolist()

    def snapshot(self):
        with self._lock:
            return self._state.copy()

    def display_state(self):
        with self._lock:
            return self._world, self._state.copy(), self._frame, self._points

    def start_scan(self):
        with self._lock:
            self._require_idle()
            self._frame = None
            self._points = np.empty((0, 3))
            self._state.update(status="scanning", phase="overview", frames=0, cloud=[], surface=None, filled=None, grasp=None,
                               coverage=None, result=None, stop_reason=None)
            self.worker = Thread(target=self._scan, daemon=True, name="lockerbot-scan")
            self.worker.start()

    def _progress(self, phase, frames, cloud, surface=None, filled=None):
        with self._lock:
            self._state.update(phase=phase, frames=frames)
            if cloud is not None:
                self._points = cloud
                self._state["cloud"] = self._to_display(cloud)
            if surface is not None:
                vertices, faces = surface
                self._state["surface"] = {"vertices": self._to_display(vertices), "triangles": faces.tolist()}
            if filled is not None:
                vertices, faces, estimated = filled
                self._state["filled"] = {"vertices": self._to_display(vertices), "triangles": faces.tolist(),
                                         "estimated": np.asarray(estimated, bool).astype(int).tolist()}

    def _plan_grasp(self, scanner):
        """RG2 grasp on the reconstructed (unfilled) surface, as display geometry in the viewer frame."""
        from . import grasp
        points, normals = scanner.tsdf.object_cloud()
        if not len(points):
            return {"ok": False, "reason": "NO_RECONSTRUCTED_SURFACE"}
        stats = {}
        try:
            selected = grasp.plan_grasp(scanner, points, normals, stats=stats)
        except Exception:
            logger.exception("파지 계산 실패")
            return {"ok": False, "reason": "GRASP_ERROR"}
        if selected is None:
            return {"ok": False, "reason": "NO_FEASIBLE_GRASP"}
        left, right = selected.contact_centers
        axis = (right - left) / max(np.linalg.norm(right - left), 1e-9)
        approach = selected.T_tcp[:3, 2]          # the tool z axis points along the approach (downward)
        centre = selected.contact_centers.mean(axis=0)
        # Overlay sizes follow the grasp, not the tool: the closing axis sticks out 4 mm beyond each contact and the
        # approach arrow ends at the contact centre (the TCP itself lies below the pads, even under the tray).
        return {
            "ok": True,
            "closing_axis": self._to_display(np.array([left - 0.004 * axis, right + 0.004 * axis])),
            "contacts": self._to_display(selected.contact_centers),
            "pads": [self._to_display(np.vstack((patch, patch[:1]))) for patch in selected.pad_patches],
            "approach": self._to_display(np.array([centre - 0.030 * approach, centre])),
            "yaw_deg": round(float(selected.yaw_deg), 1),
            "grip_width_mm": round(float(selected.grip_width_m) * 1000, 1),
            "open_width_mm": round(float(selected.open_width_m) * 1000, 1),
            "pad_area_mm2": round(float(min(selected.area_left_m2, selected.area_right_m2)) * 1e6, 1),
        }

    def _state_grasp(self, value):
        with self._lock:
            self._state["grasp"] = value

    def _capture(self, frame):
        with self._lock:
            self._frame = frame

    def _return_to_tray(self, visited, scanner=None):
        if len(visited) < 2:
            return
        with self._lock:
            self._state.update(phase="returning")
        # Preferred: lift straight up, then go directly to the tray scan pose (both segments collision-checked).
        steps = scanner.return_path(visited[0][0]) if scanner is not None else None
        if steps is not None:
            for joints, seconds in steps:
                self._on_move(joints, "returning", seconds)
            return
        # Fallback: retrace the already-checked scan path back to the overview pose.
        for (joints, _), (_, seconds) in reversed(list(zip(visited, visited[1:]))):
            self._on_move(joints, "returning", seconds)

    def _scan(self):
        visited = []

        def move(joints, phase, travel_s):
            with self._lock:
                self._state.update(phase="approach" if phase == "orbit" and travel_s is None else phase)
            self._on_move(joints, phase, travel_s)
            visited.append((joints, travel_s))

        try:
            with self._lock:
                shape, seed = self._state["shape"], self._state["seed"]
            observers = {"on_move": move, "on_frame": self._capture} if self._on_move is not None else {}
            scanner = None
            try:
                scanner, report, cloud, _, _ = experiment.run(
                    shape, seed, dict(experiment.DEFAULTS, seed=seed), scan_only=True, world=self._world,
                    on_progress=self._progress, **observers,
                )
            finally:
                self._return_to_tray(visited, scanner)
            result = report["status"]
            coverage = report.get("final_coverage", {}).get("coverage")
            if result == "SCAN_RECORDED" and scanner is not None:
                with self._lock:
                    self._state.update(phase="grasp_planning")
                self._state_grasp(self._plan_grasp(scanner))
            with self._lock:
                status = "complete" if result == "SCAN_RECORDED" else "failed"
                self._points = cloud
                self._state.update(status=status, phase=status, coverage=coverage, result=result,
                                   cloud=self._to_display(cloud), stop_reason=report.get("scan_stop"))
        except InterruptedError:
            # The RViz session is closing, so its motion clock has stopped.
            return
        except Exception:
            logger.exception("가상 스캔 실패")
            with self._lock:
                self._state.update(status="failed", phase="failed", result="SCAN_ERROR")


def make_handler(session):
    resources = {
        "/": ("text/html; charset=utf-8", (ASSETS / "index.html").read_bytes()),
        "/style.css": ("text/css; charset=utf-8", (ASSETS / "style.css").read_bytes()),
        "/app.js": ("application/javascript; charset=utf-8", (ASSETS / "app.js").read_bytes()),
        "/plotly.js": ("application/javascript; charset=utf-8", get_plotlyjs().encode()),
    }

    class Handler(BaseHTTPRequestHandler):
        def send_data(self, status, media_type, data):
            self.send_response(status)
            self.send_header("Content-Type", media_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(data)

        def send_json(self, status, payload):
            data = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode()
            self.send_data(status, "application/json; charset=utf-8", data)

        def do_GET(self):
            if self.path == "/api/state":
                self.send_json(HTTPStatus.OK, session.snapshot())
            elif self.path in resources:
                self.send_data(HTTPStatus.OK, *resources[self.path])
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            method = {
                "/api/object": "new_object",
                "/api/inspect": "start_inspect",
                "/api/scan": "start_scan",
                "/api/lift": "start_lift",
            }.get(self.path)
            action = getattr(session, method, None) if method else None
            if action is None:
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            port = self.server.server_port
            origin = self.headers.get("Origin")
            if origin is not None and origin not in {f"http://127.0.0.1:{port}", f"http://localhost:{port}"}:
                self.send_error(HTTPStatus.FORBIDDEN)
                return
            try:
                action()
            except ScanBusy as error:
                self.send_json(HTTPStatus.CONFLICT, {"error": str(error)})
                return
            self.send_json(HTTPStatus.OK, session.snapshot())

        def log_message(self, format, *args):
            if self.path != "/api/state":
                super().log_message(format, *args)

    return Handler


def add_web_options(parser):
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--seed", type=int, help="첫 물체의 시드")
    parser.add_argument("--shape", choices=SHAPES, help="첫 물체의 형상")


def validate_web_options(parser, args):
    if (args.seed is not None and args.seed < 0) or not 0 <= args.port <= 65535:
        parser.error("시드는 0 이상, 포트는 0~65535 범위로 지정하세요.")


def create_server(session, port):
    return ThreadingHTTPServer(("127.0.0.1", port), make_handler(session))


def stop_with_terminal():
    """Closing the terminal (SIGHUP) or `kill` (SIGTERM) shuts down like Ctrl+C, so cleanup code runs."""
    def interrupt(signum, _frame):
        raise KeyboardInterrupt
    for name in ("SIGHUP", "SIGTERM"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), interrupt)


PORT_BUSY_HINT = ("이미 다른 스캔 서버가 이 포트를 쓰고 있을 수 있습니다. "
                  "`pkill -f unknown_object_sim` 으로 끈 뒤 다시 실행하거나 --port 로 다른 포트를 쓰세요.")


def main(argv=None):
    parser = argparse.ArgumentParser(description="로컬 웹에서 가상 물체를 생성하고 점군 스캔을 확인합니다.")
    add_web_options(parser)
    parser.add_argument("--web-only", action="store_true", help="RViz 없이 웹 서버만 실행")
    parser.add_argument("--speed", type=float, help="RViz가 움직이는 속도 배율 (0.25–4)")
    parser.add_argument("--no-browser", action="store_true", help="기본 브라우저 자동 열기 생략")
    args = parser.parse_args(argv)
    validate_web_options(parser, args)
    if not args.web_only:
        launcher = Path(__file__).resolve().parents[2] / "scripts" / "view_unknown_object_rviz.sh"
        options = sys.argv[1:] if argv is None else argv
        os.execvp("bash", ["bash", str(launcher), "--live", *options])
    stop_with_terminal()
    session = ScanSession(seed=args.seed, shape=args.shape)
    try:
        with create_server(session, args.port) as server:
            print(f"LockerBot 웹 스캔 · http://127.0.0.1:{server.server_port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        parser.exit(1, f"웹 서버를 열지 못했습니다. {error}\n{PORT_BUSY_HINT}\n")


if __name__ == "__main__":
    main()
