"""Run the same virtual camera capture and reconstruction in the browser and RViz."""

import argparse
from dataclasses import dataclass, field
from threading import Event, Lock, Thread
import time
import webbrowser

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from visualization_msgs.msg import MarkerArray

from . import experiment, orbit, pipeline, web
from .rviz_replay import WorkcellDisplay, close_rviz, open_rviz, point_cloud


LABELS = {
    "ready": "Tray scan pose | Start the scan in the browser",
    "overview": "Tray depth and unknown object detection",
    "planning": "Planning the scan arc",
    "approach": "Moving to the scan arc",
    "orbit": "Orbit scan | Capturing and fusing depth",
    "coverage": "Checking reconstructed surface coverage",
    "next_view": "Selecting a view of the missing surface",
    "extra": "Moving to / capturing the additional view",
    "returning": "Returning to the tray scan pose",
    "grasp_planning": "Planning the RG2 grasp on the reconstructed surface",
    "complete": "Scan complete | Inspect the point cloud",
    "failed": "Scan stopped | See the browser for details",
}


@dataclass
class Move:
    start: np.ndarray
    target: np.ndarray
    started_at: float
    duration: float
    shown: Event = field(default_factory=Event)


class LiveMotion:
    """The scan worker waits for the RViz publisher to show each capture pose."""

    def __init__(self, home, speed):
        self.position, self.speed = home, speed
        self._lock = Lock()
        self._move = None
        self._closed = False

    def move(self, target, _phase, travel_s):
        with self._lock:
            if self._closed:
                raise InterruptedError
            delta = float(np.max(np.abs(target - self.position)))
            if delta < 1e-7:
                return
            duration = travel_s if travel_s is not None else delta / 35.0
            move = Move(self.position, target, time.monotonic(), max(0.025, duration / self.speed))
            self._move = move
        move.shown.wait()
        with self._lock:
            if self._closed:
                raise InterruptedError

    def draw(self, publish):
        with self._lock:
            move = self._move
        if move is None:
            publish(self.position)
            return
        elapsed = time.monotonic() - move.started_at
        if elapsed < move.duration:
            publish(move.start + (move.target - move.start) * (elapsed / move.duration))
            return
        publish(move.target)
        with self._lock:
            self.position = move.target
            self._move = None
            move.shown.set()

    def close(self):
        with self._lock:
            self._closed = True
            if self._move is not None:
                self._move.shown.set()


class LiveDisplay(WorkcellDisplay):
    def __init__(self, node, session, motion):
        world, _, _, _ = session.display_state()
        super().__init__(node, world.workcell)
        self.session, self.motion = session, motion
        self.object_id = None
        self.last_frame = None
        self.last_points = None

    def update(self):
        world, state, frame, points = self.session.display_state()
        if self.object_id != state["object_id"]:
            self.set_objects(world)
            self.mount = pipeline.make_calibration(state["seed"]).T_flange_cam_true
            self.object_id = state["object_id"]
        if frame is not self.last_frame:
            depth = frame.depth_mm if frame is not None else np.zeros_like(self.last_frame.depth_mm)
            self.publish_depth(depth)
            self.last_frame = frame
        if points is not self.last_points:
            self.cloud_pub.publish(point_cloud(points))
            self.last_points = points
        count = 0 if frame is None else frame.index + 1
        # an unknown phase must never take the viewer down (the scan worker keeps running in this process)
        self.stage.text = (f"{LABELS.get(state['phase'], state['phase'])}\n"
                           f"Depth {count} | Fused {state['frames']} | TSDF {len(points):,} points")
        self.motion.draw(self.publish_pose)

    def publish_pose(self, joints):
        markers = self.arm_markers(joints, orbit.SCAN_WIDTH_M, self.mount)
        self.motion_pub.publish(MarkerArray(markers=[*markers, *self.fixtures, self.stage]))


def main(argv=None):
    parser = argparse.ArgumentParser(description="RViz와 웹에서 가상 점군 스캔을 함께 실행합니다.")
    web.add_web_options(parser)
    parser.add_argument("--speed", type=float, default=1.5, help="표시 속도 배율 (기본 1.5, 범위 0.25–4)")
    parser.add_argument("--no-browser", action="store_true", help="기본 브라우저 자동 열기 생략")
    args = parser.parse_args(argv)
    web.validate_web_options(parser, args)
    if not 0.25 <= args.speed <= 4:
        parser.error("speed 0.25–4 범위를 사용하세요.")

    web.stop_with_terminal()
    waiting = experiment.make_scanner(experiment.make_world("empty", 0), 0, dict(experiment.DEFAULTS, seed=0))
    view, _ = waiting.overview_view()
    if view is None or not view.ok:
        parser.exit(1, "트레이 스캔 대기 자세를 계산하지 못했습니다.\n")
    motion = LiveMotion(view.q_deg, args.speed)
    session = web.ScanSession(seed=args.seed, shape=args.shape, on_move=motion.move)
    try:
        server = web.create_server(session, args.port)
    except OSError as error:
        parser.exit(1, f"웹 서버를 열지 못했습니다. {error}\n{web.PORT_BUSY_HINT}\n")

    rclpy.init(args=[])
    node = rclpy.create_node("lockerbot_live_scan")
    process, http = None, None
    try:
        display = LiveDisplay(node, session, motion)
        process = open_rviz()
        display.update()
        url = f"http://127.0.0.1:{server.server_port}/"
        http = Thread(target=server.serve_forever, daemon=True, name="lockerbot-web")
        http.start()
        print(f"트레이 스캔 자세에서 대기합니다. 웹에서 시작하세요. {url}", flush=True)
        if not args.no_browser:
            Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        while rclpy.ok() and process.poll() is None:
            display.update()
            rclpy.spin_once(node, timeout_sec=0.025)
        return process.returncode or 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        motion.close()
        if http is not None:
            server.shutdown()
        server.server_close()
        close_rviz(process)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
