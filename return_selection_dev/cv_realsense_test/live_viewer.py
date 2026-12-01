"""Local browser preview of the existing detector. No robot/ROS client."""
import argparse
import json
import signal
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from object_probe import analyze, camera_devices, verified_weights

PAGE = b'''<!doctype html><html lang="ko"><meta charset="utf-8">
<title>Lockerbot camera</title><style>body{background:#171b23;color:#eee;font:18px sans-serif;margin:24px}
img{width:min(960px,100%);display:block}pre{white-space:pre-wrap}button{padding:10px}</style>
<h2>RealSense / car_key</h2><p>Camera observations only. Robot motion is disabled.</p>
<img id="camera" alt="Waiting for camera"><pre id="status">Starting...</pre>
<script>async function tick(){try{let r=await fetch('/status',{cache:'no-store'});
let s=await r.json();document.getElementById('status').textContent=JSON.stringify(s,null,2);
if(s.frame!==undefined)document.getElementById('camera').src='/frame.jpg?t='+Date.now();
}catch(e){document.getElementById('status').textContent='Preview stopped: '+e;}}
setInterval(tick,300);tick();</script></html>'''


class Preview:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg = None
        self.report = {'state': 'starting', 'robot_motion_enabled': False}

    def publish(self, report, jpeg):
        with self.lock:
            self.report, self.jpeg = report, jpeg

    def handler(self):
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                path = self.path.split('?', 1)[0]
                with preview.lock:
                    if path == '/':
                        data, mime = PAGE, 'text/html; charset=utf-8'
                    elif path == '/status':
                        data = json.dumps(preview.report, ensure_ascii=False).encode()
                        mime = 'application/json; charset=utf-8'
                    elif path == '/frame.jpg' and preview.jpeg is not None:
                        data, mime = preview.jpeg, 'image/jpeg'
                    else:
                        self.send_error(404)
                        return
                self.send_response(200)
                self.send_header('Content-Type', mime)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--frames', type=int, default=0, help='0: until Ctrl+C')
    parser.add_argument('--label', default='car_key', choices=('candy_can','car_key','ear_phone_case','lip_balm'))
    parser.add_argument('--conf', type=float, default=.7)
    parser.add_argument('--depth-min', type=float, default=.1)
    parser.add_argument('--depth-max', type=float, default=1.)
    args = parser.parse_args()
    if not 0 < args.conf <= 1 or not 0 < args.depth_min < args.depth_max or args.frames < 0:
        parser.error('Invalid confidence, depth range or frame count')
    import cv2
    import numpy as np
    import pyrealsense2 as rs
    from ultralytics import YOLO
    device = camera_devices(rs, args.serial)
    model = YOLO(str(verified_weights()))
    preview, stop = Preview(), threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    server = ThreadingHTTPServer(('0.0.0.0', args.port), preview.handler())
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    pipeline, config = rs.pipeline(), rs.config()
    config.enable_device(device['serial'])
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    started = False
    try:
        profile = pipeline.start(config)
        started = True
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        align = rs.align(rs.stream.color)
        index = 0
        print('Camera preview ready. Host URL: http://127.0.0.1:8765 ; Ctrl+C to stop.', flush=True)
        while not stop.is_set() and (not args.frames or index < args.frames):
            frames = align.process(pipeline.wait_for_frames(timeout_ms=5000))
            color, depth_frame = frames.get_color_frame(), frames.get_depth_frame()
            if not color or not depth_frame:
                raise RuntimeError('Missing aligned RGB/depth frame')
            image = np.asanyarray(color.get_data())
            depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * scale
            report, overlay = analyze(model, image, args, depth=depth,
                intrinsics=depth_frame.profile.as_video_stream_profile().intrinsics,
                deproject=rs.rs2_deproject_pixel_to_point)
            report.update(frame=index, serial=device['serial'],
                camera_frame_timestamp_ms=color.get_timestamp(),
                camera_timestamp_domain=str(color.get_frame_timestamp_domain()))
            ok, encoded = cv2.imencode('.jpg', overlay)
            if not ok:
                raise RuntimeError('JPEG encoding failed')
            preview.publish(report, encoded.tobytes())
            index += 1
    finally:
        if started:
            pipeline.stop()
        server.shutdown()
        server.server_close()
        thread.join()


if __name__ == '__main__':
    main()
