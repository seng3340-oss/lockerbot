"""카드 V5의 기존 영상·명령 경로에서 시도 기록을 남긴다."""
import base64
from dataclasses import asdict
import os
from pathlib import Path
import queue
import shutil
import sys
import threading
import time

from field_capture import FrameArchive, append_row, write_manifest

FPS = 8


def run(folder, *, save=True, video=False):
    from lockerbot_perception import track_card_v5
    from lockerbot_perception.vendor.card_motion.track_card import Robot

    folder = Path(folder)
    archive = FrameArchive(folder) if save else None
    for option, filename in (('--calibration', 'handover_hand_eye.json'), ('--poses', 'handover_poses_v5.json')):
        source = (Path(sys.argv[sys.argv.index(option) + 1]) if option in sys.argv
                  else track_card_v5.config_path(filename))
        if save and source.is_file():
            shutil.copyfile(source, folder / filename)

    stats = {'frame_rate_limit_hz': FPS, 'dropped_queue_full': 0, 'capture_error': None,
             'mode': 'execute' if '--execute' in sys.argv else 'preview'}
    pending = queue.Queue(maxsize=4)
    done = threading.Event()

    def write_frames():
        while not done.is_set() or not pending.empty():
            try:
                frame = pending.get(timeout=.1)
            except queue.Empty:
                continue
            try:
                archive.save(*frame)
            except (OSError, TypeError, ValueError) as exc:
                stats['capture_error'] = str(exc)
                return

    writer = threading.Thread(target=write_frames, name='card-capture')
    if save:
        writer.start()
    camera_type = track_card_v5.adapters.RealSenseCamera
    old_recognize = track_card_v5.BadgePerception.recognize
    old_acquire = track_card_v5.BadgePerception.acquire_grasp
    old_request = Robot.request
    action_keys = {'move', 'view_movej', 'gripper', 'move_stop', 'manual', 'set_tcp'}

    def write_image(kind, color):
        import cv2

        try:
            height, width = color.shape[:2]
            scale = min(1, 480 / max(width, height))
            image = cv2.resize(color, (max(1, round(width * scale)), max(1, round(height * scale))))
            ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                encoded = base64.b64encode(jpeg).decode('ascii')
                sys.stdout.write(f'@CARD_{kind} {encoded}\n')
                sys.stdout.flush()
        except (OSError, cv2.error):
            pass

    video_ready = threading.Condition()
    images = {}

    def send_image(kind, color):
        if video and color is not None:
            with video_ready:
                images[kind] = color.copy()
                video_ready.notify()

    def write_video():
        while True:
            with video_ready:
                video_ready.wait_for(lambda: images or done.is_set())
                if not images:
                    return
                kind = 'capture' if 'capture' in images else 'live'
                color = images.pop(kind)
            write_image(kind, color)

    video_worker = threading.Thread(target=write_video, name='card-ui-video', daemon=True)

    def record(event, **data):
        if not save:
            return
        try:
            append_row(folder / 'events.jsonl', captured_unix=time.time(), event=event, **data)
        except (OSError, TypeError, ValueError) as exc:
            stats['event_error'] = str(exc)

    class RecordingCamera(camera_type):
        last_sample = last_video = 0.0

        def read(self):
            frame = super().read()
            now = time.monotonic()
            if video and frame is not None and now - self.last_video >= .2:
                self.last_video = now
                send_image('live', frame.color)
            if (save and frame is not None and frame.depth is not None and stats['capture_error'] is None
                    and now - self.last_sample >= 1 / FPS):
                self.last_sample = now
                try:
                    pending.put_nowait((frame.color.copy(), frame.depth.copy(), {
                        'source': 'card_v5', 'captured_unix': frame.stamp,
                        'time_source': 'host_receive',
                        'intrinsics': asdict(frame.intr) if frame.intr is not None else None,
                    }))
                except queue.Full:
                    stats['dropped_queue_full'] += 1
                except (TypeError, ValueError, MemoryError) as exc:
                    stats['capture_error'] = str(exc)
            return frame

    def observe_badge(perception, *args, **kwargs):
        result = old_recognize(perception, *args, **kwargs)
        record('CV_BADGE_CONFIRMED', frame_unix=perception.last_frame.stamp)
        return result

    def observe_grasp(perception, *args, **kwargs):
        result = old_acquire(perception, *args, **kwargs)
        record('CV_GRASP_TARGET', frame_unix=perception.last_frame.stamp, geometry=result)
        return result

    def observe_request(robot, key, timeout=2.0, **fields):
        if key not in action_keys:
            return old_request(robot, key, timeout=timeout, **fields)
        sent = time.time()
        record('COMMAND_REQUEST', request_unix=sent, action=key, fields=fields)
        try:
            result = old_request(robot, key, timeout=timeout, **fields)
        except BaseException as exc:
            record('COMMAND_ERROR', request_unix=sent, action=key, error=str(exc))
            raise
        record('COMMAND_RESPONSE', request_unix=sent, action=key, response=result)
        return result

    if video:
        old_target = track_card_v5.read_model_target

        def observe_target(perception, *args, **kwargs):
            target = old_target(perception, *args, **kwargs)
            send_image('capture', perception.overlay)
            return target

        track_card_v5.read_model_target = observe_target
        video_worker.start()

    track_card_v5.adapters.RealSenseCamera = RecordingCamera
    track_card_v5.BadgePerception.recognize = observe_badge
    track_card_v5.BadgePerception.acquire_grasp = observe_grasp
    Robot.request = observe_request
    try:
        track_card_v5.main()
    finally:
        track_card_v5.adapters.RealSenseCamera = camera_type
        track_card_v5.BadgePerception.recognize = old_recognize
        track_card_v5.BadgePerception.acquire_grasp = old_acquire
        Robot.request = old_request
        done.set()
        if video:
            track_card_v5.read_model_target = old_target
            with video_ready:
                video_ready.notify()
            video_worker.join(timeout=1)
        if save:
            writer.join()
            stats['rgbd_frames'] = archive.count
            write_manifest(folder / 'bridge.json', stats)


if __name__ == '__main__':
    output = sys.argv.pop(1)
    if '--preview' in sys.argv:
        pid_file = Path(output).parent / 'preview.pid'
        pid_file.write_text(f'{os.getpid()}\n', encoding='utf-8')
    run(output, save=os.environ.get('LOCKERBOT_CARD_SAVE_RGBD', '1') == '1',
        video=os.environ.get('LOCKERBOT_CARD_UI_VIDEO') == '1')
