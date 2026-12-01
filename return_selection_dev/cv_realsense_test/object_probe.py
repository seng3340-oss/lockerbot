"""Standalone object/depth inspection. No ROS import or robot/gripper client.

Uses existing YOLO11 segmentation weights. Camera coordinates are observations,
not TCP goals. No webcam fallback, card-size constraint or mask-fragment merge.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parent


def verified_weights():
    manifest = json.loads((ROOT / 'assets_manifest.json').read_text())
    entry = next(e for e in manifest['files'] if e['target'] == 'best.pt')
    path = ROOT / 'assets/best.pt'
    data = path.read_bytes()
    actual = hashlib.sha1(b'blob ' + str(len(data)).encode() + b'\0' + data).hexdigest()
    if actual != entry['git_blob_sha1'] or len(data) != entry['size']:
        raise ValueError('best.pt가 검증한 기존 모델과 다릅니다.')
    return path


def mask_point(mask, depth, intrinsics, deproject, *, depth_min, depth_max, min_points=20):
    """Choose a real valid interior pixel; missing depth never becomes XYZ=0.

    The selected pixel uses its own measured depth. The mask median is retained
    only as a diagnostic; this point is not a confirmed collision-free grasp.
    """
    import cv2
    import numpy as np
    if mask.ndim != 2 or depth.shape != mask.shape:
        raise ValueError('정렬된 컬러 마스크와 깊이 영상 크기가 다릅니다.')
    binary = (mask > 0).astype(np.uint8)
    inner = cv2.erode(binary, np.ones((3, 3), np.uint8))
    if inner.sum() < min_points:
        inner = binary
    total = int(inner.sum())
    usable = (inner > 0) & np.isfinite(depth) & (depth > depth_min) & (depth < depth_max)
    count = int(usable.sum())
    info = dict(depth_valid=False, valid_depth_ratio=count / total if total else 0.,
                depth_m=None, depth_median_m=None, xyz_camera_m=None, point_px=None)
    if count < min_points or info['valid_depth_ratio'] < .5:
        return info
    ys, xs = np.nonzero(usable)
    median_depth = float(np.median(depth[usable]))
    # Stay on a valid foreground pixel even when the geometric center is a hole.
    index = int(np.argmin((xs - np.median(xs))**2 + (ys - np.median(ys))**2))
    pixel = [int(xs[index]), int(ys[index])]
    z = float(depth[pixel[1], pixel[0]])
    xyz = [float(v) for v in deproject(intrinsics, pixel, z)]
    if len(xyz) != 3 or not all(np.isfinite(v) for v in xyz):
        return info
    info.update(depth_valid=True, depth_m=z, depth_median_m=median_depth, xyz_camera_m=xyz, point_px=pixel)
    return info


def analyze(model, image, args, *, depth=None, intrinsics=None, deproject=None, mask_sink=None):
    import cv2
    import numpy as np
    class_ids = [int(key) for key, name in model.names.items() if name == args.label]
    if len(class_ids) != 1:
        raise ValueError('모델에 요청한 클래스가 정확히 하나 있어야 합니다: ' + args.label)
    observed_at = datetime.now(timezone.utc).isoformat()
    started = time.monotonic()
    result = model.predict(image, classes=class_ids, conf=args.conf, imgsz=640,
                           device='cpu', retina_masks=True, verbose=False)[0]
    detections = []
    overlay = image.copy()
    if result.masks is not None and result.boxes is not None:
        # Use native-resolution dense masks. Filling only an outer polygon
        # incorrectly labels holes and gaps between mask parts as object pixels.
        dense = result.masks.data
        if hasattr(dense, 'detach'):
            dense = dense.detach().cpu().numpy()
        dense = np.asarray(dense)
        confidence_values, class_values = result.boxes.conf.tolist(), result.boxes.cls.tolist()
        if (dense.ndim != 3 or dense.shape[1:] != image.shape[:2]
                or dense.shape[0] != len(confidence_values) or len(confidence_values) != len(class_values)
                or not np.isfinite(dense).all()):
            raise ValueError('원본 컬러 영상과 물체 영역의 크기·개수가 맞지 않습니다.')
        for instance, confidence, class_id in zip(dense, confidence_values, class_values):
            if model.names[int(class_id)] != args.label:
                continue
            mask = (instance > .5).astype(np.uint8)
            contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            points = max(contours, key=cv2.contourArea).reshape(-1, 2)
            if len(points) < 3:
                continue
            contour = cv2.minAreaRect(points)
            observation = dict(label=args.label, confidence=float(confidence),
                center_px=[float(v) for v in contour[0]], image_angle_deg=float(contour[2]),
                mask_polygon_px=points.tolist(),
                mask_polygon_is_display_outline=True,
                depth_valid=False, depth_m=None, xyz_camera_m=None, point_px=None,
                valid_depth_ratio=0.)
            if depth is not None:
                observation.update(mask_point(mask, depth, intrinsics, deproject,
                    depth_min=args.depth_min, depth_max=args.depth_max))
            detections.append(observation)
            if mask_sink is not None:
                mask_sink.append(mask.copy())
            cv2.drawContours(overlay, contours, -1, (0, 255, 0), 2)
            pixel = observation['point_px'] or [int(v) for v in contour[0]]
            cv2.circle(overlay, tuple(pixel), 4, (0, 0, 255), -1)
            text = f"{args.label} {confidence:.2f}"
            if observation['depth_valid']:
                text += ' XYZ[m]=' + ','.join(f'{v:.3f}' for v in observation['xyz_camera_m'])
            else:
                text += ' NO DEPTH'
            (text_width, text_height), baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, .45, 1)
            text_x = max(0, min(pixel[0], image.shape[1]-text_width-1))
            text_y = max(text_height+1, min(image.shape[0]-baseline-1, pixel[1]-10))
            cv2.putText(overlay, text, (text_x, text_y), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 0), 1)
    report = dict(observed_at=observed_at, processed_at=datetime.now(timezone.utc).isoformat(), label=args.label,
        detections=detections, ambiguous=len(detections) > 1,
        processing_seconds=time.monotonic() - started,
        coordinate_frame='realsense_color_optical_frame' if depth is not None else None,
        coordinates_are_robot_goals=False, robot_motion_enabled=False, tcp_used=False)
    return report, overlay


def camera_devices(rs, serial=None):
    devices = [dict(name=d.get_info(rs.camera_info.name), serial=d.get_info(rs.camera_info.serial_number))
               for d in rs.context().query_devices()]
    candidates = [device for device in devices if serial is None or device['serial'] == serial]
    if len(candidates) != 1:
        raise RuntimeError('RealSense가 없거나 여러 대입니다. 연결 후 --serial로 지정하세요. 웹캠으로 대체하지 않습니다. 발견: ' + json.dumps(devices))
    return candidates[0]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=('check', 'images', 'realsense'), default='check')
    parser.add_argument('--label', default='car_key', choices=('candy_can', 'car_key', 'ear_phone_case', 'lip_balm'))
    parser.add_argument('--conf', type=float, default=.70)
    parser.add_argument('--depth-min', type=float, default=.1)
    parser.add_argument('--depth-max', type=float, default=1.)
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--serial')
    parser.add_argument('--output', type=Path, default=Path('/output'))
    args = parser.parse_args(argv)
    import math
    if not (math.isfinite(args.conf) and 0 < args.conf <= 1 and args.frames > 0
            and math.isfinite(args.depth_min) and math.isfinite(args.depth_max)
            and 0 < args.depth_min < args.depth_max):
        parser.error('신뢰도·프레임 수·깊이 범위가 잘못되었습니다.')
    # Camera absence fails before loading a model or starting a stream.
    if args.source == 'realsense':
        import pyrealsense2 as rs
        device = camera_devices(rs, args.serial)
    from ultralytics import YOLO
    model = YOLO(str(verified_weights()))
    expected = json.loads((ROOT / 'assets_manifest.json').read_text())['classes']
    if list(model.names.values()) != expected or model.task != 'segment':
        raise ValueError('원래 4종 물품 세그멘테이션 모델과 다릅니다.')
    if args.source == 'check':
        print(json.dumps(dict(model=str(verified_weights()), classes=model.names,
            versions={p: importlib.metadata.version(p) for p in ('torch','torchvision','ultralytics-opencv-headless','pyrealsense2')},
            robot_motion_enabled=False, tcp_used=False), ensure_ascii=False, indent=2))
        return 0
    import cv2
    import numpy as np
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    if args.source == 'images':
        for file in sorted((ROOT / 'assets/samples').glob('*.jpg')):
            image = cv2.imread(str(file))
            if image is None:
                raise ValueError('검증 이미지를 읽지 못했습니다: ' + str(file))
            report, overlay = analyze(model, image, args)
            report['source'] = str(file)
            reports.append(report)
            if not cv2.imwrite(str(args.output / (file.stem + '_prediction.jpg')), overlay):
                raise OSError('추론 결과 이미지를 저장하지 못했습니다: ' + str(args.output))
    else:
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_device(device['serial'])
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        started = False
        try:
            profile = pipeline.start(config)
            started = True
            scale = profile.get_device().first_depth_sensor().get_depth_scale()
            align = rs.align(rs.stream.color)
            for index in range(args.frames):
                frames = align.process(pipeline.wait_for_frames(timeout_ms=5000))
                color, depth_frame = frames.get_color_frame(), frames.get_depth_frame()
                if not color or not depth_frame:
                    raise RuntimeError('정렬된 컬러·깊이 프레임을 받지 못했습니다.')
                image = np.asanyarray(color.get_data())
                depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * scale
                # Use the aligned depth profile, not the raw depth camera profile.
                intrinsics = depth_frame.profile.as_video_stream_profile().intrinsics
                report, overlay = analyze(model, image, args, depth=depth, intrinsics=intrinsics,
                                           deproject=rs.rs2_deproject_pixel_to_point)
                report.update(frame=index, serial=device['serial'],
                    camera_frame_timestamp_ms=color.get_timestamp(),
                    camera_timestamp_domain=str(color.get_frame_timestamp_domain()))
                reports.append(report)
                print(json.dumps(report, ensure_ascii=False), flush=True)
                # Preserve latest actual frame only; no fabricated depth artifact.
                if not cv2.imwrite(str(args.output / 'latest_prediction.jpg'), overlay):
                    raise OSError('실제 인식 결과 이미지를 저장하지 못했습니다.')
                np.save(args.output / 'latest_depth_m.npy', depth)
        finally:
            if started:
                pipeline.stop()
    summary = dict(source=args.source, frames=len(reports),
        frames_with_target=sum(bool(r['detections']) for r in reports),
        frames_with_valid_depth=sum(any(d['depth_valid'] for d in r['detections']) for r in reports),
        robot_motion_enabled=False, tcp_used=False, reports=reports)
    (args.output / 'results.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    print(json.dumps({k:v for k,v in summary.items() if k != 'reports'}, ensure_ascii=False, indent=2))
    return 0 if summary['frames_with_target'] and (args.source == 'images' or summary['frames_with_valid_depth']) else 3


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, RuntimeError, OSError) as exc:
        print(json.dumps(dict(error=str(exc), robot_motion_enabled=False, tcp_used=False), ensure_ascii=False))
        raise SystemExit(2)
