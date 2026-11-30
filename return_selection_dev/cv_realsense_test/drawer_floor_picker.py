"""Four clicks on one frozen RGB-D frame produce a drawer-floor candidate.

No camera, robot, ROS or Modbus client. Never enables an execution setting.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from geometry_preview import multiply, pose_transform, rigid_matrix


def floor_candidate(packet, pixels, settings, *, level, opening_mm=155.):
    if type(level) is not int or level not in (1, 2) or opening_mm != 155.:
        raise ValueError('1/2층 서랍은 원본 +155mm 명령에 해당하는 열림 상태를 사용하세요. 추가로 당기지 않습니다.')
    pixels = np.asarray(pixels, dtype=float)
    if pixels.shape != (4, 2) or not np.isfinite(pixels).all():
        raise ValueError('앞왼쪽→앞오른쪽→뒤오른쪽→뒤왼쪽 바닥 모서리 4개가 필요합니다.')
    report = json.loads(str(packet['report_json']))
    pose = json.loads(str(packet['pose_json']))
    intr = json.loads(str(packet['intrinsics_json']))
    if (not pose or pose.get('source') != 'actual_robot_monitoring' or pose['tcp_name'] != settings['tcp_name']
            or pose.get('robot_motion_enabled') is not False or pose.get('robot_state') not in (1, 3)
            or report['coordinate_frame'] != 'realsense_color_optical_frame'
            or report['camera_timestamp_domain'] != 'timestamp_domain.global_time'
            or abs(pose['received_at_unix']-report['camera_frame_timestamp_ms']/1000) > .25
            or settings.get('calibration_confirmed') is not True):
        raise ValueError('동일 시각의 실제 로봇 자세와 확인한 hand-eye 변환이 필요합니다.')
    if any(intr['coeffs']):
        raise ValueError('이 도구는 현재 D435i의 왜곡 계수 0인 정렬 프로파일만 지원합니다.')
    transform = np.array(multiply(pose_transform(pose['flange_pos_mm_zyz_deg']),
                                  rigid_matrix(settings['T_flange_color_optical'])))
    depth = packet['depth_m']
    if depth.ndim != 2:
        raise ValueError('정렬된 2차원 깊이 영상이 필요합니다.')
    points = []
    for u, v in pixels:
        x, y = round(float(u)), round(float(v))
        if not 4 <= x < depth.shape[1]-4 or not 4 <= y < depth.shape[0]-4:
            raise ValueError('영상 가장자리에서 4픽셀 이상 떨어진 바닥점을 지정하세요.')
        patch = depth[y-4:y+5, x-4:x+5]
        valid = patch[np.isfinite(patch) & (patch > .1) & (patch < 1.)]
        if len(valid) < 40 or np.quantile(valid, .9)-np.quantile(valid, .1) > .006:
            raise ValueError('모서리의 유효 깊이가 부족하거나 벽/바닥이 섞였습니다. 바닥 안쪽을 다시 지정하세요.')
        z = float(np.median(valid))
        camera = np.array([(u-intr['ppx'])*z/intr['fx'], (v-intr['ppy'])*z/intr['fy'], z])
        points.append(transform[:3, :3] @ camera + transform[:3, 3])
    points = np.array(points)
    front, back = points[:2].mean(axis=0), points[2:].mean(axis=0)
    outward = front-back
    outward_length = np.linalg.norm(outward)
    if outward_length < .01:
        raise ValueError('앞쪽과 뒤쪽 점을 구분하세요.')
    outward /= outward_length
    if outward[0] < math.cos(math.radians(5)):
        raise ValueError('앞/뒤 순서가 바뀌었거나 서랍 열림 축이 BASE +X와 다릅니다.')
    widths = [np.linalg.norm(points[0]-points[1]), np.linalg.norm(points[2]-points[3])]
    depths = [np.linalg.norm(points[0]-points[3]), np.linalg.norm(points[1]-points[2])]
    if (any(abs(w-.259) > .015 for w in widths) or any(abs(d-.161) > .015 for d in depths)
            or abs(np.dot(points[1]-points[0], points[3]-points[0])) > .004):
        raise ValueError('4점이 실측 내부 259×161mm의 직사각형과 맞지 않습니다.')
    centered = points-points.mean(axis=0)
    _, _, vh = np.linalg.svd(centered)
    normal = vh[-1]
    if normal[2] < 0:
        normal = -normal
    residual = float(np.max(np.abs(centered @ normal)))
    if normal[2] < math.cos(math.radians(5)) or residual > .005:
        raise ValueError('BASE 수평 바닥과 맞지 않거나 네 점의 평면 오차가 큽니다.')
    return dict(schema_version=1, level=level, opening_command_mm=opening_mm,
        open_front_floor_center_base_mm=(front*1000).tolist(),
        corner_base_mm=(points*1000).tolist(), selected_pixels=pixels.tolist(),
        width_mm=float(np.mean(widths)*1000), depth_mm=float(np.mean(depths)*1000),
        plane_residual_mm=residual*1000, observed_at=report['observed_at'],
        camera_frame_timestamp_ms=report['camera_frame_timestamp_ms'],
        source='four_frozen_RGBD_floor_corners_and_actual_flange_pose',
        floor_anchor_confirmed=False, execution_enabled=False,
        note='Camera-derived candidate; verify floor/edge alignment before confirming. No execution setting changed.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--level', type=int, choices=(1, 2), required=True)
    parser.add_argument('--packet', type=Path, default=Path('/output/latest_rgbd.npz'))
    parser.add_argument('--output', type=Path, default=Path('/output'))
    args = parser.parse_args()
    import tkinter as tk
    from PIL import Image, ImageDraw, ImageTk
    data = np.load(args.packet)
    packet = {key: data[key].copy() for key in data.files}  # freeze all arrays together
    settings = json.loads((Path(__file__).parent/'camera_robot_geometry.json').read_text())
    original = Image.fromarray(packet['color_bgr'][:, :, ::-1])
    root = tk.Tk(); root.title(f'Lockerbot - drawer {args.level} floor')
    from ui_fonts import configure_korean_fonts
    configure_korean_fonts(root)
    frozen_report = json.loads(str(packet['report_json']))
    tk.Label(root, text='FROZEN '+frozen_report['observed_at']+'\nfront-left -> front-right -> back-right -> back-left\n'
                       'Click FLOOR corners inside walls. No robot motion.').pack()
    canvas = tk.Label(root); canvas.pack()
    status = tk.StringVar(value='1/4: front-left floor corner (handle side)')
    tk.Label(root, textvariable=status, wraplength=630).pack()
    pixels = []
    def redraw():
        display = original.copy(); draw = ImageDraw.Draw(display)
        for i, (x, y) in enumerate(pixels, 1):
            draw.ellipse((x-4, y-4, x+4, y+4), fill='red'); draw.text((x+6, y), str(i), fill='red')
        canvas.image = ImageTk.PhotoImage(display); canvas.configure(image=canvas.image)
    def click(event):
        if len(pixels) == 4:
            return
        pixels.append([event.x, event.y]); redraw()
        if len(pixels) < 4:
            status.set(f'{len(pixels)+1}/4: '+('front-right', 'back-right', 'back-left')[len(pixels)-1])
            return
        try:
            result = floor_candidate(packet, pixels, settings, level=args.level)
            args.output.mkdir(parents=True, exist_ok=True)
            path = args.output/f'drawer_floor_level_{args.level}.candidate.json'
            path.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
            print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
            status.set(f'Saved candidate: {path.name}; no execution enabled')
        except (ValueError, KeyError, TypeError) as exc:
            status.set(str(exc)+' / Reset and select again')
    def reset():
        pixels.clear(); status.set('1/4: front-left floor corner'); redraw()
    canvas.bind('<Button-1>', click)
    tk.Button(root, text='Reset', command=reset).pack(side='left')
    tk.Button(root, text='Close', command=root.destroy).pack(side='right')
    redraw(); root.mainloop()


if __name__ == '__main__':
    main()
