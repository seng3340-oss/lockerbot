"""독립 창에서 작업 영역과 카메라 기준점 오차를 기록한다. 로봇 명령 없음."""
import argparse
import json
from pathlib import Path
import tkinter as tk
from tkinter import simpledialog

import numpy as np
from PIL import Image, ImageDraw, ImageTk
from cv_grasp_bridge import point_from_pixel, surface_from_pixels, transform_id, validate_camera_checks
from ui_fonts import configure_korean_fonts


def save(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--surface', choices=('tray', 'drawer'))
    parser.add_argument('--check-camera', action='store_true')
    parser.add_argument('--output', type=Path, default=Path('/output'))
    args = parser.parse_args()
    if bool(args.surface) == args.check_camera:
        parser.error('--surface tray/drawer 또는 --check-camera 중 하나를 지정하세요.')
    with np.load(args.output / 'latest_rgbd.npz', allow_pickle=False) as data:
        packet = {key: data[key].copy() for key in data.files}
    report = json.loads(str(packet['report_json']))
    settings = json.loads((Path(__file__).parent / 'camera_robot_geometry.json').read_text())
    if args.check_camera:
        (args.output/'camera_check_pending').write_text('기준점 검증을 진행 중입니다.\n')
    root = tk.Tk()
    configure_korean_fonts(root)
    root.title('카메라→BASE 기준점 확인' if args.check_camera else 'CV 작업 영역 지정')
    tk.Label(root, text='촬영 시각: ' + report['observed_at']).pack()
    instructions = ('서로 떨어진 실제 기준점 3개를 선택하고, 각 점의 실측 BASE X Y Z(mm)를 입력하세요.\n'
                    'CV 계산값을 다시 입력하면 검증이 되지 않습니다. 물품 집기 좌표를 지정하는 과정은 아닙니다.'
                    if args.check_camera else
                    '바닥 테두리 안쪽 네 모서리를 넓은 변부터 순서대로 선택하세요.\n'
                    '트레이의 실제 영역 / 열린 서랍 259×161mm. 물품의 집기 위치는 선택하지 않습니다.')
    tk.Label(root, text=instructions).pack()
    original = Image.fromarray(packet['color_bgr'][:, :, ::-1])
    canvas = tk.Label(root)
    canvas.pack()
    status = tk.StringVar(value='기준점 1/3 선택' if args.check_camera else '모서리 1/4 선택')
    tk.Label(root, textvariable=status, wraplength=630).pack()
    pixels, points = [], []

    def redraw():
        picture = original.copy()
        draw = ImageDraw.Draw(picture)
        for i, (x, y) in enumerate(pixels, 1):
            draw.ellipse((x-4, y-4, x+4, y+4), fill='red')
            draw.text((x+6, y), str(i), fill='red')
        canvas.image = ImageTk.PhotoImage(picture)
        canvas.configure(image=canvas.image)

    def click(event):
        try:
            if len(pixels) >= (3 if args.check_camera else 4):
                return
            pixel = [event.x, event.y]
            if args.check_camera:
                observed = point_from_pixel(packet, pixel, settings)
                answer = simpledialog.askstring('독립 실측 BASE 기준점', '이 점의 실제 BASE X Y Z (mm):', parent=root)
                if answer is None:
                    return
                reference = [float(v) for v in answer.replace(',', ' ').split()]
                if len(reference) != 3 or not np.isfinite(reference).all():
                    raise ValueError('유한한 실제 X Y Z 세 값을 입력하세요.')
                points.append(dict(pixel=pixel, camera_base_m=observed.tolist(), reference_base_mm=reference))
                pixels.append(pixel)
                error = float(np.linalg.norm(observed - np.array(reference)/1000)*1000)
                status.set(f'{len(points)}/3점 기록, 이번 점 오차 {error:.2f}mm')
                if len(points) == 3:
                    checks = dict(points=points, serial=report['serial'], transform_id=transform_id(settings))
                    maximum = validate_camera_checks(checks, settings, report['serial'])
                    save(args.output / 'camera_checks.json', checks)
                    (args.output/'camera_check_pending').unlink(missing_ok=True)
                    status.set(f'기준점 3개 검증 통과. 최대 오차 {maximum*1000:.2f}mm. 물품 좌표는 매번 CV로 구합니다.')
            else:
                pixels.append(pixel)
                status.set(f'모서리 {len(pixels)}/4 선택')
                if len(pixels) == 4:
                    surface = surface_from_pixels(packet, pixels, settings, args.surface)
                    path = args.output / 'cv_surfaces.json'
                    surfaces = json.loads(path.read_text()) if path.exists() else {}
                    surfaces[args.surface] = surface
                    save(path, surfaces)
                    status.set(('트레이' if args.surface == 'tray' else '열린 서랍') + ' 영역 저장 완료. 집기 위치 수동 입력 없음.')
            redraw()
        except Exception as exc:
            status.set(str(exc) + ' / 초기화 후 다시 선택하세요.')

    def reset():
        pixels.clear()
        points.clear()
        redraw()
        status.set('선택을 초기화했습니다.')

    canvas.bind('<Button-1>', click)
    tk.Button(root, text='선택 초기화', command=reset).pack(side='left')
    tk.Button(root, text='닫기', command=root.destroy).pack(side='right')
    redraw()
    root.mainloop()


if __name__ == '__main__':
    main()
