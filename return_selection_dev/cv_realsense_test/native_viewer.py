"""Standalone Tk camera window. No browser, ROS or robot control client."""
import argparse
import json
from pathlib import Path
import queue
import signal
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

from object_probe import analyze, camera_devices, verified_weights
from geometry_preview import preview
from camera_runtime import CameraRuntime, camera_error_message
from ui_fonts import configure_korean_fonts


def capture(args, messages, stop, runtime):
    """All camera/inference work stays off Tk's main thread."""
    pipeline = None
    started = False

    def publish(message):
        try:
            messages.put_nowait(message)
        except queue.Full:
            try:
                messages.get_nowait()
            except queue.Empty:
                pass
            messages.put_nowait(message)

    try:
        import cv2
        import numpy as np
        import pyrealsense2 as rs
        device = camera_devices(rs, args.serial)
        publish(('status', 'D435i 인식 완료. 학습 모델을 불러오고 있습니다.'))
        import torch
        from ultralytics import YOLO
        cv2.setNumThreads(1)
        torch.set_num_threads(2)
        torch.set_num_interop_threads(1)
        model = YOLO(str(verified_weights()))
        geometry_settings=json.loads((Path(__file__).parent/'camera_robot_geometry.json').read_text())
        pipeline, config = rs.pipeline(), rs.config()
        config.enable_device(device['serial'])
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        profile = pipeline.start(config)
        started = True
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        align = rs.align(rs.stream.color)
        index = 0
        last_saved = 0.
        if args.output is not None:
            args.output.mkdir(parents=True, exist_ok=True)
        while not stop.is_set():
            frames = pipeline.wait_for_frames(timeout_ms=1000)
            # Drop queued old frames instead of processing a delayed stream.
            for _ in range(16):
                newer=pipeline.poll_for_frames()
                if not newer:
                    break
                frames=newer
            frames=align.process(frames)
            color, depth_frame = frames.get_color_frame(), frames.get_depth_frame()
            if not color or not depth_frame:
                raise RuntimeError('Missing aligned RGB/depth frame')
            image = np.asanyarray(color.get_data())
            depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * scale
            masks = []
            report, overlay = analyze(model, image, args, depth=depth, mask_sink=masks,
                intrinsics=depth_frame.profile.as_video_stream_profile().intrinsics,
                deproject=rs.rs2_deproject_pixel_to_point)
            # Ultralytics' first backend setup can reset PyTorch's CPU thread count.
            if index==0:
                torch.set_num_threads(2)
            report.update(frame=index, serial=device['serial'],camera_model=device['name'],
                camera_frame_timestamp_ms=color.get_timestamp(),
                camera_timestamp_domain=str(color.get_frame_timestamp_domain()))
            if args.robot_poses is not None:
                history=None
                try:
                    history=json.loads(args.robot_poses.read_text())
                    report['geometry']=preview(report,history,geometry_settings,now=time.time())
                except (OSError,ValueError,KeyError,TypeError) as exc:
                    report['geometry']={'xyz_base_m':None,'grip_target_base_m':None,
                        'robot_motion_enabled':False,'coordinates_are_robot_goals':False,'reason':str(exc)}
            if args.output is not None:
                try:
                    from cv_grasp_bridge import validate_camera_checks, transform_id
                    checks=json.loads((args.output/'camera_checks.json').read_text())
                    surfaces=json.loads((args.output/'cv_surfaces.json').read_text())
                    if (args.output/'camera_check_pending').exists() or set(surfaces) != {'tray','drawer'}:
                        raise ValueError('작업 영역 또는 기준점 확인을 완료하세요.')
                    if surfaces['drawer'].get('opening_command_mm') != 155:
                        raise ValueError('원본 +155mm 열림 상태에서 서랍 영역을 다시 지정하세요.')
                    if any(s.get('serial') != report['serial'] or s.get('transform_id') != transform_id(geometry_settings) for s in surfaces.values()):
                        raise ValueError('작업 영역의 카메라·보정값이 현재와 다릅니다.')
                    error=validate_camera_checks(checks,geometry_settings,report['serial'])
                    report['cv_status']=dict(ready=True,reason=f'기준점 최대 오차 {error*1000:.2f}mm / CV 목표 요청 대기')
                except Exception as exc:
                    report['cv_status']=dict(ready=False,reason='최초 CV 설정 필요: '+str(exc))
                intr=depth_frame.profile.as_video_stream_profile().intrinsics
                matched=None
                if args.robot_poses is not None and history and history.get('samples'):
                    stamp=report['camera_frame_timestamp_ms']/1000
                    matched=min(history['samples'],key=lambda p:abs(p['received_at_unix']-stamp))
                    if abs(matched['received_at_unix']-stamp)>.25:
                        matched=None
                packet_data=dict(depth_m=depth,color_bgr=image,
                    masks=np.stack(masks) if masks else np.empty((0, *depth.shape),np.uint8),
                    report_json=json.dumps(report),pose_json=json.dumps(matched),
                    intrinsics_json=json.dumps(dict(width=intr.width,height=intr.height,
                        fx=intr.fx,fy=intr.fy,ppx=intr.ppx,ppy=intr.ppy,model=str(intr.model),coeffs=list(intr.coeffs))))
                request_path=args.output/'cv_request.json'
                if request_path.is_file():
                    request={}
                    try:
                        from cv_grasp_bridge import estimate
                        request=json.loads(request_path.read_text())
                        if not 0 <= time.time()-request['requested_at'] <= 12:
                            raise ValueError('현재 CV 요청의 유효 시간이 지났습니다.')
                        workspace=json.loads((args.output/'cv_surfaces.json').read_text())
                        checks=json.loads((args.output/'camera_checks.json').read_text())
                        answer=estimate(packet_data,geometry_settings,workspace,checks,request)
                        report['cv_target']=answer
                    except Exception as exc:
                        answer=dict(request_id=request.get('request_id') if 'request' in locals() else None,
                                    error=str(exc),created_at_unix=time.time())
                    answer_path=args.output/'.cv_response.tmp.json'
                    answer_path.write_text(json.dumps(answer,ensure_ascii=False,allow_nan=False)+'\n')
                    answer_path.replace(args.output/'cv_response.json')
            if args.output is not None and time.monotonic()-last_saved >= .5:
                packet=args.output/'.latest_rgbd.tmp.npz'
                np.savez_compressed(packet,**packet_data)
                packet.replace(args.output/'latest_rgbd.npz')
                temporary = args.output / '.latest_prediction.tmp.jpg'
                if not cv2.imwrite(str(temporary), overlay):
                    raise OSError('Failed to save camera preview')
                temporary.replace(args.output/'latest_prediction.jpg')
                temporary = args.output / '.latest_status.tmp.json'
                temporary.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
                temporary.replace(args.output/'latest_status.json')
                last_saved = time.monotonic()
                runtime.update('running', '실제 D435i 영상 수신 중', frame=index, serial=device['serial'])
            if index == 0:
                print('실제 D435i 영상 수신 시작. 카메라 창은 로봇 명령을 보내지 않습니다.',flush=True)
            publish(('frame', cv2.cvtColor(overlay, cv2.COLOR_BGR2RGB), report))
            index += 1
    except Exception as exc:
        if not stop.is_set():
            message = camera_error_message(exc)
            try:
                runtime.update('error', message)
            except OSError as log_error:
                print('카메라 오류 상태 파일 저장 실패: ' + str(log_error), flush=True)
            publish(('error', message))
            print('카메라 오류: ' + message, flush=True)
    finally:
        if started:
            pipeline.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial')
    parser.add_argument('--label', default='car_key', choices=('candy_can','car_key','ear_phone_case','lip_balm'))
    parser.add_argument('--conf', type=float, default=.7)
    parser.add_argument('--depth-min', type=float, default=.1)
    parser.add_argument('--depth-max', type=float, default=1.)
    parser.add_argument('--display-check', action='store_true', help='Check display only, without camera access')
    parser.add_argument('--output', type=Path, help='Latest preview and observation JSON, never robot goals')
    parser.add_argument('--robot-poses',type=Path,help='Read-only actual monitoring history')
    args = parser.parse_args()
    if not 0 < args.conf <= 1 or not 0 < args.depth_min < args.depth_max:
        parser.error('Invalid confidence or depth range')
    from PIL import Image, ImageTk
    root = None
    try:
        root = tk.Tk()
        family = configure_korean_fonts(root)
    except (tk.TclError, RuntimeError) as exc:
        if root is not None:
            root.destroy()
        print('카메라 창 준비 실패: ' + str(exc), file=sys.stderr, flush=True)
        return 2
    root.title('Lockerbot - 소지품 CV 카메라')
    root.minsize(660, 650)
    label_names={'car_key':'차 키','candy_can':'사탕통','ear_phone_case':'이어폰 케이스','lip_balm':'립밤'}
    ttk.Label(root, text='RealSense / '+label_names[args.label], font=(family,16)).pack(pady=8)
    ttk.Label(root, text='인식·깊이 미리보기 / 실제 로봇 이동은 단계 실행 터미널에서 요청합니다.').pack()
    canvas = ttk.Label(root)
    canvas.pack(padx=10, pady=10)
    status = tk.StringVar(value='카메라와 학습 모델을 시작하고 있습니다.')
    ttk.Label(root, textvariable=status, wraplength=640, justify='left').pack(padx=10)
    if args.display_check:
        sample = Image.new('RGB', (640,480), '#263447')
        canvas.image = ImageTk.PhotoImage(sample)
        canvas.configure(image=canvas.image)
        status.set('화면 표시 검사 / 카메라·로봇에 연결하지 않습니다.')
        root.update()
        print('한국어 화면·ImageTk 표시 검사 통과. 카메라·로봇 연결 없음.',flush=True)
        root.destroy()
        return 0
    runtime = CameraRuntime(args.output)
    runtime.update('starting', '카메라 장치와 학습 모델을 확인 중입니다.')
    stop, messages = threading.Event(), queue.Queue(maxsize=1)
    worker = threading.Thread(target=capture, args=(args,messages,stop,runtime), daemon=False)
    closing = False

    def close():
        nonlocal closing
        if closing:
            return
        closing = True
        stop.set()
        runtime.update('closing', '카메라 종료 대기 중')
        status.set('카메라를 종료하고 있습니다.')

        def finish():
            if worker.is_alive():
                root.after(100, finish)
            else:
                worker.join()
                root.destroy()
        finish()

    def refresh():
        if closing:
            return
        try:
            message = messages.get_nowait()
            if message[0] == 'status':
                status.set(message[1])
            elif message[0] == 'error':
                status.set('카메라 오류: '+message[1])
            else:
                _, rgb, report = message
                canvas.image = ImageTk.PhotoImage(Image.fromarray(rgb))
                canvas.configure(image=canvas.image)
                lines = ['영상 '+str(report['frame'])+' / 카메라 광학 좌표 [mm]']
                if report['ambiguous']:
                    lines.append('여러 물품 검출 / 단계 실행 시 선택 영역 안의 단일 물품만 사용')
                if not report['detections']:
                    lines.append(label_names[args.label]+' 검출 없음')
                for d in report['detections']:
                    line = '%s 검출 점수=%.3f' % (label_names[d['label']],d['confidence'])
                    if d['depth_valid']:
                        line += ' / XYZ [mm] = '+', '.join('%.1f'%(v*1000) for v in d['xyz_camera_m'])
                    else:
                        line += ' / 유효한 깊이 없음'
                    lines.append(line)
                geometry=report.get('geometry',{})
                if geometry.get('xyz_base_m') is not None:
                    prefix=('BASE 추정 / hand-eye 보정 [mm]' if geometry.get('calibration_confirmed')
                            else '미확인 BASE 추정 [mm]')
                    lines.append(prefix+': '+', '.join('%.1f'%(v*1000) for v in geometry['xyz_base_m']))
                if geometry.get('actual_tcp_offset_flange_m') is not None:
                    lines.append('실제 grip 오프셋 [mm]: '+', '.join('%.1f'%(v*1000) for v in geometry['actual_tcp_offset_flange_m']))
                if geometry.get('robot_state') is not None:
                    lines.append('로봇 상태: '+str(geometry['robot_state'])+
                                 (' (SAFE_OFF2)' if geometry['robot_state']==10 else ''))
                if report.get('cv_status'):
                    lines.append(report['cv_status']['reason'])
                elif geometry.get('reason'):
                    lines.append(geometry['reason'])
                if report.get('cv_target'):
                    lines.append('최신 CV 목표 [mm·ZYZ]: '+', '.join(f'{v:.1f}' for v in report['cv_target']['target_mm_zyz_deg']))
                status.set('\n'.join(lines))
        except queue.Empty:
            pass
        root.after(50, refresh)

    ttk.Button(root, text='카메라 닫기', command=close).pack(pady=10)
    root.protocol('WM_DELETE_WINDOW', close)
    signal.signal(signal.SIGINT, lambda *_: close())
    signal.signal(signal.SIGTERM, lambda *_: close())
    worker.start()
    root.after(50, refresh)
    root.mainloop()
    stop.set()
    worker.join()
    runtime.update('closed', '카메라 창 종료')
    return 1 if runtime.failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
