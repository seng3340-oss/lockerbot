"""호스트의 Docker·장치·화면과 기존 ROS 드라이버를 읽기 전용으로 진단한다."""
import json
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parent


def command(args, timeout=8):
    try:
        p = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        return dict(exit_code=p.returncode, output=(p.stdout+p.stderr).strip())
    except (OSError, subprocess.TimeoutExpired) as exc:
        return dict(exit_code=-1, output=str(exc))


def main():
    devices = []
    for path in Path('/sys/bus/usb/devices').glob('*/product'):
        name = path.read_text().strip()
        if 'realsense' in name.lower() or 'd435' in name.lower():
            devices.append(name)
    config_path = ROOT/'transfer_runs/staged-cv-trial/session_config.json'
    config = json.loads(config_path.read_text()) if config_path.is_file() else {}
    robot_ip = os.getenv('LOCKERBOT_ROBOT_IP', config.get('robot_ip', '192.168.1.100'))
    auth = Path(os.getenv('XAUTHORITY') or str(Path.home()/'.Xauthority'))
    running = command(['docker','inspect','--format','{{.State.Running}}','lockerbot_staged_driver'])
    active = running['exit_code'] == 0 and running['output'] == 'true'
    report = {'진단_범위': '환경·기존 드라이버 조회이며 실물 동작 준비 완료 판정은 아닙니다.',
              '실제_장비_제어_명령': False, '로봇_드라이버_시작': False,
              '실행중_로봇_드라이버': active, 'D435i_USB_목록': devices,
              '로봇_IP_경로': command(['ip','-4','route','get',robot_ip]),
              '화면': dict(DISPLAY=os.getenv('DISPLAY'), 인증파일존재=auth.is_file()),
              '호스트_한국어_글꼴': command(['fc-match','-f','%{family}\n','Noto Sans CJK KR']),
              'Docker': command(['docker','ps','--format','{{.Names}} {{.Image}}'])}
    camera_status = ROOT/'cv_realsense_test/output/window/camera_runtime_status.json'
    if camera_status.is_file():
        report['마지막_카메라_실행'] = json.loads(camera_status.read_text())
    if active:
        report['실제_ROS_읽기_진단'] = command(['docker','exec','-w','/opt/lockerbot/return_selection_dev',
            'lockerbot_staged_driver','/bin/bash','-c',
            'source /opt/lockerbot/setup.bash; '
            'if [[ -f /opt/lockerbot/robot_ws/install/setup.bash ]]; then source /opt/lockerbot/robot_ws/install/setup.bash; '
            'elif [[ -n "${LOCKERBOT_DSR_WS:-}" ]]; then source "$LOCKERBOT_DSR_WS/install/local_setup.bash"; fi; '
            'exec python3 terminal_runtime/probe_robot_services.py --namespace "$1"',
            'read-only-probe', config.get('namespace','/dsr01/dsr_controller2')], timeout=25)
    else:
        report['실제_ROS_읽기_진단'] = '생략: 드라이버가 실행 중이지 않습니다. 이 도구는 드라이버를 자동 시작하지 않습니다.'
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
