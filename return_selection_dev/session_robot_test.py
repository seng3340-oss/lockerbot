#!/usr/bin/env python3
"""연결·인식 / 수납 / 반환 / 종료를 터미널 명령으로 구분한다."""
import argparse
from collections import deque
from contextlib import contextmanager
from dataclasses import replace
import fcntl
import hashlib
import json
import math
import signal
from pathlib import Path
import sys
import threading
import time
import uuid

sys.dont_write_bytecode = True
from lockerbot_return_selection.doosan_driver import DoosanRG2Backend, OnRobotSample, load_driver_settings
from lockerbot_return_selection.robot_connection import ConnectionPolicy, Workspace
from lockerbot_return_selection.session_trial import POINTS, VIEW_POINTS, TrialSession, atomic_json, commands_for, command_rows, teaching_for
from lockerbot_return_selection.session_cv import CVProvider, CVTrialSession, target_pose
from lockerbot_return_selection.teaching_conversion import teaching_entry_from_dsr
from lockerbot_return_selection.controller_checks import ControllerChecks, SERVICES
from lockerbot_return_selection.workcell_setup import apply_inputs, input_issues, readiness

ROOT = Path(__file__).resolve().parent


def confirm(kind, details):
    labels = {'REVIEW_SESSION_PATH': '표시된 전체 직선 경로·자세·여유높이를 펜던트에서 검토한 후 실행',
              'DRAWER_OPEN_DONE': '서랍을 원본 +155mm 명령 위치까지 열고 손을 뺐는지 확인',
              'DRAWER_CLOSED_DONE': '서랍을 닫고 손을 뺐는지 확인',
              'ITEM_AT_DESTINATION': '목적지에 같은 물품이 있는지 확인',
              'SETTINGS': '현장 설정 확인',
              'REVIEW_RECORDED_DRAWER':'원본 서랍 동작과 CV 연결 경로 전체 확인',
              'DRAWER_INITIAL_CLOSED':'서랍 초기 닫힘·빈 그리퍼 상태 확인'}
    print('\n' + labels.get(kind, kind), flush=True)
    print(json.dumps(details, ensure_ascii=False, indent=2), flush=True)
    return input('완료했으면 확인, 중단하려면 아니오: ').strip() == '확인'


def default_config():
    return dict(mode='cv', label='car_key', execution_enabled=False, namespace='/dsr01/dsr_controller2', robot_ip='192.168.1.100',
                compute_box_ip='192.168.1.1', points={key: None for key in VIEW_POINTS},
                workspace_mm=None, clearance_mm=None, speed_mm_s=30., acceleration_mm_s2=60.,
                command_timeout_seconds=60., fingertip_offset_mm=0., finger_axis_tool_deg=None, profile_confirmed=False,
                car_key_tcp_above_bottom_mm=None, drawer_mode='manual', drawer_level=1,
                joint_speed_deg_s=10.,joint_acceleration_deg_s2=20.)


def build_settings(config):
    return replace(load_driver_settings(ROOT / 'doosan_driver.json'), enabled=config['execution_enabled'],
        namespace=config['namespace'], base_frame='dr_base', tcp_frame='grip', tcp_name='grip', base_is_dr_base=True,
        velocity=(config['speed_mm_s'], 20.), acceleration=(config['acceleration_mm_s2'], 40.),
        position_tolerance_m=.003, orientation_tolerance_deg=2., gripper_enabled=True,
        force_limit_confirmed=config['profile_confirmed'], feedback_source='onrobot',
        close_command='150', command_source='control_box_do', open_do=2, close_do=1, pulse_seconds=.5,
        digital_profile_confirmed=config['profile_confirmed'], digital_close_command='150',
        open_width_mm=80., width_tolerance_mm=3.)


def build_policy(config):
    bounds = config['workspace_mm']
    return ConnectionPolicy(config['execution_enabled'], Workspace('dr_base',
        tuple(v / 1000 for v in bounds[0]) if bounds else None,
        tuple(v / 1000 for v in bounds[1]) if bounds else None, bounds is not None))


def validate_config(config):
    for key in ('speed_mm_s', 'acceleration_mm_s2', 'command_timeout_seconds'):
        value = config[key]
        limit = {'speed_mm_s': 100, 'acceleration_mm_s2': 200, 'command_timeout_seconds': 300}[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= limit:
            raise ValueError(f'{key}: 0 초과~{limit}의 유한한 값이 필요합니다.')
    teaching = teaching_for(config)
    settings, policy = build_settings(config), build_policy(config)
    settings.require_ready(teaching, policy, gripper=True)
    if config.get('mode') == 'cv':
        issues = input_issues(config)
        if issues:
            raise ValueError('현장 입력 미완료: '+str(issues))
        if config.get('drawer_level',1) != 1:
            raise ValueError('현재 단일 물품 CV 시험은 1층 서랍만 사용합니다. 2층은 별도 관측 영역 연결이 필요합니다.')
        axis = config.get('finger_axis_tool_deg')
        if type(axis) not in (int,float) or not math.isfinite(axis) or not -180 <= axis <= 180:
            raise ValueError('실제 그리퍼 개폐 방향을 grip 툴 좌표 기준 각도로 확인하세요. X=0도, Y=90도입니다.')
        policy.workspace.validate(teaching, teaching.require(tuple(VIEW_POINTS)))
        if type(config['clearance_mm']) not in (int,float) or not 0 < config['clearance_mm'] <= 300:
            raise ValueError('실측한 여유높이 0 초과~300mm가 필요합니다.')
    else:
        for operation in ('store', 'return'):
            commands = commands_for(config, operation)
            policy.workspace.validate(teaching, tuple(c.pose for c in commands if c.pose))
    return teaching, settings, policy


class ReadOnlyGripper:
    """기존 DO 명령의 실제 폭·상태만 읽는다. Modbus 쓰기 API는 호출하지 않는다."""
    def __init__(self, config):
        self.config, self.client = config, None

    def read(self, since, timeout):
        deadline = time.monotonic() + timeout
        if self.client is None:
            import pymodbus
            if pymodbus.__version__ != '3.16.2':
                raise ValueError('Docker의 PyModbus 3.16.2가 필요합니다.')
            from pymodbus.client import ModbusTcpClient
            self.client = ModbusTcpClient(self.config['compute_box_ip'], port=502, timeout=min(timeout, .5), retries=0)
            if not self.client.connect():
                raise OSError('Compute Box 상태 읽기 연결 실패')
        budget = min(.5, deadline - time.monotonic())
        if budget <= 0:
            raise TimeoutError('RG2 상태 읽기 제한 시간 초과')
        self.client.comm_params.timeout_connect = budget
        self.client.transaction.comm_params.timeout_connect = budget
        if self.client.socket is not None:
            self.client.socket.settimeout(budget)
        result = self.client.read_holding_registers(address=258, count=18, device_id=65)
        if time.monotonic() > deadline:
            raise TimeoutError('RG2 상태 읽기 제한 시간 초과')
        if result is None or result.isError() or result.dev_id != 65 or result.function_code != 3:
            raise OSError('RG2 상태 읽기 응답 오류')
        values = result.registers
        if len(values) != 18 or any(type(v) is not int or not 0 <= v <= 65535 for v in values):
            raise ValueError('RG2 상태 레지스터 형식 오류')
        offset = values[0] - 65536 if values[0] >= 32768 else values[0]
        if (values[10] & ~3 or values[9] > 1100 or values[17] > 1100 or
                not math.isclose(offset / 10, self.config['fingertip_offset_mm'], abs_tol=1e-9)):
            raise ValueError('RG2 안전 상태·폭·손끝 오프셋을 확인하세요.')
        return OnRobotSample(values[17] / 10, values[9] / 10, offset / 10, values[10], time.monotonic())

    def close(self):
        if self.client is not None:
            self.client.close()


@contextmanager
def robot(config):
    # 이 함수는 명시적인 장비 조회/실행 명령에서만 진입한다.
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from lockerbot_return_selection.ros_driver_transport import _RosServiceTransport, driver_service_types
    from lockerbot_return_selection.ros_executor_lifecycle import create_draining_executor
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('staged_belongings_trial_' + uuid.uuid4().hex[:8], context=context)
    transport = executor = thread = None
    reader = ReadOnlyGripper(config)
    try:
        settings = build_settings(config)
        transport = _RosServiceTransport(node, settings, driver_service_types(gripper=False, digital_output=True),
                                         ReentrantCallbackGroup(), use_ros_gripper=False)
        from dsr_msgs2.srv import GetCurrentToolFlangePosx
        transport.types['get_flange_pose'] = GetCurrentToolFlangePosx
        transport.clients['get_flange_pose'] = node.create_client(GetCurrentToolFlangePosx,
            settings.namespace + '/aux_control/get_current_tool_flange_posx', callback_group=ReentrantCallbackGroup())
        from dsr_msgs2 import srv
        for key, (typename, suffix) in SERVICES.items():
            transport.types[key] = getattr(srv,typename)
            transport.clients[key] = node.create_client(transport.types[key], settings.namespace+'/'+suffix,
                                                       callback_group=ReentrantCallbackGroup())
        # ROS 그리퍼 명령 서버를 중복 실행하지 않는다. DO가 유일한 명령 경로다.
        transport.gripper_status = reader.read
        driver = DoosanRG2Backend(teaching_for(config), build_policy(config), settings, transport=transport)
        driver.controller_checks = ControllerChecks(driver)
        executor = create_draining_executor(num_threads=4, context=context)
        executor.add_node(node)
        errors = []
        def spin():
            try:
                executor.spin()
            except BaseException as exc:
                errors.append(exc)
        thread = threading.Thread(target=spin)
        thread.start()
        yield driver
        if errors:
            raise RuntimeError('ROS 콜백 처리 실패: ' + repr(errors))
    finally:
        if executor is not None:
            while not executor.shutdown(timeout_sec=5.):
                print('ROS 콜백 종료 대기 중', flush=True)
            if thread is not None:
                thread.join()
        reader.close()
        if transport is not None:
            transport.close()
        node.destroy_node()
        context.shutdown()


def current_status(driver, *, gripper=False):
    deadline = driver.clock() + 5
    result = dict(tcp=driver._call('get_current_tcp', {}, deadline).info,
                  robot_state=driver._call('get_robot_state', {}, deadline).robot_state,
                  motion=driver._call('check_motion', {}, deadline).status,
                  tcp_base_mm_zyz_deg=[float(v) for v in driver._call('get_current_pose', {'space_type': 1}, deadline).pos])
    if gripper:
        sample = driver._sample(driver.clock(), deadline)
        result['gripper'] = dict(width_mm=sample.width_mm, busy=sample.busy, grip=sample.grip_detected)
    return result


def configure(config, supplied=None):
    def numbers(prompt, count, default=None):
        raw = input(prompt).strip()
        values = default if not raw and default is not None else [float(v) for v in raw.replace(',', ' ').split()]
        if len(values) != count or not all(math.isfinite(v) for v in values):
            raise ValueError(f'유한한 숫자 {count}개를 입력하세요.')
        return values
    if supplied is not None:
        config.update(apply_inputs(config,supplied))
    else:
        config['clearance_mm'] = numbers('물품 위쪽 접근·퇴각 여유높이 (mm): ', 1)[0]
    suggested = None
    if config.get('mode') == 'cv':
        path = ROOT / 'cv_realsense_test/output/window/cv_surfaces.json'
        if path.is_file() and all(config['points'].values()):
            surfaces = json.loads(path.read_text())
            points = [value[:3] for value in config['points'].values()]
            for s in surfaces.values():
                for x in (0, s['width_m']):
                    for y in (0, s['depth_m']):
                        p = [(s['origin_m'][i] + x*s['x_axis'][i] + y*s['y_axis'][i])*1000 for i in range(3)]
                        points.extend((p, [p[0], p[1], p[2]+max(80, config['clearance_mm'])+50]))
            suggested = [[math.floor((min(p[i] for p in points)-10)/10)*10 for i in range(3)],
                         [math.ceil((max(p[i] for p in points)+10)/10)*10 for i in range(3)]]
            print('실제 관측 영역·관측 자세에서 계산한 허용 범위 후보(mm):', suggested)
            print('이는 장애물·로봇 자체 충돌 검사가 아닙니다. 현장에서 검토한 뒤 Enter로 사용하거나 다른 세 값을 입력하세요.')
    if supplied is None:
        config['workspace_mm'] = [numbers('확인한 BASE 작업 범위 최소 X Y Z (mm): ', 3, suggested[0] if suggested else None),
                                  numbers('확인한 BASE 작업 범위 최대 X Y Z (mm): ', 3, suggested[1] if suggested else None)]
    if config.get('mode') == 'cv' and supplied is None:
        config['finger_axis_tool_deg'] = numbers('그리퍼 개폐 방향의 grip 툴 XY 각도 (X방향=0, Y방향=90도): ', 1)[0]
        config['car_key_tcp_above_bottom_mm'] = numbers('수직으로 차 키를 정상 파지했을 때 grip TCP가 물품 최저점보다 높은 거리 (mm, 3~35): ',1)[0]
        config.setdefault('joint_speed_deg_s',10.)
        config.setdefault('joint_acceleration_deg_s2',20.)
    if not confirm('SETTINGS', {'TCP': 'grip, [0,0,250,0,0,0]', '명령': 'DO1 닫기 / DO2 열기',
            'Compute Box 프리셋': '닫힘 15mm·40N / 열림 80mm·40N',
            '주의': '파지력은 프리셋 목표값입니다. 위 값이 현재 장비 설정과 일치하는지 확인하세요.',
            '속도': '30mm/s, 회전 20deg/s', '좌표': config['points'], '작업범위': config['workspace_mm'],
            '그리퍼 개폐 축 각도': config.get('finger_axis_tool_deg'),
            '여유높이_mm': config['clearance_mm'], '차키_TCP와물품바닥차이_mm':config.get('car_key_tcp_above_bottom_mm'),
            '서랍모드':config.get('drawer_mode','manual'), '원본서랍이동_mm':155}):
        raise ValueError('현장 설정 확인을 완료하지 않았습니다.')
    config['profile_confirmed'] = config['execution_enabled'] = True
    validate_config(config)


def parse_pendant_pose(text):
    values = [float(value) for value in text.replace(',', ' ').split()]
    teaching_entry_from_dsr(values, space='task', mode='absolute', reference='base', taught=True)
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('init', 'check', 'inspect', 'watch', 'capture', 'teach', 'configure',
                                           'prepare', 'plan', 'store', 'return', 'finish', 'ready', 'commission'))
    parser.add_argument('point', nargs='?', choices=tuple(POINTS) + ('drawer_view',))
    parser.add_argument('--run-dir', type=Path, default=ROOT / 'transfer_runs/staged-cv-trial')
    parser.add_argument('--profile', type=Path, help='init 전용: 교시·장비 설정을 읽되 실행 허용은 초기화')
    parser.add_argument('--inputs',type=Path,help='configure 전용: station_profiles/workcell_inputs.example.json 형식')
    args = parser.parse_args()
    if args.inputs is not None and args.command != 'configure':
        raise ValueError('--inputs는 configure에서만 사용하세요.')
    folder = args.run_dir.resolve()
    config_path, state_path = folder / 'session_config.json', folder / 'session_state.json'
    if args.command == 'init':
        config = default_config()
        if args.profile is not None:
            imported = json.loads(args.profile.read_text())
            for key in ('label', 'namespace', 'robot_ip', 'compute_box_ip', 'points', 'point_sources',
                        'fingertip_offset_mm', 'finger_axis_tool_deg'):
                if key in imported:
                    config[key] = imported[key]
            if set(config['points']) != set(VIEW_POINTS):
                raise ValueError('CV 관측 자세 park/transit/drawer_view가 있는 프로필이 필요합니다.')
            teaching_for(config).require(tuple(VIEW_POINTS))
        folder.mkdir(parents=True, exist_ok=False)
        atomic_json(config_path, config)
        atomic_json(state_path, dict(session_id='trial-' + uuid.uuid4().hex, stage='setup'))
        print('새 시험 기록 생성:', folder)
        return 0
    if not config_path.is_file() or not state_path.is_file():
        raise ValueError('먼저 init으로 시험 폴더를 생성하세요.')
    config = {**default_config(), **json.loads(config_path.read_text())}
    state = json.loads(state_path.read_text())
    cv = CVProvider(ROOT / 'cv_realsense_test/output/window', ROOT / 'cv_realsense_test/camera_robot_geometry.json')
    cv_mode = config.get('mode') == 'cv'
    if args.command == 'ready':
        report = readiness(config,state,cv)
        try:
            validate_config(config)
        except (ValueError,RuntimeError) as exc:
            report['누락항목'].append(dict(항목='실행 설정 종합 검사',필요한값=str(exc)))
            report['파일준비완료']=False
        print(json.dumps(report,ensure_ascii=False,indent=2))
        return 0 if report['파일준비완료'] else 1
    if args.command in ('prepare', 'store', 'return') and not cv_mode:
        raise ValueError('이전 고정 좌표 시험은 사용하지 않습니다. 새 CV 시험 폴더에서 init부터 진행하세요.')
    if args.command == 'check':
        try:
            validate_config(config)
            issue = None
        except (ValueError, RuntimeError) as exc:
            issue = str(exc)
        if cv_mode:
            try:
                cv.readiness()
            except (OSError, ValueError, KeyError, TypeError) as exc:
                issue = (issue + ' / ' if issue else '') + 'CV 준비 미완료: ' + str(exc)
        if state['stage'] == 'unknown' or state['stage'].startswith('in_progress_'):
            issue = '이전 단계가 미확정입니다. 현장 확인 없이 재실행하지 않습니다.'
        next_command = {'setup': 'configure / prepare', 'prepared': 'store', 'stored': 'return',
                        'returned': 'finish', 'complete': '종료 완료'}.get(state['stage'], '현장 확인 필요')
        print(json.dumps(dict(stage=state['stage'], ready=issue is None, issue=issue,
                             mode=config.get('mode', 'fixed'),
                             missing_points=[key for key, value in config['points'].items() if value is None],
                             next_command=next_command, robot_connected=False, run_dir=str(folder)), ensure_ascii=False, indent=2))
        return 0 if issue is None else 1
    if args.command == 'plan':
        validate_config(config)
        if cv_mode:
            print('CV 모드: 물품 집기·빈 적치 위치는 실행 시 최신 영상으로 계산합니다. 고정 물품 좌표는 없습니다.')
            print(json.dumps(config['points'], ensure_ascii=False, indent=2))
            if config.get('drawer_mode')=='recorded':
                from lockerbot_return_selection.recorded_drawer_runtime import program
                print(json.dumps({'서랍열기':program(config,True),'서랍닫기':program(config,False)},ensure_ascii=False,indent=2))
            print('CV 작업 영역·기준점 확인:', cv.readiness())
            return 0
        for operation in ('store', 'return'):
            print(operation, json.dumps(command_rows(commands_for(config, operation)), ensure_ascii=False, indent=2))
        return 0
    if args.command in ('teach', 'configure', 'store', 'return') and not sys.stdin.isatty():
        raise ValueError('현장 확인을 입력할 수 있는 터미널에서 실행하세요.')
    # 모니터는 읽기 전용 ROS 조회만 하며 명령 실행 잠금을 점유하지 않는다.
    lock_path = folder.parent / ('.staged_pose_monitor.lock' if args.command == 'watch' else '.staged_robot_execution.lock')
    with lock_path.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        state = json.loads(state_path.read_text())
        if args.command in ('capture', 'teach', 'configure') and state['stage'] != 'setup':
            raise ValueError('준비 완료 후 좌표·설정은 수정할 수 없습니다. 독립된 새 시험 폴더를 사용하세요.')
        if args.command == 'teach':
            if not cv_mode or args.point not in VIEW_POINTS:
                raise ValueError('teach park / transit / drawer_view로 관측·이동 자세만 기록하세요.')
            print('PC 드라이버를 종료하고 펜던트 제어권·수동 모드에서 교시한 표시값을 기록합니다.')
            print('펜던트의 활성 TCP=grip, 기준=BASE, 작업 좌표(mm·ZYZ 각도)를 확인하세요.')
            values = parse_pendant_pose(input('X Y Z A B C 여섯 값을 공백으로 구분해 입력: '))
            config['points'][args.point] = values
            config.setdefault('point_sources', {})[args.point] = 'operator_pendant_BASE_grip'
            atomic_json(config_path, config)
            trial = TrialSession(folder, config, None, confirm)
            trial.log('POINT_ENTERED', VIEW_POINTS[args.point] + ' 펜던트 표시값 기록. 장비 자동 조회·이동 없음.',
                      point=args.point, pose_mm_zyz_deg=values, source='operator_pendant_BASE_grip')
            return 0
        if args.command == 'configure':
            configure(config,json.loads(args.inputs.read_text()) if args.inputs else None)
            atomic_json(config_path, config)
            print('설정 저장 완료. 대기 위치에서 PC 제어로 연결한 뒤 prepare를 실행하세요.')
            return 0
        if args.command in ('prepare', 'store', 'return', 'finish'):
            validate_config(config)
        digest = hashlib.sha256(config_path.read_bytes()).hexdigest()
        if args.command in ('store', 'return', 'finish') and state.get('config_sha256') != digest:
            raise ValueError('준비 이후 시험 설정이 변경됐습니다. 자동 재실행하지 않습니다.')
        with robot(config) as driver:
            trial = CVTrialSession(folder, config, driver, confirm, cv=cv) if cv_mode else TrialSession(folder, config, driver, confirm)
            if args.command == 'commission':
                q,tcp = driver.controller_checks.snapshot()
                from lockerbot_return_selection.recorded_drawer_runtime import recording
                rows = []
                for step in recording():
                    if step['kind']=='MOVE_JOINT_ABSOLUTE':
                        rows.append(dict(원본단계=step['number'],관절각=step['joint_deg'],
                                         실제제어기_BASE_grip=driver.controller_checks.fk(step['joint_deg'])))
                report = dict(로봇이동=False,DO출력=False,현재관절각=q,현재BASE_grip=tcp,
                              FK기준=driver.controller_checks.frame,원본관절FK=rows)
                atomic_json(folder/'commission_report.json',report)
                print(json.dumps(report,ensure_ascii=False,indent=2))
            elif args.command == 'watch':
                print('실제 자세 조회 서비스 발견을 기다립니다. 이동·그리퍼 요청은 보내지 않습니다.', flush=True)
                driver.transport.wait_for_services(('get_current_tcp', 'get_robot_state', 'check_motion',
                                                     'get_current_pose', 'get_flange_pose'), timeout=8.)
                samples = deque(maxlen=150)
                output = ROOT / 'terminal_runtime/output/robot_pose_history.json'
                last_print = 0.
                while True:
                    begin = time.time()
                    status = current_status(driver)
                    flange = driver._call('get_flange_pose', {'ref': 0}, driver.clock()+3).pos
                    state_after = driver._call('get_robot_state', {}, driver.clock()+3).robot_state
                    motion_after = driver._call('check_motion', {}, driver.clock()+3).status
                    end = time.time()
                    # 이동 중의 과거 자세를 정지 영상에 결합하지 않는다.
                    # 전체 조회 소요 시간과 영상 시각 차이를 검사한다.
                    if status['robot_state'] == state_after == 1 and status['motion'] == motion_after == 0 and end-begin <= .2:
                        samples.append(dict(source='actual_robot_monitoring', robot_motion_enabled=False,
                            tcp_name=status['tcp'], robot_state=1, motion_status=0, received_at_unix=(begin+end)/2,
                            query_duration_seconds=end-begin, tcp_pos_mm_zyz_deg=status['tcp_base_mm_zyz_deg'],
                            flange_pos_mm_zyz_deg=[float(v) for v in flange]))
                        atomic_json(output, dict(samples=list(samples), robot_motion_enabled=False))
                    else:
                        samples.clear()
                        atomic_json(output, dict(samples=[], robot_motion_enabled=False))
                    if end - last_print >= 1:
                        print(time.strftime('%H:%M:%S'), 'TCP/로봇상태/이동상태/BASE 자세:', json.dumps(status, ensure_ascii=False), flush=True)
                        last_print = end
                    time.sleep(.1)
            elif args.command == 'inspect':
                print(json.dumps(current_status(driver, gripper=True), ensure_ascii=False, indent=2))
            elif args.command == 'capture':
                if args.point is None:
                    raise ValueError('capture 다음에 park / transit / tray / drawer를 지정하세요.')
                if cv_mode and args.point not in VIEW_POINTS:
                    raise ValueError('CV 모드는 park / transit / drawer_view 관측 위치만 기록합니다. 물품 집기 좌표는 CV로 구합니다.')
                driver._ready(driver.clock() + 5)
                status = current_status(driver)
                config['points'][args.point] = status['tcp_base_mm_zyz_deg']
                # 현재 값의 형식은 저장 시점에 검사한다.
                teaching_for(config).require((args.point,))
                atomic_json(config_path, config)
                trial.log('POINT_CAPTURED', (VIEW_POINTS if cv_mode else POINTS)[args.point] + '의 실제 grip TCP 기록', point=args.point, status=status)
            elif args.command == 'prepare':
                if state['stage'] != 'setup':
                    raise ValueError('준비 단계는 새 시험에서 한 번만 실행하세요.')
                trial.verify_park()
                if cv_mode:
                    trial.state['cv_workspace_sha256'] = cv.readiness()
                    candidate = trial.observe('pick', 'tray')
                    candidate_pose = target_pose(candidate)
                    driver.policy.workspace.validate(driver.teaching,
                        (candidate_pose, trial.high(candidate_pose, 'tray')))
                    from lockerbot_return_selection.doosan_driver import DriverCommand
                    driver.controller_checks.commands((DriverCommand('MOVE_LINE',trial.high(candidate_pose,'tray')),
                                                       DriverCommand('MOVE_LINE',candidate_pose)))
                trial.state['config_sha256'] = digest
                trial.save('prepared')
                trial.log('PREPARED', '1단계 연결·기록 준비 완료. 다음은 store 명령입니다.', status=current_status(driver, gripper=True))
            elif args.command in ('store', 'return'):
                trial.execute(args.command)
            else:
                trial.finish()
    return 0


if __name__ == '__main__':
    def terminate(_signal, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print('사용자가 중단했습니다. 실제 정지 상태는 펜던트에서 확인하세요.', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print('단계 실행 중단:', exc, file=sys.stderr)
        raise SystemExit(1)
