"""현장 입력을 한 번에 검증한다. 입력 파일만으로 실행을 허용하지 않는다."""
import copy
import math

INPUT_KEYS = ('workspace_mm','clearance_mm','finger_axis_tool_deg','car_key_tcp_above_bottom_mm',
              'drawer_mode','drawer_level','joint_speed_deg_s','joint_acceleration_deg_s2')


def input_issues(config):
    issues = []
    def number(key, low, high):
        value = config.get(key)
        if type(value) not in (int,float) or not math.isfinite(value) or not low <= value <= high:
            issues.append(dict(항목=key, 필요한값=f'{low}~{high} 사이의 실측·확인한 숫자'))
    number('clearance_mm',1,300)
    number('finger_axis_tool_deg',-180,180)
    number('car_key_tcp_above_bottom_mm',3,35)
    number('joint_speed_deg_s',1,30)
    number('joint_acceleration_deg_s2',1,60)
    bounds = config.get('workspace_mm')
    if (not isinstance(bounds,list) or len(bounds)!=2 or
        any(not isinstance(row,list) or len(row)!=3 for row in bounds) or
        any(type(v) not in (int,float) or not math.isfinite(v) for row in bounds for v in row) or
        any(a>=b for a,b in zip(bounds[0],bounds[1]))):
        issues.append(dict(항목='workspace_mm',필요한값='BASE 최소 [X,Y,Z], 최대 [X,Y,Z] (mm)'))
    if config.get('drawer_mode','manual') not in ('manual','recorded'):
        issues.append(dict(항목='drawer_mode',필요한값='manual(수동 10초) 또는 recorded(원본 자동)'))
    if type(config.get('drawer_level',1)) is not int or config.get('drawer_level',1) not in (1,2):
        issues.append(dict(항목='drawer_level',필요한값='서랍 층 1 또는 2'))
    return issues


def apply_inputs(config, supplied):
    if not isinstance(supplied,dict):
        raise ValueError('현장 입력 파일은 JSON 객체여야 합니다.')
    unknown = set(supplied)-set(INPUT_KEYS)
    if unknown:
        raise ValueError('현장 입력 파일에 허용하지 않은 항목: '+', '.join(sorted(unknown)))
    result = copy.deepcopy(config)
    result.update(supplied)
    result['execution_enabled'] = result['profile_confirmed'] = False
    issues = input_issues(result)
    if issues:
        raise ValueError('현장 입력 미완료: '+str(issues))
    return result


def readiness(config, state, cv):
    issues = input_issues(config)
    for name in ('park','transit','drawer_view'):
        if config.get('points',{}).get(name) is None:
            issues.append(dict(항목=name,필요한값='펜던트의 BASE grip 관측 자세'))
    if not config.get('profile_confirmed') or not config.get('execution_enabled'):
        issues.append(dict(항목='현장 프리셋·실행 설정',필요한값='configure에서 현장 값 확인'))
    directory = getattr(cv,'directory',None)
    missing = []
    if directory is not None:
        for filename,label in (('cv_surfaces.json','트레이·열린 서랍 바닥 영역'),
                               ('camera_checks.json','독립 기준점 3개 카메라 검증')):
            if not (directory/filename).is_file():
                missing.append(dict(항목=label,필요한값=filename+' 생성 필요'))
    if missing:
        issues.extend(missing)
    else:
        try:
            cv.readiness()
        except (OSError,ValueError,KeyError,TypeError) as exc:
            issues.append(dict(항목='카메라·작업 영역 검증',필요한값=str(exc)))
    if state['stage']=='unknown' or state['stage'].startswith('in_progress_'):
        issues.append(dict(항목='실행 기록 미확정',필요한값='현장 확인 필요. 자동 재시작 금지'))
    return dict(현재단계=state['stage'],누락항목=issues,파일준비완료=not issues,
                장비연결확인=False, 안내='파일 검사만 수행. 실제 연결 후 inspect·commission·prepare 필요')
