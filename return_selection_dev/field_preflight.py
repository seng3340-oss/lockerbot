"""현장 정보와 로컬에서 확인 가능한 준비 상태를 정리한다."""
import os
from pathlib import Path
import subprocess


POINTS = {'park': '대기', 'transit': '경유', 'drawer_view': '서랍 관측'}


def docker_inventory():
    """이미지와 컨테이너 이름만 읽는다."""
    results = {}
    for kind, arguments, template in (
        ('images', ['image', 'ls'], '{{.Repository}}:{{.Tag}}'),
        ('containers', ['container', 'ls', '-a'], '{{.Names}}'),
    ):
        try:
            result = subprocess.run(['docker', *arguments, '--format', template],
                                    capture_output=True, text=True, timeout=4, check=True)
            results[kind] = set(result.stdout.splitlines())
        except (OSError, subprocess.SubprocessError):
            results[kind] = None
    return results


def inventory_status(name, inventory):
    if inventory is None:
        return '미확인'
    return '있음' if name in inventory else '누락'


def preflight_items(scope, config, cv_dir, readiness, inventory, card_verified):
    env = os.environ
    robot = config.get('robot_ip') or '192.168.1.100'
    compute_box = config.get('compute_box_ip') or '192.168.1.1'
    session_host = env.get('LOCKERBOT_ROBOT_IP') or '192.168.1.100'
    card_host = env.get('LOCKERBOT_CARD_ROBOT_IP') or '192.168.1.100'
    if scope == 'common':
        return [
            ('현장 확인', '장비 모델과 연결', '코드 기준은 두산 M0609, OnRobot RG2, RealSense입니다. 실물 모델명(전달받은 6090·351i), 카메라 장착 방향, 기존 TCP·보정과 같은 구성을 확인합니다.'),
            ('현장 확인', '장비 주소와 ROS 연결',
             f'수납·반환 설정은 로봇 {robot}, Compute Box {compute_box}, ROS {config.get("namespace") or "/dsr01/dsr_controller2"}입니다. '
             f'드라이버 시작에 쓰는 주소는 수납·반환 {session_host}, 카드 V5 {card_host}입니다. 현장 주소와 일치하는지 확인합니다.'),
            ('현장 확인', '제어권·대기 상태·센서 수신', '실기 드라이버를 하나만 시작하고, 두산 대기 상태와 RG2 실제 폭·파지 신호, RealSense RGB-D 수신을 각각 확인합니다. 카메라를 쓰는 프로그램도 한 번에 하나씩 실행합니다.'),
            ('현장 확인', '작업 순서와 작업자 확인', '첫 실행과 기록 대상을 정합니다. 수납·반환에서는 표시된 경로를 검토하고, 서랍을 조작한 뒤 손을 뺐는지 작업자가 확인합니다.'),
        ]
    if scope == 'trial':
        images = inventory.get('images')
        driver_image = env.get('LOCKERBOT_SESSION_IMAGE') or 'lockerbot-robot-terminal:jazzy-rs'
        camera_image = 'lockerbot-object-cv-window:cpu'
        points = config.get('points') if isinstance(config.get('points'), dict) else {}
        missing = [name for key, name in POINTS.items() if points.get(key) is None]
        configured = config.get('execution_enabled') is True and config.get('profile_confirmed') is True
        weights = cv_dir.parent.parent / 'assets/best.pt'
        items = [
            (inventory_status(driver_image, images), '수납·반환 드라이버 이미지', driver_image),
            (inventory_status(camera_image, images), '현장 CV 카메라 이미지', camera_image),
            ('누락' if missing else '있음', '대기·경유·서랍 관측 교시',
             ('누락된 자세는 ' + '·'.join(missing) + '입니다. ' if missing else '')
             + '펜던트의 BASE 기준 TCP grip에서 X Y Z A B C 실측값을 교시하거나 동일 장착에서 검증한 프로필을 사용할 수 있습니다.'),
            ('있음' if weights.is_file() else '누락', '현장 CV 물품 인식 모델',
             'assets/best.pt 파일을 확인합니다. 모델 일치 여부는 영상 창을 열 때 실행기가 검증합니다.'),
            ('있음' if (cv_dir / 'cv_surfaces.json').is_file() else '누락', '트레이·서랍 바닥 영역',
             '각 바닥 영역을 현장 영상에서 지정합니다. CV가 영역 안에서 물품 집기점과 놓을 후보를 계산합니다.'),
            ('있음' if (cv_dir / 'camera_checks.json').is_file() else '누락', '카메라→BASE 보정 검증',
             '현장에서 독립 측정한 기준점 3개로 확인합니다. 설정 파일이 있어도 준비 검사 결과를 확인합니다.'),
            ('있음' if configured else '누락', '작업 범위·그리퍼 설정 및 실행 허용',
             '사용할 BASE 작업 범위, 접근·퇴각 여유, 그리퍼 축 방향과 RG2 프리셋을 configure에서 확인합니다.'),
            ('현장 확인', '지원 대상과 이동 경로',
             f'시험 설정의 인식 라벨은 {config.get("label") or "car_key"}입니다. CV 목표에 접근하고 경유하는 경로와 여유는 현장에서 검토합니다.'),
        ]
        if readiness:
            issue = readiness.get('issue')
            if readiness.get('ready') is True:
                items.insert(0, ('통과', '실행기 준비 검사', '현재 시험 설정 검사 통과. 실기 연결과 센서 수신은 별도로 확인합니다.'))
            elif isinstance(issue, str) and issue:
                # 세부 파일명과 실측 항목은 아래에서 개별 표시한다.
                reasons = [reason.partition(': [Errno')[0] for reason in issue.split(' / ')]
                items.insert(0, ('차단', '실행기 준비 검사', ' · '.join(reasons)))
        return items
    if scope == 'card':
        container = env.get('LOCKERBOT_CARD_CONTAINER') or 'yolo-detection'
        runtime = env.get('LOCKERBOT_CARD_RUNTIME') or '/tmp/lockerbot-card-v5-check'
        setup = Path(env.get('LOCKERBOT_CARD_ROS_SETUP') or Path.home() / 'cobot2_ws/install/setup.bash').expanduser()
        info = f'기본 경로는 컨테이너 {container}의 {runtime}입니다.'
        return [
            (inventory_status(container, inventory.get('containers')), '카드 V5 컨테이너', container),
            ('있음' if setup.is_file() else '누락', '카드 V5 호스트 ROS 설정', str(setup)),
            ('통과' if card_verified is True else '차단' if card_verified is False else '미확인',
             '실행 파일·모델·ROS 타입', info + ' 카드 받기 화면의 실행 환경 확인으로 검사합니다.'),
            ('현장 확인', '카드 V5 저장 자세·hand-eye 보정', '대기·인사·카드 관측 자세와 현재 카메라 장착의 일치를 확인합니다. CV가 관측 영상에서 카드 집기점을 계산합니다.'),
            ('현장 확인', '실제 카드 파지', '현재 V5는 RG2 명령 응답과 집기·복귀를 표시합니다. 카드가 물렸는지는 작업자가 직접 확인해 결과를 기록합니다.'),
        ]
    if scope == 'measurements':
        return [
            ('현장 확인', 'RG2 장착 치수와 TCP',
             'Notion 실측표의 열림 전체 길이는 240 mm이고 수납·반환 안내는 232 mm를 기록합니다. 측정 시작점·개방 폭·실제 장착 팁 돌출량과 활성 TCP를 대조합니다.'),
            ('현장 확인', 'RG2 Modbus 폭·파지 신호',
             '실측표의 빈 그리퍼·카드·물품·손잡이 Width는 Docker 시험용 가정입니다. 빈 그리퍼와 카드 폭은 같은 파지력에서 반복 측정하고 Grip·Busy도 확인합니다.'),
            ('현장 확인', '카드 수납함 슬롯',
             '실측표의 입구 5 mm·내부 2 mm는 STL 단면입니다. 출력물의 입구·내부 폭, 삽입 깊이, 카드 노출 높이와 슬롯의 로봇 기준 위치를 확인합니다.'),
            ('현장 확인', '물품 치수와 작업 공간',
             '출입증 54 × 85 × 1 mm, 스테이지 250 × 250 mm가 실측표에 기록돼 있습니다. 서랍 손잡이의 유효 파지 길이와 상·하단 동일 여부, 현재 트레이·서랍 영역은 현장에서 확인합니다.'),
        ]
    return [
        ('현장 확인', '기록할 작업·물품·슬롯', '작업, 영상 소스, 대상 라벨과 초기 위치·방향 또는 슬롯을 정합니다. 작업 후 직접 확인한 결과와 실패 원인을 기록합니다.'),
        ('현장 확인', 'RGB-D와 ROS 동시 수신', '현장 CV 창 또는 카드 V5 카메라의 영상과, 같은 실행 환경의 관절·TCP·힘/토크·RG2 수신 여부를 확인합니다. 저장 후 누락 소스를 확인할 수 있습니다.'),
        ('수집 가능', '스테이지 파지·카드 수납함 적재', '데이터 수집에 연결돼 있습니다. 이 UI에서 자동 실행하려면 작업 위치·슬롯·접근 경로와 해당 실행기가 필요합니다.'),
    ]
