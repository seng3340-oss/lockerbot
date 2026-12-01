"""실제 카메라 실행 상태를 기록한다. 테스트 화면을 실영상으로 표시하지 않는다."""
import json
from pathlib import Path
import threading
import time
import uuid


def camera_error_message(error):
    raw = str(error)
    lower = raw.lower()
    if 'realsense가 없거나' in lower or 'no device' in lower:
        reason = 'D435i가 인식되지 않았습니다. USB 연결과 다른 카메라 프로그램의 점유 상태를 확인하세요.'
    elif 'permission' in lower or 'access denied' in lower:
        reason = '카메라 USB 장치 접근 권한을 확인해야 합니다.'
    elif 'frames didn' in lower or 'timeout' in lower:
        reason = '카메라 프레임을 받지 못했습니다. USB 연결·전원·다른 프로그램의 사용 여부를 확인하세요.'
    elif 'busy' in lower or 'resource temporarily' in lower:
        reason = '다른 프로그램이 카메라를 사용 중일 수 있습니다.'
    else:
        reason = '카메라 시작 또는 영상 처리에 실패했습니다.'
    return reason + '\n상세 오류: ' + raw


class CameraRuntime:
    def __init__(self, output):
        self.output = None if output is None else Path(output)
        self.session_id = uuid.uuid4().hex
        self.failed = False
        self.last_error = None
        self.lock = threading.Lock()

    def update(self, state, message, **details):
        if state not in ('starting', 'running', 'error', 'closing', 'closed'):
            raise ValueError('알 수 없는 카메라 상태')
        with self.lock:
            if state == 'error':
                self.failed, self.last_error = True, message
            value = dict(session_id=self.session_id, state=state, message=message,
                         updated_at_unix=time.time(), failed=self.failed, last_error=self.last_error,
                         camera_stream_live=state == 'running' and not self.failed,
                         robot_motion_enabled=False, **details)
            if self.output is not None:
                self.output.mkdir(parents=True, exist_ok=True)
                path = self.output / 'camera_runtime_status.json'
                temporary = path.with_suffix('.tmp.json')
                temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
                temporary.replace(path)
            return value
