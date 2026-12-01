"""안전 콜백을 저장소에 전달할 공통 로그 레코드로 변환한다."""
from dataclasses import asdict
from datetime import datetime, timezone
from uuid import uuid4


class SafetyLogCallbacks:
    """안전 잠금 인스턴스별로 생성하고 같은 콜백 객체를 공유한다.

    sink(record)는 호출자가 제공하는 저장 함수다. 파일이나 네트워크 연결은
    생성하지 않는다. 정지와 감시 기록은 같은 incident_id로 연결하며,
    매 기록의 event_id는 개별 전달 건을 식별한다. sink 오류는 호출자에게
    전달하고 기존 SafetyStop/MotionMonitor가 잠금을 유지하며 처리한다.
    """

    def __init__(self, sink):
        if not callable(sink):
            raise TypeError('로그 저장 콜백이 필요합니다.')
        self.sink = sink
        self.incident_id = str(uuid4())

    def _record(self, kind, result):
        self.sink({
            'schema_version': 1,
            'event_id': str(uuid4()),
            'incident_id': self.incident_id,
            'occurred_at': datetime.now(timezone.utc).isoformat(),
            'kind': kind,
            'payload': asdict(result),
        })

    def record_stop(self, result):
        self._record('safety_stop', result)

    def record_monitor(self, result):
        self._record('motion_monitor', result)
