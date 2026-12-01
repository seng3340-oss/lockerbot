"""저장소 연결 전 로그 형식과 저장 실패 시 안전 잠금을 확인한다."""
import json
import unittest

from lockerbot_return_selection.safety_logging import SafetyLogCallbacks
import test_motion_monitor_step65 as fixtures


class SafetyLoggingTests(unittest.TestCase):
    def scenario(self, sink):
        fixture = fixtures.TestMonitor()
        fixture.setUp()
        callbacks = SafetyLogCallbacks(sink)
        fixture.stop.record = callbacks.record_stop
        fixture.monitor.record = callbacks.record_monitor
        fixture.tr.force = [11., 0., 0., 0., 0., 0.]
        return fixture

    def test_correlated_serializable_failure_records(self):
        records = []
        fixture = self.scenario(records.append)
        result = fixture.poll()
        fixture.stop_check(result, 'RB-06')
        self.assertEqual(1, len({row['incident_id'] for row in records}))
        self.assertEqual(len(records), len({row['event_id'] for row in records}))
        monitor = next(row for row in records if row['kind'] == 'motion_monitor')
        self.assertEqual('task', monitor['payload']['context']['task_id'])
        self.assertEqual(11., monitor['payload']['observation']['force_norm_n'])
        json.dumps(records, allow_nan=False)

    def test_sink_failure_preserves_stop_and_command_block(self):
        def unavailable(record):
            raise OSError('가상 저장소 오류')
        fixture = self.scenario(unavailable)
        fixture.stop_check(fixture.poll(), 'RB-06')
        self.assertTrue(any('기록 실패' in error for error in fixture.stop.snapshot().errors))
