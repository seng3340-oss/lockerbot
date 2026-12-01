import json
from pathlib import Path
import tempfile
import unittest

from camera_runtime import CameraRuntime, camera_error_message
from ui_fonts import korean_family


class CameraRuntimeTests(unittest.TestCase):
    def test_error_and_close_never_claim_live_camera(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime = CameraRuntime(folder)
            self.assertFalse(runtime.update('starting', '시작 중')['camera_stream_live'])
            self.assertTrue(runtime.update('running', '실제 프레임', frame=1)['camera_stream_live'])
            runtime.update('error', 'USB 연결 실패')
            value = runtime.update('closed', '창 종료')
            self.assertTrue(value['failed'])
            self.assertFalse(value['camera_stream_live'])
            self.assertEqual('USB 연결 실패', value['last_error'])
            saved = json.loads((Path(folder)/'camera_runtime_status.json').read_text())
            self.assertEqual(value, saved)

    def test_error_keeps_original_reason_and_korean_guidance(self):
        value = camera_error_message(RuntimeError('RealSense가 없거나 여러 대입니다. 발견: []'))
        self.assertIn('D435i가 인식되지 않았습니다', value)
        self.assertIn('발견: []', value)
        self.assertIn('USB', value)

    def test_korean_family_is_required_and_prefers_korean_face(self):
        self.assertEqual('Noto Sans CJK KR', korean_family(('DejaVu Sans','Noto Sans CJK JP','Noto Sans CJK KR')))
        with self.assertRaisesRegex(RuntimeError, '한국어 글꼴'):
            korean_family(('DejaVu Sans','Liberation Sans'))


if __name__ == '__main__':
    unittest.main()
