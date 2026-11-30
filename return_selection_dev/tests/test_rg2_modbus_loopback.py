"""Docker 내부 127.0.0.1에서 실제 PyModbus 3.16.2 클라이언트 검증.
가상 서버는 읽기(FC03) 한 건만 응답하며 실제 장비와 연결하지 않는다.
"""
import socketserver
import struct
import threading
import unittest
from importlib.metadata import version

import yaml

from lockerbot_return_selection.exception_manager import Context, ExceptionManager, load_policy
from lockerbot_return_selection.motion_monitor import MotionMonitor, load_motion_policy
from lockerbot_return_selection.safety_monitor import read_rg2_sample
from lockerbot_return_selection.safety_stop import MotionBlocked, SafetyStop, StopSettings
from test_motion_monitor_step65 import Clock, ROOT, Transport

class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        header=self.rfile.read(7)
        tid,pid,length,unit=struct.unpack('>HHHB',header)
        body=self.rfile.read(length-1)
        if unit != 65 or body != struct.pack('>BHH',3,258,18):
            raise ValueError('예상 외 요청')
        regs = [0] * 18
        regs[10] = self.server.rg2_status
        regs[17] = 180
        pdu=bytes([3,36])+struct.pack('>18H',*regs)
        self.wfile.write(struct.pack('>HHHB',tid,pid,len(pdu)+1,unit)+pdu)

class LoopbackTest(unittest.TestCase):
    def read_sample(self, status, clock):
        self.assertEqual(version('pymodbus'), '3.16.2')
        from pymodbus.client import ModbusTcpClient
        with socketserver.TCPServer(('127.0.0.1',0),Handler) as server:
            server.rg2_status = status
            server.timeout=3
            t=threading.Thread(target=server.handle_request,daemon=True); t.start()
            client=ModbusTcpClient('127.0.0.1',port=server.server_address[1],timeout=2,retries=0)
            try:
                self.assertTrue(client.connect())
                return read_rg2_sample(client, clock=clock)
            finally:
                client.close(); t.join(4)

    def test_read(self):
        result = self.read_sample(2, lambda: 1.0)
        self.assertEqual(result.width_mm, 18)
        self.assertTrue(result.grip)
        self.assertFalse(result.busy)

    def test_grip_loss_stops_motion(self):
        clock = Clock()
        transport = Transport(clock)
        config = ROOT / 'config'
        manager = ExceptionManager(load_policy(config / 'exception_policy.yaml'), clock=clock.now)
        stop = SafetyStop(transport, StopSettings(1), clock=clock.now, sleep=clock.sleep)
        grip_policy = yaml.safe_load((config / 'safety_policy.yaml').read_text(encoding='utf-8'))
        monitor = MotionMonitor(
            transport, load_motion_policy(config / 'motion_monitor_test.yaml'),
            grip_policy, manager, stop, clock=clock.now,
            read_grip=lambda timeout: (self.read_sample(0, clock.now), True),
        )

        result = monitor.poll(Context('task', 'item', 'transport', deadline=20),
                              'object_transport', object_class='lip_balm', holding=True)

        self.assertFalse(result.ok)
        self.assertEqual(result.exception_id, 'GR-06')
        self.assertTrue(result.stop_result.stop_confirmed)
        self.assertEqual(sum(key == 'move_stop' for key, _, _ in transport.calls), 1)
        with self.assertRaises(MotionBlocked):
            stop.submit_command(lambda: self.fail('잠금 상태에서 명령이 제출됨'))

if __name__=='__main__': unittest.main()
