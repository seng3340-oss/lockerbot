"""실물 없이 판정 경계 및 Modbus 3.16.2 호출 계약을 시험한다."""
import unittest
from pathlib import Path
from unittest.mock import Mock
import yaml
from lockerbot_return_selection.safety_monitor import RG2Sample, GripCode, check_grip, read_rg2_sample

P = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/safety_policy.yaml').read_text())

class TestGrip(unittest.TestCase):
    def check(self, name, width, grip=True, busy=False, **kw):
        return check_grip(P, name, RG2Sample(width,busy,grip,0,10), now=10, safety_ok=True, **kw)
    def test_bounds(self):
        for name,lo,hi in [('candy_can',48,52),('lip_balm',26,32),('ear_phone_case',48.6,59.4),('car_key',36,44)]:
            with self.subTest(name=name):
                self.assertEqual(self.check(name,lo),GripCode.OK)
                self.assertEqual(self.check(name,lo-0.1,False),GripCode.NO_GRIP)
                self.assertEqual(self.check(name,lo-0.1),GripCode.NARROW)
        self.assertEqual(self.check('candy_can',52),GripCode.OK)
        self.assertEqual(self.check('candy_can',52.1),GripCode.WRONG)
        self.assertEqual(self.check('lip_balm',32),GripCode.OK)
        self.assertEqual(self.check('lip_balm',32.1),GripCode.WRONG)
        self.assertEqual(self.check('ear_phone_case',59.4),GripCode.WRONG)
        self.assertEqual(self.check('car_key',44),GripCode.WRONG)
    def test_card_closed_success(self):
        self.assertEqual(self.check('card',1),GripCode.OK)
        self.assertEqual(self.check('card',0),GripCode.OK)
        self.assertEqual(self.check('card',0,False),GripCode.NO_GRIP)
        self.assertEqual(self.check('card',0,False,transporting=True),GripCode.LOST)
    def test_handle(self):
        self.assertEqual(self.check('drawer_handle',14),GripCode.OK)
        self.assertEqual(self.check('drawer_handle',0,False),GripCode.NO_GRIP)
        self.assertEqual(self.check('drawer_handle',14.1),GripCode.WRONG)
    def test_other(self):
        self.assertEqual(self.check('lip_balm',28,False),GripCode.UNCONFIRMED)
        self.assertEqual(self.check('lip_balm',18,busy=True),GripCode.WAIT)
        self.assertEqual(self.check('lip_balm',18,False,transporting=True),GripCode.LOST)
        self.assertEqual(self.check('lip_balm',20,transporting=True),GripCode.LOST)
        self.assertEqual(self.check('unknown',18),GripCode.CONFIG)
        self.assertEqual(check_grip(P,'card',RG2Sample(1,False,True,0,1),now=10,safety_ok=True),GripCode.INVALID)
        self.assertEqual(check_grip(P,'card',RG2Sample(1,False,True,0,10),now=10),GripCode.INVALID)
    def test_modbus_mock(self):
        c=Mock(); r=c.read_holding_registers.return_value; r.isError.return_value=False
        r.registers = [0] * 18
        r.registers[10] = 2
        r.registers[17] = 180
        self.assertEqual(read_rg2_sample(c, clock=lambda: 10), RG2Sample(18, False, True, 0, 10))
        c.read_holding_registers.assert_called_once_with(address=258, count=18, device_id=65)
        r.registers[10] = 7
        sample = read_rg2_sample(c, clock=lambda: 10)
        self.assertEqual(sample, RG2Sample(18, True, True, 4, 10))
        self.assertEqual(check_grip(P, 'lip_balm', sample, now=10, safety_ok=True), GripCode.INVALID)
        r.isError.return_value=True
        with self.assertRaises(IOError): read_rg2_sample(c)
        r.isError.return_value=False; r.registers=[0]*17
        with self.assertRaises(ValueError): read_rg2_sample(c)

if __name__=='__main__': unittest.main()
