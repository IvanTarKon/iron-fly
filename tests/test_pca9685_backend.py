import contextlib
import io
import json
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
sys.path[:0] = [str(Path(__file__).resolve().parents[1] / p) for p in ('src','scripts','examples')]
from actuator_sink import ActuatorSink, ActuatorFault, PulseTarget
from actuator_fake import synthetic_profile
from pca9685_backend import Pca9685Backend, MODE1, PRE_SCALE
from pca9685_probe import main


class Bus:
    def __init__(self): self.reads, self.writes, self.fail, self.closed = [], [], False, False
    def read_byte_data(self, address, reg):
        self.reads.append((address,reg))
        return 0
    def write_byte_data(self, address, reg, data):
        self.writes.append((address,reg,data))
        if self.fail: raise OSError('bus lost')
    def write_i2c_block_data(self, address, reg, data):
        self.write_byte_data(address,reg,data)
    def close(self): self.closed = True


class PcaTest(unittest.TestCase):
    def setUp(self):
        self.bus = Bus()
        self.kw = dict(bus_number=1, addresses={'fake-0':0x40,'fake-1':0x41}, frequency_hz=50,
                       bus_factory=lambda n:self.bus)
        self.backend = Pca9685Backend(**self.kw)

    def test_validate_before_io(self):
        for change in ({'bus_number':True}, {'addresses':{'A':64,'B':64}},
                       {'frequency_hz':float('nan')}, {'frequency_hz':1},
                       {'addresses':{'A':0x70,'B':65}}):
            with self.assertRaises(ValueError): Pca9685Backend(**(self.kw | change))
        self.assertEqual(self.bus.reads+self.bus.writes, [])

    def test_probe_cli_no_writes(self):
        stream = io.StringIO()
        with contextlib.redirect_stdout(stream):
            main(['--bus','1','--address-a','0x40','--address-b','0x41','--frequency','50'],
                 bus_factory=lambda n:self.bus)
        self.assertEqual(set(json.loads(stream.getvalue())), {'A','B'})
        self.assertEqual(len(self.bus.reads),6)
        self.assertEqual(self.bus.writes,[])
        self.assertTrue(self.bus.closed)

    def test_sink_permission_and_independent_channels(self):
        with self.assertRaises(ActuatorFault): self.backend.initialize()
        self.assertEqual(self.bus.writes,[])
        self.backend.initialize(authorized=True)
        for addr in (64,65):
            self.assertIn((addr,PRE_SCALE,121),self.bus.writes)
            self.assertIn((addr,MODE1,0x30),self.bus.writes)
        sink = ActuatorSink(synthetic_profile(),self.backend)
        out = SimpleNamespace(valid=True,armed=True,powered=True,timestamp=1.,angles=(0.,)*18)
        self.backend.arm(authorized=True)
        before=len(self.bus.writes)
        self.assertFalse(sink.apply(out))
        self.assertEqual(len(self.bus.writes),before)
        sink.arm(authorized=True)
        sink.apply(out)
        frames=self.bus.writes[before:]
        self.assertEqual(len(frames),18)
        self.assertEqual(frames[0],(64,6,[0,0,51,1]))  # 1500 us -> 307 ticks
        self.assertEqual(frames[9],(65,6,[0,0,51,1]))
        self.assertEqual(frames[8][1],6+4*8)
        self.bus.fail=True
        out.timestamp=2.
        with self.assertRaises(ActuatorFault):sink.apply(out)
        self.bus.fail=False
        before=len(self.bus.writes)
        with self.assertRaises(ActuatorFault):sink.apply(out)
        with self.assertRaises(ActuatorFault):self.backend.arm(authorized=True)
        self.assertEqual(len(self.bus.writes),before)
        self.backend.initialize(authorized=True)
        sink.recover()
        self.assertFalse(sink.armed or self.backend.armed)

    def test_invalid_frame_no_partial_pwm(self):
        self.backend.initialize(authorized=True)
        self.backend.arm(authorized=True)
        frame=[PulseTarget(n,'fake-0' if i<9 else 'fake-1',i%9,1500) for i,n in enumerate(__import__('joint_names').JOINTS)]
        frame[-1]=PulseTarget(frame[-1].joint,'fake-1',8,float('nan'))
        start=len(self.bus.writes)
        with self.assertRaises(ActuatorFault):self.backend.write_frame(frame)
        self.assertTrue(all(reg==0xFD for _,reg,_ in self.bus.writes[start:]))
        with self.assertRaises(ActuatorFault):self.backend.write_frame(frame)


if __name__=='__main__':unittest.main()
