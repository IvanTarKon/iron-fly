import contextlib
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
sys.path[:0] = [str(Path(__file__).resolve().parents[1] / p) for p in ('src','scripts','examples','tests')]
from servo_bench import main, ready, check_period
from actuator_sink import ActuatorSink, ActuatorFault
from actuator_fake import synthetic_profile
from pca9685_backend import Pca9685Backend
from test_pca9685_backend import Bus
from joint_names import JOINTS


class BenchTest(unittest.TestCase):
    def test_selected_channel_only_through_real_backend_on_fake_bus(self):
        joint = 'rear_right.tibia'  # last public index catches accidental first-index use
        profile = {'joints':{joint:synthetic_profile()['joints'][joint]}}
        bus = Bus()
        backend = Pca9685Backend(bus_number=1,addresses={'fake-0':64,'fake-1':65},frequency_hz=50,
                                 joints=(joint,),bus_factory=lambda n:bus)
        backend.initialize(authorized=True)
        sink=ActuatorSink(profile,backend,joints=(joint,))
        backend.arm(authorized=True);sink.arm(authorized=True)
        output=SimpleNamespace(valid=True,armed=True,powered=True,timestamp=1.,angles=(0.,)*17+(1.,))
        before=len(bus.writes);sink.apply(output)
        self.assertEqual(len(bus.writes[before:]),1)
        addr,reg,data=bus.writes[-1]
        self.assertEqual((addr,reg),(65,6+4*8))
        self.assertEqual(data,[0,0,77,1])  # selected q=1 rad -> synthetic 1625us ->333 counts
        sink.disarm();backend.close()

    def test_startup_fault_stale_and_period_stop(self):
        output=SimpleNamespace(valid=True,armed=False,powered=False,state='OFF',pose_rejected=False,timestamp=.02)
        self.assertFalse(ready(output,False,-1))
        with self.assertRaises(ActuatorFault):ready(output,True,0)
        output.armed=output.powered=True
        with self.assertRaises(ActuatorFault):ready(output,False,.02)
        output.valid=False
        with self.assertRaises(ActuatorFault):ready(output,False,-1)
        with self.assertRaises(ActuatorFault):check_period(.2,0)

    def test_fault_exits_and_disables_without_resume(self):
        from actuator_sink import FakeBackend
        fake = FakeBackend()
        base = dict(angles=(0.,)*18, armed=True, powered=True, state='SETUP', pose_rejected=False)
        controller = SimpleNamespace(time=0., update_motion=lambda *a: None)
        with patch('motion.MotionController',return_value=controller), patch('servo_bench.FakeBackend',return_value=fake), patch.object(controller,'update_motion',side_effect=[
                SimpleNamespace(**base,valid=True,timestamp=.02),
                SimpleNamespace(**base,valid=False,timestamp=.04)]):
            with self.assertRaises(ActuatorFault):main(['--joint',JOINTS[0],'--seconds','.1'])
        self.assertEqual(len(fake.frames),1)
        self.assertTrue(fake.disabled)

    def test_real_all_and_missing_confirmation_rejected_before_backend(self):
        with patch('servo_bench.Pca9685Backend') as factory, contextlib.redirect_stderr(io.StringIO()):
            for args in (['--joint','all','--real-bench'],['--leg','front_left','--real-bench'],['--joint',JOINTS[0],'--real-bench'],['--joint',JOINTS[0],'--leg','front_left']):
                with self.assertRaises(SystemExit):main(args)
            factory.assert_not_called()


if __name__=='__main__':unittest.main()
