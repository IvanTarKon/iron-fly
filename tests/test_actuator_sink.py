import copy
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
sys.path[:0] = [str(Path(__file__).resolve().parents[1] / p) for p in ('src', 'examples')]
from actuator_sink import ActuatorSink, ActuatorFault, FakeBackend, JOINTS
from actuator_fake import synthetic_profile


def output(**kw):
    return SimpleNamespace(**(dict(angles=tuple((i - 9) / 10 for i in range(18)),
                                  timestamp=1., valid=True, armed=True, powered=True) | kw))


class SinkTest(unittest.TestCase):
    def setUp(self):
        self.backend = FakeBackend()
        self.profile = synthetic_profile()
        self.sink = ActuatorSink(self.profile, self.backend)

    def test_explicit_permission(self):
        self.assertFalse(self.sink.apply(output()))
        self.assertEqual(self.backend.frames, [])
        with self.assertRaises(ActuatorFault): self.sink.arm()
        self.sink.arm(authorized=True)
        self.assertTrue(self.sink.apply(output()))
        self.sink.disarm()
        self.assertTrue(self.backend.disabled)
        self.assertFalse(self.sink.apply(output(timestamp=2)))

    def test_named_mapping_ignores_config_order_and_copies_profile(self):
        self.profile['joints'] = dict(reversed(list(self.profile['joints'].items())))
        # Deliberately use nonsequential channel wiring and reversed calibration.
        for i, row in enumerate(self.profile['joints'].values()):
            row['channel'] = 15 - row['channel']
            row['pulses_us'] = [2100, 1400, 900]
        sink = ActuatorSink(self.profile, self.backend)
        frozen = copy.deepcopy(self.profile)
        self.profile['joints'][JOINTS[0]]['channel'] = 0
        sink.arm(authorized=True)
        sink.apply(output())
        for i, target in enumerate(self.backend.frames[-1]):
            row = frozen['joints'][JOINTS[i]]
            self.assertEqual((target.joint, target.board, target.channel), (JOINTS[i], row['board'], row['channel']))
            q = output().angles[i]
            expected = 1400 + q * (-175 if q <= 0 else -125)
            self.assertAlmostEqual(target.pulse_us, expected)

    def test_config_rejected_before_backend(self):
        for change in ('missing', 'duplicate', 'channel', 'nan', 'calibration'):
            profile = synthetic_profile()
            row = profile['joints'][JOINTS[0]]
            if change == 'missing': del profile['joints'][JOINTS[-1]]
            elif change == 'duplicate': row.update(board='fake-0', channel=1)
            elif change == 'channel': row['channel'] = True
            elif change == 'nan': row['angles_rad'][0] = float('nan')
            else: row['pulses_us'] = [1000, 1000, 1000]
            with self.assertRaises(ValueError): ActuatorSink(profile, object())

    def test_bad_output_latches_without_partial_write(self):
        for kw in ({'valid':False}, {'armed':False}, {'powered':False},
                   {'angles':(0.,)*17}, {'angles':(0.,)*17+(float('nan'),)},
                   {'angles':(0.,)*17+(5.,)}, {'timestamp':float('inf')}):
            sink = ActuatorSink(synthetic_profile(), self.backend)
            sink.arm(authorized=True)
            before = len(self.backend.frames)
            with self.assertRaises(ActuatorFault): sink.apply(output(**kw))
            self.assertEqual(len(self.backend.frames), before)
            self.assertTrue(self.backend.disabled)
            with self.assertRaises(ActuatorFault): sink.arm(authorized=True)
            with self.assertRaises(ActuatorFault): sink.apply(output(timestamp=2))
            sink.recover()
            self.assertFalse(sink.armed)
            sink.arm(authorized=True)
            sink.apply(output(timestamp=2))

    def test_calibration_endpoints_and_piecewise_neutral(self):
        profile = synthetic_profile()
        for row in profile['joints'].values():
            row['angles_rad'] = [-1., .2, 2.]
            row['pulses_us'] = [900., 1300., 2100.]
        sink = ActuatorSink(profile, self.backend)
        sink.arm(authorized=True)
        for timestamp, (angle, pulse) in enumerate(((-1., 900.), (.2, 1300.), (2., 2100.)), 1):
            sink.apply(output(angles=(angle,) * 18, timestamp=timestamp))
            self.assertTrue(all(t.pulse_us == pulse for t in self.backend.frames[-1]))

    def test_replay_rejected_after_recovery(self):
        self.sink.arm(authorized=True)
        self.sink.apply(output())
        with self.assertRaises(ActuatorFault): self.sink.apply(output())
        self.sink.recover()
        self.sink.arm(authorized=True)
        with self.assertRaises(ActuatorFault): self.sink.apply(output())

    def test_write_and_disable_errors_remain_latched(self):
        class Broken(FakeBackend):
            fail_disable = False
            def write_frame(self, frame):
                raise OSError('partial bus write')
            def disable_all(self):
                if self.fail_disable: raise OSError('bus unavailable')
                super().disable_all()
        backend = Broken()
        sink = ActuatorSink(synthetic_profile(), backend)
        sink.arm(authorized=True)
        with self.assertRaisesRegex(ActuatorFault, 'partial bus write'): sink.apply(output())
        backend.fail_disable = True
        with self.assertRaisesRegex(ActuatorFault, 'disable not confirmed'): sink.recover()
        with self.assertRaises(ActuatorFault): sink.arm(authorized=True)
        backend.fail_disable = False
        sink.recover()
        self.assertFalse(sink.armed)


if __name__ == '__main__': unittest.main()
