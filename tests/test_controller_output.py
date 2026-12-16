from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
sys.path[:0] = [str(Path(__file__).resolve().parents[1] / p) for p in ('src', 'examples')]
from joint_names import JOINTS
from controller_only import output_frame


class OutputTest(unittest.TestCase):
    def output(self, **kw):
        return SimpleNamespace(**(dict(angles=tuple(i / 10 for i in range(18)), timestamp=.02,
                                      state='IDLE', valid=True, armed=True, powered=True) | kw))

    def test_named_angles_in_public_order(self):
        frame = output_frame(self.output())
        self.assertEqual(list(frame['angles_rad']), list(JOINTS))
        self.assertEqual(frame['angles_rad']['rear_right.tibia'], 1.7)
        self.assertTrue(frame['command_ready'])
        self.assertEqual((frame['angle_unit'], frame['time_unit']), ('rad', 's'))

    def test_invalid_angles_are_withheld(self):
        for kw in ({'valid':False}, {'angles':(0.,)*17}, {'angles':(float('nan'),)*18}):
            frame = output_frame(self.output(**kw))
            self.assertFalse(frame['valid'])
            self.assertFalse(frame['command_ready'])
            self.assertIsNone(frame['angles_rad'])

    def test_permission_flags_are_not_angle_validity(self):
        for kw in ({'armed':False}, {'powered':False}):
            frame = output_frame(self.output(**kw))
            self.assertTrue(frame['valid'])
            self.assertFalse(frame['command_ready'])


if __name__ == '__main__': unittest.main()
