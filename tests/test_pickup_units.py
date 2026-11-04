"""Mission state tests; no ROS graph, cameras or robot needed."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'/'cablebot_mission'))
from cablebot_mission.sequence import Sequence, STEPS


class PickupUnits(unittest.TestCase):
    def test_failed_step_does_not_advance(self):
        sequence=Sequence(); sequence.advance(); sequence.fail()
        with self.assertRaises(RuntimeError): sequence.advance()
        with self.assertRaises(RuntimeError): sequence.restart()
        self.assertEqual(sequence.next_step, 'scan_workspace')

    def test_sequence_full_cycle_and_repeat(self):
        sequence=Sequence()
        self.assertEqual(STEPS[:2],('home','scan_workspace'))
        for required in ('move_fixture','observe_ports','move_insert','pre_insert','insert','release','retreat','return_home'):
            self.assertIn(required,STEPS)
        self.assertLess(STEPS.index('lift'),STEPS.index('move_fixture'))
        self.assertLess(STEPS.index('move_fixture'),STEPS.index('observe_ports'))
        self.assertLess(STEPS.index('observe_ports'),STEPS.index('move_insert'))
        self.assertLess(STEPS.index('insert'),STEPS.index('release'))
        for step in STEPS:
            self.assertEqual(sequence.next_step,step);sequence.advance()
        self.assertEqual(sequence.next_step,'complete')
        sequence.restart()
        self.assertEqual((sequence.next_step,sequence.cycle),('scan_workspace',1))


if __name__=='__main__': unittest.main()
