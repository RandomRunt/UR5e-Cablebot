"""Cable/port selection and closed-port rules; offline, no ROS."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_mission'))
from cablebot_mission.targets import ChoiceConflict, Targets  # noqa: E402


class TargetsTest(unittest.TestCase):
    def test_selection_types_must_match(self):
        t = Targets()
        with self.assertRaises(ValueError):
            t.select((0.3, 0.2), 'usb_a', (0.5, 0.3), 'rj45')
        t.select((0.3, 0.2), 'usb_a', (0.5, 0.3), 'usb_a')
        self.assertEqual(t.selection['port']['type'], 'usb_a')
        t.clear_selection()
        self.assertIsNone(t.selection)

    def test_vision_closes_only_within_one_centimetre_and_same_type(self):
        t = Targets(on_top=0.01)
        ports = [('usb_a', (0.50, 0.30)), ('rj45', (0.50, 0.40))]
        self.assertEqual(t.update_from_vision([('usb_a', (0.512, 0.30))], ports), [])   # 12 mm away
        self.assertEqual(t.update_from_vision([('usb_a', (0.50, 0.40))], ports), [])    # wrong type
        self.assertEqual(t.update_from_vision([('usb_a', (0.506, 0.302))], ports), [('usb_a', (0.50, 0.30))])
        self.assertTrue(t.is_closed((0.505, 0.305)))
        self.assertEqual(t.update_from_vision([('usb_a', (0.50, 0.30))], ports), [])     # already closed
        self.assertEqual(t.closed[0]['source'], 'vision')

    def test_closed_port_blocks_selection_and_cable(self):
        t = Targets()
        t.mark_closed((0.50, 0.30), 'usb_a', 'inserted')
        with self.assertRaises(ValueError):
            t.select((0.3, 0.2), 'usb_a', (0.505, 0.30), 'usb_a')
        self.assertTrue(t.cable_blocked((0.50, 0.305)))   # its plugged-in cable head
        with self.assertRaises(ValueError):
            t.select((0.50, 0.30), 'usb_a', (0.6, 0.3), 'usb_a')

    def test_closing_the_selected_port_drops_the_selection_and_reset_reopens(self):
        t = Targets()
        t.select((0.3, 0.2), 'rj45', (0.5, 0.4), 'rj45')
        t.mark_closed((0.501, 0.4), 'rj45', 'inserted')
        self.assertIsNone(t.selection)
        t.reset()
        self.assertEqual(t.as_dict(), dict(selection=None, closed=[]))

    def test_conflict_is_not_a_runtime_error(self):
        # So scan fallbacks (which catch RuntimeError) and stage retries never swallow it.
        conflict = ChoiceConflict('usb_a now looks like rj45', 'cable')
        self.assertNotIsInstance(conflict, RuntimeError)
        self.assertEqual(conflict.need, 'cable')


if __name__ == '__main__':
    unittest.main()
