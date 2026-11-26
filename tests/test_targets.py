"""Cable/port selection and closed-port rules; offline, no ROS."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_mission'))
from cablebot_mission.sequence import STEPS, Sequence  # noqa: E402
from cablebot_mission.targets import ChoiceConflict, NothingLeft, Targets, leftmost_key  # noqa: E402


class TargetsTest(unittest.TestCase):
    def test_selection_is_accepted_whatever_the_labels(self):
        t = Targets()
        t.select((0.3, 0.2), 'usb_a', (0.5, 0.3), 'rj45')   # the operator's pairing wins over the labels
        self.assertEqual((t.selection['cable']['type'], t.selection['port']['type']), ('usb_a', 'rj45'))
        with self.assertRaises(ValueError):
            t.select((0.3, 0.2), 'usb_a', (0.5, 0.3), 'hdmi')
        t.select((0.3, 0.2), 'unknown', (0.5, 0.3), 'rj45')   # a cable with no connector head found
        self.assertEqual(t.selection['cable']['type'], 'unknown')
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
        self.assertEqual(t.as_dict(), dict(selection=None, closed=[], clearance=0.0))

    def test_conflict_is_not_a_runtime_error(self):
        # So scan fallbacks (which catch RuntimeError) and stage retries never swallow it.
        conflict = ChoiceConflict('usb_a now looks like rj45', 'cable')
        self.assertNotIsInstance(conflict, RuntimeError)
        self.assertEqual(conflict.need, 'cable')

    def test_clearance_blocks_neighbours_of_a_filled_port(self):
        # Seven RJ45 ports in a row, 24 mm apart, along base y (new port box).
        row = [(0.55, 0.20 - 0.024 * i) for i in range(7)]
        t = Targets(clearance=0.075)
        t.mark_closed(row[0], 'rj45', 'inserted')
        self.assertTrue(t.is_closed(row[0]))
        self.assertFalse(t.too_close(row[0]))   # closed, not merely blocked
        self.assertEqual([t.available(p) for p in row], [False, False, False, False, True, True, True])
        with self.assertRaises(ValueError):
            t.select((0.3, 0.2), 'rj45', row[2], 'rj45')
        t.select((0.3, 0.2), 'rj45', row[4], 'rj45')

    def test_leftmost_free_port_first(self):
        # Dashboard map: x up, y left, so the leftmost port has the largest base y.
        row = [(0.55, 0.20 - 0.024 * i) for i in range(7)]
        t = Targets(clearance=0.075)
        order = lambda: [p for p in sorted(row, key=leftmost_key) if t.available(p)]
        self.assertEqual(order()[0], row[0])
        t.mark_closed(row[0], 'rj45', 'inserted')
        self.assertEqual(order()[0], row[4])
        t.mark_closed(row[4], 'rj45', 'inserted')
        self.assertEqual(order(), [])

    def test_nothing_left_is_not_a_runtime_error(self):
        self.assertNotIsInstance(NothingLeft('no cable left'), RuntimeError)


class SequenceResets(unittest.TestCase):
    def test_next_cable_continue_and_finish(self):
        s = Sequence()
        for _ in STEPS:
            s.advance()
        self.assertEqual(s.next_step, 'complete')
        s.restart()   # automatic reset: next cable, from the scan
        self.assertEqual((s.next_step, s.cycle), ('scan_workspace', 1))
        s.advance()
        s.fail()
        with self.assertRaises(RuntimeError):
            s.restart()
        s.resume()    # continue after a failure: next cable, from home
        self.assertEqual((s.next_step, s.cycle, s.failed), ('home', 2, False))
        s.finish()
        self.assertEqual((s.next_step, s.all_done), ('complete', True))
        s.restart()
        self.assertFalse(s.all_done)


if __name__ == '__main__':
    unittest.main()
