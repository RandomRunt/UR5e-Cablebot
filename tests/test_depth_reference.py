#!/usr/bin/env python3
"""Depth reference for the insertion: pure logic, no ROS or camera."""
import os
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/cablebot_mission'))
from cablebot_mission.depth_reference import History, correction, decode, signature


class DepthReference(unittest.TestCase):
    def test_decode_millimetres_and_metres(self):
        mm = np.full((4, 6), 185, dtype='<u2'); mm[0, 0] = 0
        depth = decode('16UC1', 4, 6, 12, mm.tobytes())
        self.assertTrue(np.isnan(depth[0, 0]))
        self.assertAlmostEqual(float(depth[1, 1]), 0.185)
        metres = np.full((4, 6), 0.25, dtype='<f4')
        self.assertAlmostEqual(float(decode('32FC1', 4, 6, 24, metres.tobytes())[2, 3]), 0.25)
        with self.assertRaises(ValueError):
            decode('rgb8', 4, 6, 18, bytes(72))

    def test_signature_centre_and_holes(self):
        depth = np.full((60, 80), 0.30); depth[24:36, 32:48] = 0.184; depth[:20, :] = np.nan
        s = signature(depth)
        self.assertAlmostEqual(s['centre'], 0.184)
        self.assertEqual(s['valid'], 1.0)
        self.assertIsNone(s['grid'][0])                # top row has no readings
        self.assertEqual(s['grid_valid'][0], 0.0)
        self.assertEqual(len(s['grid']), 9)
        self.assertIsNone(signature(np.full((10, 10), np.nan))['centre'])

    def test_history_by_type_and_side(self):
        with tempfile.TemporaryDirectory() as folder:
            history = History(os.path.join(folder, 'sub', 'depth.jsonl'))
            self.assertEqual(history.reference('rj45', 'robot'), (None, None, 0))
            for value in (0.1840, 0.1846, 0.1843):
                history.append(dict(type='rj45', side='robot', seated=dict(centre=value, valid=0.9)))
            history.append(dict(type='usb_a', side='robot', seated=dict(centre=0.25, valid=0.9)))
            history.append(dict(type='rj45', side='robot', seated=dict(centre=0.5, valid=0.1)))   # mostly holes
            with open(history.path, 'a') as stream:
                stream.write('not json\n')
            median, spread, count = history.reference('rj45', 'robot')
            self.assertEqual(count, 3)
            self.assertAlmostEqual(median, 0.1843)
            self.assertAlmostEqual(spread, 0.0003)
            self.assertEqual(history.reference('rj45', 'far')[2], 0)

    def test_correction_gates(self):
        self.assertEqual(correction(0.186, 0.184, 0.0003, 2)[0], None)          # too few samples
        self.assertEqual(correction(0.186, 0.184, 0.004, 5)[0], None)           # history not repeatable
        self.assertEqual(correction(0.195, 0.184, 0.0003, 5)[0], None)          # too far off
        self.assertEqual(correction(None, 0.184, 0.0003, 5)[0], None)
        value, reason = correction(0.186, 0.184, 0.0003, 5)
        self.assertAlmostEqual(value, 0.002)
        self.assertEqual(reason, 'ok')


if __name__ == '__main__':
    unittest.main()
