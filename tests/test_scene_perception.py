"""D435 scene perception on rendered images; no ROS graph, camera or robot needed.

Rendered images have ideal geometry and simple noise, so this checks the algorithm and
its frame handling, not real-sensor accuracy.
"""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'/'cablebot_perception'))
from cablebot_perception.scene_detection import Settings, detect_scene, normalise_axis, rect_metric
from cablebot_perception.synthetic_scene import SyntheticScene

K = (615.0, 615.0, 320.0, 240.0)
SHAPE = (480, 640)
# Optical frame looking straight down: optical z = -base z, optical x = +base x.
DOWN = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], np.float32)
HOME_VIEW = np.array([0.40, 0.25, 0.80], np.float32)


def axis_error(a, b):
    return abs(math.degrees(normalise_axis(a - b)))


def angle_error(a, b):
    return abs(math.degrees(math.atan2(math.sin(a - b), math.cos(a - b))))


def view(scene, position, rotation=DOWN):
    image, depth = scene.render(SHAPE, K, rotation, position)
    return detect_scene(image, depth, K, rotation, position, Settings())


def cable_scene(tip=(0.22, 0.20), yaw=0.0, box=(0.50, 0.30), box_yaw=1.57, **kw):
    return SyntheticScene([dict(tip=tip, yaw=yaw, type=kw.pop('kind', 'usb_a'))], box, box_yaw, **kw)


class ScenePerception(unittest.TestCase):
    def test_rect_long_axis(self):
        points = np.array([[0.0, 0.0], [0.2, 0.0], [0.2, 0.08], [0.0, 0.08]])
        center, size, yaw = rect_metric(points)
        np.testing.assert_allclose(center, (0.1, 0.04), atol=1e-3)
        np.testing.assert_allclose(size, (0.2, 0.08), atol=1e-3)
        self.assertLess(axis_error(yaw, 0.0), 1.0)

    def test_box_any_orientation_from_home(self):
        for degrees in range(-75, 91, 15):
            yaw = math.radians(degrees)
            found = view(cable_scene(box_yaw=yaw), HOME_VIEW)['box']
            self.assertIsNotNone(found, degrees)
            np.testing.assert_allclose(found['center'], (0.50, 0.30), atol=0.01)
            self.assertAlmostEqual(found['top'], 0.12, delta=0.005)
            self.assertLess(axis_error(found['yaw'], yaw), 4.0, degrees)

    def test_cable_any_direction_from_home(self):
        for degrees in range(-180, 180, 30):
            yaw = math.radians(degrees)
            cables = view(cable_scene(yaw=yaw), HOME_VIEW)['cables']
            self.assertEqual(len(cables), 1, degrees)
            cable = cables[0]
            expected = (0.22 - 0.028*math.cos(yaw), 0.20 - 0.028*math.sin(yaw))
            np.testing.assert_allclose(cable['grasp'], expected, atol=0.012)
            self.assertLess(angle_error(cable['yaw'], yaw), 15.0, degrees)

    def test_close_view_is_more_accurate(self):
        yaw = math.radians(35)
        close = np.array([0.25, 0.20, 0.33], np.float32)
        cable = view(cable_scene(yaw=yaw), close)['cables'][0]
        expected = (0.22 - 0.028*math.cos(yaw), 0.20 - 0.028*math.sin(yaw))
        np.testing.assert_allclose(cable['grasp'], expected, atol=0.006)
        self.assertLess(angle_error(cable['yaw'], yaw), 6.0)

    def test_label_sets_type_and_missing_label_needs_default(self):
        self.assertEqual(view(cable_scene(kind='rj45'), HOME_VIEW)['cables'][0]['type'], 'rj45')
        self.assertEqual(view(cable_scene(kind='usb_a'), HOME_VIEW)['cables'][0]['type'], 'usb_a')
        self.assertEqual(view(cable_scene(labels=False), HOME_VIEW)['cables'][0]['type'], 'unknown')

    def test_ports_from_close_view_any_box_yaw(self):
        for degrees in (0, 25, 90, -60):
            yaw = math.radians(degrees)
            scene = cable_scene(box_yaw=yaw)
            ports = view(scene, np.array([0.50, 0.30, 0.44], np.float32))['ports']
            kinds = {p['type']: p for p in ports}
            self.assertEqual(set(kinds), {'usb_a', 'rj45'}, degrees)
            for kind, offset in (('usb_a', -0.05), ('rj45', 0.05)):
                expected = (0.50 + offset*math.cos(yaw), 0.30 + offset*math.sin(yaw))
                np.testing.assert_allclose(kinds[kind]['center'], expected, atol=0.004)
                self.assertLess(axis_error(kinds[kind]['yaw'], yaw), 8.0)

    def test_no_box_or_cable_on_empty_table(self):
        scene = SyntheticScene([], (5.0, 5.0), 0.0)
        found = view(scene, HOME_VIEW)
        self.assertIsNone(found['box'])
        self.assertEqual(found['cables'], [])
        self.assertEqual(found['ports'], [])

    def test_wrong_size_block_is_not_the_box(self):
        found = view(SyntheticScene([], (0.5, 0.3), 0.0, box_size=(0.1, 0.1)), HOME_VIEW)
        self.assertIsNone(found['box'])

    def test_cable_nearest_base_first(self):
        scene = SyntheticScene([dict(tip=(0.50, 0.05), yaw=0.0, type='usb_a'), dict(tip=(0.20, 0.10), yaw=0.0, type='rj45')],
                               (5.0, 5.0), 0.0)
        cables = view(scene, HOME_VIEW)['cables']
        self.assertEqual([c['type'] for c in cables], ['rj45', 'usb_a'])

    def test_cable_leaving_the_image_uses_its_visible_end(self):
        # Plug in view, tail running off the image edge at y beyond the view.
        scene = SyntheticScene([dict(tip=(0.40, 0.45), yaw=-math.pi/2, type='usb_a')], (5.0, 5.0), 0.0)
        cable = view(scene, HOME_VIEW)['cables'][0]
        self.assertLess(angle_error(cable['yaw'], -math.pi/2), 15.0)
        self.assertLess(float(np.linalg.norm(cable['tip'] - (0.40, 0.45))), 0.015)

    def test_cable_behind_the_box_is_one_cable(self):
        scene = SyntheticScene([dict(tip=(0.30, 0.25), yaw=math.pi, type='usb_a')], (0.475, 0.30), math.pi/2)
        cables = view(scene, HOME_VIEW)['cables']
        self.assertEqual(len(cables), 1)
        self.assertLess(float(np.linalg.norm(cables[0]['tip'] - (0.30, 0.25))), 0.015)

    def test_taken_cable_disappears(self):
        scene = cable_scene()
        scene.take_cable(0)
        self.assertEqual(view(scene, HOME_VIEW)['cables'], [])

    def test_table_coloured_like_a_label_is_not_a_cable(self):
        scene = SyntheticScene([], (5.0, 5.0), 0.0)
        scene.table[:] = (30, 220, 230)
        self.assertEqual(view(scene, HOME_VIEW)['cables'], [])


if __name__ == '__main__':
    unittest.main()
