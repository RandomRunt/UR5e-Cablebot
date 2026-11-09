"""Learned-class/geometry association and failure checks; no Torch, ROS or devices."""
import copy
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_perception'))
from cablebot_perception.yolo_inference import validated_detections
from cablebot_perception.yolo_scene import associate_yolo, project

K = (615.0, 615.0, 320.0, 240.0)
R = np.diag([1.0, -1.0, -1.0])
T = np.array([0.40, 0.25, 0.80])


class YoloAssociation(unittest.TestCase):
    def setUp(self):
        self.cable = dict(grasp=np.array([0.25, 0.20]), z=0.005, yaw=0.6,
                          type='usb_a', labelled=False, confidence=0.8)
        self.port = dict(center=(0.50, 0.25), top=0.12, yaw=0.3, type='usb_a', confidence=0.8)
        self.scene = dict(box=dict(center=(0.50, 0.30), top=0.12),
                          cables=[self.cable], ports=[self.port])
        self.depth = np.full((480, 640), 0.8)

    def detection(self, role, kind='usb_a', confidence=0.73):
        obj = self.cable if role == 'connector' else self.port
        p = (*obj['grasp'], obj['z']) if role == 'connector' else (*obj['center'], obj['top'])
        u, v, _ = project(p, K, R, T)
        return dict(name=kind + '_' + role, confidence=confidence,
                    bbox=(u-20, v-20, u+20, v+20), accepted=False)

    def fuse(self, detections):
        return associate_yolo(self.scene, detections, self.depth, K, R, T)

    def test_preserves_base_xyz_yaw_order_and_actual_confidence(self):
        farther = dict(self.cable, grasp=np.array([0.35, 0.20]))
        self.scene['cables'].append(farther)
        farther_detection = self.detection('connector')
        du = K[0] * 0.10 / (T[2] - self.cable['z'])
        a, b, c, d = farther_detection['bbox']
        farther_detection['bbox'] = (a+du, b, c+du, d)
        result = self.fuse([farther_detection, self.detection('port'), self.detection('connector')])
        self.assertIs(result['box'], self.scene['box'])
        self.assertEqual(len(result['cables']), 2)
        for observed, expected in zip(result['cables'], self.scene['cables']):
            np.testing.assert_array_equal(observed['grasp'], expected['grasp'])
            self.assertEqual((observed['z'], observed['yaw']), (expected['z'], expected['yaw']))
            self.assertAlmostEqual(observed['confidence'], 0.73)
        self.assertEqual(result['ports'][0]['center'], self.port['center'])
        self.assertEqual(result['ports'][0]['yaw'], self.port['yaw'])
        self.assertTrue(all(d['accepted'] for d in result['yolo']))

    def test_yolo_types_unlabelled_cable_without_default_type_evidence(self):
        result = self.fuse([self.detection('connector', 'rj45')])
        self.assertEqual(result['cables'][0]['type'], 'rj45')
        self.assertEqual(self.cable['type'], 'usb_a')

    def test_no_detection_or_unmatched_box_never_falls_back(self):
        for detections in ([], [dict(name='usb_a_connector', confidence=0.9,
                                    bbox=(0, 0, 10, 10), accepted=False)]):
            result = self.fuse(detections)
            self.assertEqual(result['cables'], [])
            self.assertEqual(result['ports'], [])
            self.assertIsNotNone(result['box'])

    def test_port_class_cannot_become_a_cable(self):
        detection = self.detection('connector')
        detection['name'] = 'usb_a_port'
        self.assertEqual(self.fuse([detection])['cables'], [])

    def test_label_or_port_geometry_disagreement_is_rejected(self):
        self.cable['labelled'] = True
        result = self.fuse([self.detection('connector', 'rj45'), self.detection('port', 'rj45')])
        self.assertEqual(result['cables'], [])
        self.assertEqual(result['ports'], [])

    def test_multiple_boxes_or_multiple_candidates_per_box_are_ambiguous(self):
        detection = self.detection('connector')
        self.assertEqual(self.fuse([detection, copy.deepcopy(detection)])['cables'], [])
        self.scene['cables'].append(dict(self.cable, grasp=np.array([0.251, 0.20])))
        self.assertEqual(self.fuse([detection])['cables'], [])

    def test_invalid_missing_or_inconsistent_measured_depth_blocks_grasp(self):
        for depth in (np.nan, 0.0, 2.0, 0.65):
            with self.subTest(depth=depth):
                self.depth[:] = depth
                self.assertEqual(self.fuse([self.detection('connector')])['cables'], [])

    def test_projection_respects_camera_rotation_translation(self):
        angle = 0.5
        turn = np.array([[np.cos(angle), -np.sin(angle), 0],
                         [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        rotation = turn @ R
        optical = np.array([0.02, -0.03, 0.5])
        world = rotation @ optical + T
        np.testing.assert_allclose(project(world, K, rotation, T), (344.6, 203.1, 0.5))
        self.assertIsNone(project(T, K, rotation, T))

    def test_worker_output_validation_preserves_scores_and_filters_threshold(self):
        item = dict(name='usb_a_connector', confidence=0.6, bbox=[10, 20, 40, 60])
        self.assertAlmostEqual(validated_detections([item], 640, 480, 0.5)[0]['confidence'], 0.6)
        self.assertEqual(validated_detections([item], 640, 480, 0.7), [])
        for change in (dict(confidence=float('nan')), dict(confidence=True),
                       dict(bbox=[-1, 20, 40, 60]), dict(name='unknown')):
            with self.subTest(change=change):
                with self.assertRaises(RuntimeError):
                    validated_detections([dict(item, **change)], 640, 480, 0.5)


if __name__ == '__main__':
    unittest.main()
