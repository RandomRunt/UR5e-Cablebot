"""Algorithm/state tests; no ROS graph, cameras or robot needed."""
import sys
import unittest
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for package in ('mission_pkg','port_perception_pkg','cable_perception_pkg'):
    sys.path.insert(0, str(ROOT/'src'/package))
from mission_pkg.sequence import Sequence, STEPS
from port_perception_pkg.vision import marker, project
from cable_perception_pkg.connector_detector import detect_connector, detect_black_object
from cable_perception_pkg.black_detection import black_objects

class PickupUnits(unittest.TestCase):
    def test_black_regions_separate_same_colour_objects(self):
        image = np.full((160, 200, 3), 230, np.uint8)
        cv2.rectangle(image, (20, 40), (60, 65), (20, 20, 20), -1)
        cv2.rectangle(image, (130, 30), (175, 110), (10, 10, 10), -1)
        cable = black_objects(image, [0., 0., .5, 1.])
        fixture = black_objects(image, [.5, 0., .5, 1.])
        self.assertEqual(cable[0]['pixel'], (40, 52))
        self.assertEqual(fixture[0]['pixel'], (152, 70))
        found = detect_black_object(image, np.full((160, 200), .4),
                                    (200, 200, 100, 80), [0., 0., .5, 1.])
        self.assertEqual(found['kind'], 'unknown')
        np.testing.assert_allclose(found['xyz'], (-.12, -.056, .4))
        self.assertIsNone(detect_black_object(image, np.full((160, 200), .4),
                                            (200, 200, 100, 80), [0., 0., 1., 1.]))

    def test_black_rejects_missing_clipped_invalid_depth(self):
        image = np.full((100, 100, 3), 255, np.uint8)
        cv2.rectangle(image, (0, 30), (30, 60), (0, 0, 0), -1)
        self.assertEqual(black_objects(image, [0., 0., 1., 1.]), [])
        self.assertEqual(black_objects(image, [0., 0., 0., 0.]), [])
        with self.assertRaises(ValueError):
            black_objects(image, [.8, 0., .5, 1.])
        image[:] = 255
        cv2.rectangle(image, (30, 30), (60, 60), (0, 0, 0), -1)
        self.assertIsNone(detect_black_object(image, np.zeros((100, 100)),
                                            (100, 100, 50, 50), [0., 0., 1., 1.]))

    def test_failed_step_does_not_advance(self):
        sequence=Sequence(); sequence.advance(); sequence.fail()
        with self.assertRaises(RuntimeError): sequence.advance()
        self.assertEqual(sequence.next_step, 'move_cable')

    def test_sequence_finishes_at_fixture(self):
        sequence=Sequence()
        for step in STEPS:
            self.assertEqual(sequence.next_step,step);sequence.advance()
        self.assertEqual(sequence.next_step,'complete')

    def test_webcam_marker_and_table_transform(self):
        image=np.zeros((160,200,3),np.uint8)
        cv2.rectangle(image,(120,30),(140,50),(255,0,0),-1)
        pixel=marker(image,[([95,100,60],[135,255,255])],100)
        np.testing.assert_allclose(pixel,(130,40))
        np.testing.assert_allclose(project([0.001,0,0.2,0,0.002,-0.1,0,0,1],pixel),(0.33,-0.02))

    def test_depth_classification_and_correct_pixel_axes(self):
        image=np.zeros((160,200,3),np.uint8)
        cv2.rectangle(image,(120,30),(140,50),(255,0,0),-1)
        depth=np.full((160,200),np.nan)
        depth[30:51,120:141]=0.5
        found=detect_connector(image,depth,(200,200,100,80))
        self.assertEqual(found['kind'],'usb_a')
        np.testing.assert_allclose(found['xyz'],(0.075,-0.1,0.5))

    def test_rj45_and_invalid_depth(self):
        image=np.zeros((160,200,3),np.uint8)
        cv2.rectangle(image,(30,30),(60,60),(0,255,255),-1)
        self.assertIsNone(detect_connector(image,np.zeros((160,200)),(200,200,100,80)))
        found=detect_connector(image,np.full((160,200),0.4),(200,200,100,80))
        self.assertEqual(found['kind'],'rj45')

    def test_ambiguous_two_types_are_rejected(self):
        image=np.zeros((160,200,3),np.uint8)
        cv2.rectangle(image,(30,30),(60,60),(0,255,255),-1)
        cv2.rectangle(image,(120,30),(140,50),(255,0,0),-1)
        self.assertIsNone(detect_connector(image,np.full((160,200),0.4),(200,200,100,80)))

if __name__=='__main__': unittest.main()
