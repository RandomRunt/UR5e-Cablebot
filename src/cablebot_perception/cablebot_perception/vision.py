"""Colour labels for early integration tests; not unmarked-object recognition."""
import cv2
import numpy as np

def marker(image, ranges, min_area):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = np.zeros(image.shape[:2], dtype=np.uint8)
    for low, high in ranges:
        mask |= cv2.inRange(hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < min_area:
        return None
    m = cv2.moments(contour)
    if not m['m00']:
        return None
    return (m['m10']/m['m00'], m['m01']/m['m00'])

def project(matrix, pixel):
    point = np.asarray(matrix, dtype=float).reshape(3, 3) @ np.array([*pixel, 1.0])
    if abs(point[2]) < 1e-9:
        raise ValueError('Invalid homography projection')
    return point[:2]/point[2]
