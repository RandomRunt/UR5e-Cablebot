"""Dark foreground segmentation on a light table; no semantic classification."""
import cv2
import numpy as np


def black_objects(image, roi, max_value=65, min_area=100.0):
    """Return dark components wholly inside a normalized [x, y, width, height].

    An unset region intentionally yields no detections. Edge-touching components
    are rejected to avoid selecting the table edge or a clipped object.
    """
    if len(roi) != 4 or not np.isfinite(roi).all():
        raise ValueError('ROI must contain four finite normalized values')
    x, y, width, height = roi
    if width == 0 or height == 0:
        return []
    if min(x, y) < 0 or min(width, height) < 0 or x + width > 1 or y + height > 1:
        raise ValueError('ROI must lie within the normalized image bounds')
    if not 0 <= max_value <= 255 or min_area <= 0:
        raise ValueError('Invalid black threshold or minimum area')
    h, w = image.shape[:2]
    x0, y0 = int(x*w), int(y*h)
    x1, y1 = int((x+width)*w), int((y+height)*h)
    crop = image[y0:y1, x0:x1]
    if crop.size == 0:
        return []
    value = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)[:, :, 2]
    mask = cv2.inRange(value, 0, int(max_value))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area:
            continue
        bx, by, bw, bh = cv2.boundingRect(contour)
        if bx <= 0 or by <= 0 or bx+bw >= crop.shape[1] or by+bh >= crop.shape[0]:
            continue
        moments = cv2.moments(contour)
        if not moments['m00']:
            continue
        pixel = (int(x0+moments['m10']/moments['m00']), int(y0+moments['m01']/moments['m00']))
        found.append(dict(pixel=pixel, area=area, contour=contour + np.array([[[x0, y0]]])))
    return found


def draw_roi(image, roi, label):
    if len(roi) != 4 or roi[2] <= 0 or roi[3] <= 0:
        return
    h, w = image.shape[:2]
    x, y, rw, rh = roi
    a, b = (int(x*w), int(y*h)), (int((x+rw)*w)-1, int((y+rh)*h)-1)
    cv2.rectangle(image, a, b, (255, 180, 0), 2)
    cv2.putText(image, label, (a[0]+4, a[1]+20), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 180, 0), 1)
