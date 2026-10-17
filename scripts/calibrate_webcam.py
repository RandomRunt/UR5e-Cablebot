#!/usr/bin/env python3
"""Click four coplanar table points; map their measured base-frame XY coordinates."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np

p=argparse.ArgumentParser()
p.add_argument('--image', help='Saved webcam image; otherwise capture --device once')
p.add_argument('--device', default='/dev/video0')
p.add_argument('--xy', required=True, help='Four measured XY pairs in metres, in click order: x,y;x,y;x,y;x,y')
p.add_argument('--frame', default='base_link')
p.add_argument('--output', required=True)
a=p.parse_args()
xy=np.asarray([[float(v) for v in pair.split(',')] for pair in a.xy.split(';')], np.float32)
if xy.shape!=(4,2): p.error('Exactly four XY pairs are required')
if a.image:
    image=cv2.imread(a.image)
else:
    cap=cv2.VideoCapture(a.device)
    ok,image=cap.read();cap.release()
    if not ok: raise RuntimeError('Cannot capture webcam frame; stop webcam node first')
if image is None: raise RuntimeError('Cannot read image')
points=[]
view=image.copy()
def click(event,x,y,flags,param):
    if event==cv2.EVENT_LBUTTONDOWN and len(points)<4:
        points.append((x,y));cv2.circle(view,(x,y),5,(0,255,0),-1)
        cv2.putText(view,str(len(points)),(x,y),cv2.FONT_HERSHEY_SIMPLEX,0.7,(0,255,0),2)
cv2.namedWindow('Click four table points in perimeter order; Enter saves, Esc cancels')
window='Click four table points in perimeter order; Enter saves, Esc cancels'
cv2.setMouseCallback(window,click)
while True:
    cv2.imshow(window,view); key=cv2.waitKey(20)&255
    if key==27: raise SystemExit('Cancelled')
    if key in (10,13) and len(points)==4: break
cv2.destroyAllWindows()
pixels=np.asarray(points,np.float32)
if not cv2.isContourConvex(pixels) or not cv2.isContourConvex(xy) or abs(cv2.contourArea(pixels))<100:
    raise ValueError('Use four distinct convex corners in matching perimeter order')
h=cv2.getPerspectiveTransform(pixels,xy)
if not np.isfinite(h).all() or abs(np.linalg.det(h))<1e-12: raise ValueError('Degenerate calibration')
Path(a.output).parent.mkdir(parents=True,exist_ok=True)
Path(a.output).write_text(json.dumps(dict(frame=a.frame, homography=h.tolist(),
    pixel_points=points, table_xy=xy.tolist(), image_size=[image.shape[1],image.shape[0]]),indent=2)+'\n')
print('Saved',a.output,'; independently verify additional table points before motion.')
