"""SIMULATED D435 images: table, port box(es) and cables rendered from a camera pose.

For simulation and tests only. It renders aligned colour and depth so the real
perception code runs unchanged, but it says nothing about real sensor behaviour.
"""
import math

import cv2
import numpy as np

TABLE_BGR = (120, 170, 205)
LABEL_BGR = {'usb_a': (200, 60, 20), 'rj45': (30, 220, 230)}


class SyntheticScene:
    RESOLUTION = 0.001  # m per texture pixel

    def __init__(self, cables, box_center, box_yaw, box_size=(0.20, 0.08), box_top=0.12,
                 ports=(('usb_a', -0.05), ('rj45', 0.05)), bounds=(-0.6, 1.4, -0.6, 1.0), seed=0,
                 labels=True, extra_boxes=()):
        """cables: list of dicts with tip (x, y), yaw (plug-tip direction, rad), type and
        optional points (table polyline running from the plug backwards)."""
        self.cables = [dict(c) for c in cables]
        self.box_center, self.box_yaw, self.box_size, self.box_top = box_center, box_yaw, box_size, box_top
        # Every box as (centre, yaw): the first is box_center/box_yaw; extra_boxes are more
        # boxes of the same size and ports.
        self.boxes = [(tuple(box_center), box_yaw)] + [(tuple(c), y) for c, y in extra_boxes]
        self.ports, self.bounds, self.labels = ports, bounds, labels
        self.rng = np.random.default_rng(seed)
        self.render_table()

    def texture_pixel(self, xy):
        x0, _, y0, _ = self.bounds
        return np.rint((np.asarray(xy, float) - (x0, y0))/self.RESOLUTION).astype(np.int32)

    def render_table(self):
        x0, x1, y0, y1 = self.bounds
        shape = (int((y1 - y0)/self.RESOLUTION) + 1, int((x1 - x0)/self.RESOLUTION) + 1, 3)
        self.table = np.full(shape, TABLE_BGR, np.uint8)
        for cable in self.cables:
            if cable.get('removed'):
                continue
            tip, yaw = np.asarray(cable['tip'], float), cable['yaw']
            back = np.array([-math.cos(yaw), -math.sin(yaw)])
            side = np.array([-back[1], back[0]])
            plug_end = tip + back*0.045
            # Cable: gentle S-curve behind the plug, unless a polyline is given.
            points = cable.get('points')
            if points is None:
                points = [plug_end + back*s*0.28 + side*0.02*math.sin(s*math.pi*2.0) for s in np.linspace(0.0, 1.0, 12)]
            cv2.polylines(self.table, [self.texture_pixel(points)], False, (25, 25, 25), 6, cv2.LINE_AA)
            body = np.array([tip + side*0.008, tip - side*0.008, plug_end - side*0.008, plug_end + side*0.008])
            cv2.fillPoly(self.table, [self.texture_pixel(body)], (25, 25, 25), cv2.LINE_AA)
            if self.labels:
                band = np.array([tip + back*0.012 + side*0.008, tip + back*0.012 - side*0.008,
                                 tip + back*0.032 - side*0.008, tip + back*0.032 + side*0.008])
                cv2.fillPoly(self.table, [self.texture_pixel(band)], LABEL_BGR[cable.get('type', 'usb_a')], cv2.LINE_AA)

    def take_cable(self, index):
        self.cables[index]['removed'] = True
        self.render_table()

    def box_local(self, x, y):
        c, s = math.cos(self.box_yaw), math.sin(self.box_yaw)
        dx, dy = x - self.box_center[0], y - self.box_center[1]
        return c*dx + s*dy, -s*dx + c*dy

    def render(self, shape, intrinsics, rotation, translation, depth_noise=0.0015):
        """Colour (BGR) and depth (m) for a camera at rotation/translation (optical to base)."""
        h, w = shape
        fx, fy, cx, cy = intrinsics
        v, u = np.indices((h, w), dtype=np.float32)
        rays = np.dstack(((u - cx)/fx, (v - cy)/fy, np.ones((h, w), np.float32))) @ np.asarray(rotation, np.float32).T
        origin = np.asarray(translation, np.float32)
        image = np.empty((h, w, 3), np.uint8)
        with np.errstate(divide='ignore', invalid='ignore'):
            t_table = -origin[2]/rays[..., 2]
        t_table[~(t_table > 0)] = np.inf
        # Ray against each box (slabs in its own frame); the nearest hit wins.
        half = (self.box_size[0]/2, self.box_size[1]/2)
        t = t_table.copy()
        on_box = np.zeros((h, w), bool)
        owner = np.zeros((h, w), np.int32)
        for number, (center, yaw) in enumerate(self.boxes):
            c, s = math.cos(yaw), math.sin(yaw)
            ox = c*(origin[0] - center[0]) + s*(origin[1] - center[1])
            oy = -s*(origin[0] - center[0]) + c*(origin[1] - center[1])
            dx, dy = c*rays[..., 0] + s*rays[..., 1], -s*rays[..., 0] + c*rays[..., 1]
            with np.errstate(divide='ignore', invalid='ignore'):
                near = np.max(np.stack([np.minimum((-half[0] - ox)/dx, (half[0] - ox)/dx),
                                        np.minimum((-half[1] - oy)/dy, (half[1] - oy)/dy),
                                        np.minimum((self.box_top - origin[2])/rays[..., 2], -origin[2]/rays[..., 2])]), axis=0)
                far = np.min(np.stack([np.maximum((-half[0] - ox)/dx, (half[0] - ox)/dx),
                                       np.maximum((-half[1] - oy)/dy, (half[1] - oy)/dy),
                                       np.maximum((self.box_top - origin[2])/rays[..., 2], -origin[2]/rays[..., 2])]), axis=0)
            hit_box = (far >= near) & (near > 0) & np.isfinite(near) & (near < t)
            t = np.where(hit_box, near, t)
            owner[hit_box] = number
            on_box |= hit_box
        hit = origin + rays*t[..., None]
        # Table texture.
        x0, x1, y0, y1 = self.bounds
        ix = np.clip(((np.nan_to_num(hit[..., 0], posinf=x1, neginf=x0) - x0)/self.RESOLUTION).astype(np.int32), 0, self.table.shape[1] - 1)
        iy = np.clip(((np.nan_to_num(hit[..., 1], posinf=y1, neginf=y0) - y0)/self.RESOLUTION).astype(np.int32), 0, self.table.shape[0] - 1)
        image[:] = self.table[iy, ix]
        # Box: light top, darker sides, black recessed port openings.
        top = on_box & (hit[..., 2] > self.box_top - 1e-3)
        image[on_box] = (150, 150, 150)
        image[top] = (210, 210, 205)
        depth = t.copy()  # Rays have optical z = 1, so t is the depth.
        openings = {'usb_a': (0.0125, 0.0045), 'rj45': (0.0145, 0.0115)}
        for number, (center, yaw) in enumerate(self.boxes):
            c, s = math.cos(yaw), math.sin(yaw)
            lx = c*(hit[..., 0] - center[0]) + s*(hit[..., 1] - center[1])
            ly = -s*(hit[..., 0] - center[0]) + c*(hit[..., 1] - center[1])
            for kind, offset in self.ports:
                long_side, short_side = openings[kind]
                hole = top & (owner == number) & (np.abs(lx - offset) < long_side/2) & (np.abs(ly) < short_side/2)
                image[hole] = (15, 15, 15)
                depth[hole] += 0.012
        depth = depth + self.rng.normal(0.0, depth_noise, depth.shape).astype(np.float32)
        depth[~np.isfinite(t)] = 0.0
        noise = self.rng.normal(0.0, 2.0, image.shape)
        return np.clip(image + noise, 0, 255).astype(np.uint8), depth.astype(np.float32)
