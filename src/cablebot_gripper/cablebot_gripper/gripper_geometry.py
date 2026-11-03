"""Commanded jaw geometry for the double rack-and-pinion gripper. Nothing here is measured."""
import math

PINION_PITCH_RADIUS_M = 0.010  # 10 teeth, module 2: 20 mm pitch circle diameter.
RACKS = 2  # Both jaws move, so separation changes by 2 * radius per radian.
OPEN_WIDTH_M = 0.032
CLOSED_WIDTH_M = 0.0
# Bench-calibrated closed angle (gripper/prototype). The angle falls as the jaws open.
CLOSED_ANGLE_DEG = 150.0


def width_to_angle_deg(width_m):
    travel_rad = (width_m - CLOSED_WIDTH_M) / (RACKS * PINION_PITCH_RADIUS_M)
    return CLOSED_ANGLE_DEG - math.degrees(travel_rad)
