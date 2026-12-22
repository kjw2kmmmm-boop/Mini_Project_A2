"""Geometry helper: candidate only; callers must verify the costmap."""
from math import atan2, cos, sin, hypot, isfinite

def approach_candidate(robot_xy, target_xy, offset_m):
    rx, ry = robot_xy
    tx, ty = target_xy
    if not all(isfinite(v) for v in (rx, ry, tx, ty, offset_m)):
        raise ValueError('non-finite coordinate')
    if offset_m <= 0 or hypot(tx-rx, ty-ry) <= offset_m:
        raise ValueError('invalid offset or already within approach radius')
    yaw = atan2(ty-ry, tx-rx)
    return tx-offset_m*cos(yaw), ty-offset_m*sin(yaw), yaw
