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

def relative_to_map_xy(robot_pose_xy_yaw, distance_m, bearing_rad):
    """Planar transform from base_link at observation stamp to map; candidate only.

    Caller supplies the validated, time-aligned TF-derived robot pose.
    """
    rx, ry, yaw = robot_pose_xy_yaw
    if not all(isfinite(v) for v in (rx, ry, yaw, distance_m, bearing_rad)):
        raise ValueError('non-finite observation')
    from math import pi
    if distance_m <= 0 or abs(bearing_rad) > pi:
        raise ValueError('invalid range or bearing')
    return rx + distance_m*cos(yaw+bearing_rad), ry + distance_m*sin(yaw+bearing_rad)


def follow_candidate(robot_xy, target_xy, stop_distance_m=1.0):
    """V3 standoff candidate. Not a validated or authorized Nav2 goal."""
    return approach_candidate(robot_xy, target_xy, stop_distance_m)
