"""Pure-data guard helpers for future control adapters. No ROS or device access."""
from math import isfinite, pi

def fresh(stamp_s, now_s, timeout_s):
    """Strict age window; zero/future stamps and non-finite input are invalid."""
    if not all(isfinite(v) for v in (stamp_s, now_s, timeout_s)):
        return False
    return timeout_s > 0 and 0 < stamp_s <= now_s and now_s-stamp_s <= timeout_s

def valid_map(*, detected, position_valid, confidence, xyz, frame_id, stamp_s,
              now_s, timeout_s, min_confidence):
    return (
        detected and position_valid and frame_id == 'map'
        and 0 <= min_confidence <= confidence <= 1
        and len(xyz) == 3 and all(isfinite(v) for v in xyz)
        and fresh(stamp_s, now_s, timeout_s)
    )

def valid_relative(*, detected, distance_valid, confidence, bearing_rad,
                   distance_m, frame_id, stamp_s, now_s, timeout_s,
                   min_confidence):
    return (
        detected and distance_valid and frame_id == 'base_link'
        and 0 <= min_confidence <= confidence <= 1
        and isfinite(bearing_rad) and -pi <= bearing_rad <= pi
        and isfinite(distance_m) and distance_m > 0
        and fresh(stamp_s, now_s, timeout_s)
    )

def permit_mode(*, enabled, mode, mission_id, active_mission_id,
                motion_id, active_motion_id, stamp_s, now_s, timeout_s, receipt_age_s, safety_ok):
    """Pure rule only; real gate/robot feedback are not implemented here."""
    if (enabled and safety_ok and mission_id and mission_id == active_mission_id
        and motion_id and motion_id == active_motion_id
        and mode == 'NAV' and fresh(stamp_s, now_s, timeout_s)
        and isfinite(receipt_age_s) and 0 <= receipt_age_s <= timeout_s):
        return mode
    return 'STOP'

def verify_relative(*, distance_m, bearing_rad, target_distance_m,
                    distance_tolerance_m, bearing_tolerance_rad, min_safe_distance_m):
    """Geometry only: caller must first verify observation freshness and stop evidence."""
    vals = (distance_m, bearing_rad, target_distance_m, distance_tolerance_m,
            bearing_tolerance_rad, min_safe_distance_m)
    return (
        all(isfinite(v) for v in vals)
        and min_safe_distance_m > 0
        and target_distance_m >= min_safe_distance_m
        and distance_m >= min_safe_distance_m
        and 0 <= distance_tolerance_m < target_distance_m
        and 0 <= bearing_tolerance_rad <= pi
        and abs(distance_m-target_distance_m) <= distance_tolerance_m
        and abs(bearing_rad) <= bearing_tolerance_rad
    )
