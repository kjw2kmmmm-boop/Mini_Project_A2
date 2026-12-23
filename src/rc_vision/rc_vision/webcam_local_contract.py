"""ROS-independent helpers for the interim webcam-only diagnostic interface."""
from math import isfinite
from pathlib import Path

LOCAL_FRAME = 'webcam_floor'
GLOBAL_FRAME = 'map'


def resolve_package_path(package_root, configured_path):
    """Resolve exactly the configured file; never search/fall back to a different model."""
    if not str(configured_path).strip():
        raise ValueError('Empty path')
    path = Path(configured_path).expanduser()
    if not path.is_absolute():
        path = Path(package_root) / path
    return str(path.resolve())


def normalize_class_name(name):
    return ''.join(ch for ch in str(name).casefold() if ch.isalnum())


def classify(name, target_names, dummy_names):
    """Explicit allow-lists; unknown or ambiguous classes never become RC Car."""
    key = normalize_class_name(name)
    targets = {normalize_class_name(x) for x in target_names}
    dummies = {normalize_class_name(x) for x in dummy_names}
    if not key or (key in targets and key in dummies):
        return 'unknown'
    if key in targets:
        return 'rc'
    if key in dummies:
        return 'dummy'
    return 'unknown'


def populate_detection_only(message, stamp, confidence=None):
    """Populate TargetMap as an INVALID map observation, never copy local XY.

    Keep the map endpoint's IDL and frame convention for Detection Alert.
    A missing map alignment must not produce an actionable global goal.
    """
    detected = confidence is not None and isfinite(confidence) and 0 <= confidence <= 1
    message.header.stamp = stamp
    message.header.frame_id = GLOBAL_FRAME
    message.detected = bool(detected)
    message.position_valid = False
    message.confidence = float(confidence) if detected else 0.0
    message.position.x = 0.0
    message.position.y = 0.0
    message.position.z = 0.0
    return message
