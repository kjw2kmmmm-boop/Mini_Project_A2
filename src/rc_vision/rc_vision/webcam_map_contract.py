"""Pure webcam map calibration and observation helpers (no ROS/OpenCV imports)."""
import hashlib
import json
from math import hypot, isfinite
from pathlib import Path
from tempfile import NamedTemporaryFile

from rc_vision.coordinate_transform import normalize_homography, pixel_to_map

MAP_FRAME = 'map'


def resolve_package_path(package_root, configured_path):
    """Resolve exactly the configured file, never fall back to another model."""
    if not str(configured_path).strip():
        raise ValueError('Empty path')
    path = Path(configured_path).expanduser()
    return str((path if path.is_absolute() else Path(package_root) / path).resolve())


def normalize_class_name(name):
    return ''.join(ch for ch in str(name).casefold() if ch.isalnum())


def classify(name, target_names, dummy_names):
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


def _cross(a, b, p):
    return ((b[0] - a[0]) * (p[1] - a[1])
            - (b[1] - a[1]) * (p[0] - a[0]))


def quadrilateral(points):
    """Exactly four finite vertices in strict convex cyclic order."""
    try:
        pts = tuple(tuple(float(v) for v in p) for p in points)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('Expected four XY points') from exc
    if len(pts) != 4 or any(len(p) != 2 or not all(map(isfinite, p)) for p in pts):
        raise ValueError('Expected four finite XY points')
    signs = [_cross(pts[i], pts[(i+1) % 4], pts[(i+2) % 4]) for i in range(4)]
    if not (all(c > 1e-9 for c in signs) or all(c < -1e-9 for c in signs)):
        raise ValueError('Reference polygon must be strictly convex and ordered')
    return pts


def inside_polygon(point, polygon):
    p = tuple(float(v) for v in point)
    if len(p) != 2 or not all(map(isfinite, p)):
        return False
    signs = [_cross(polygon[i], polygon[(i+1) % 4], p) for i in range(4)]
    return all(c >= -1e-8 for c in signs) or all(c <= 1e-8 for c in signs)


def validate_calibration(data, *, map_id, camera_id, image_size, map_points):
    """Check provenance/geometry only; not an independent physical accuracy test."""
    if (not map_id.strip() or data.get('schema_version') != 1
            or data.get('frame_id') != MAP_FRAME or data.get('map_id') != map_id
            or data.get('camera_id') != camera_id
            or tuple(data.get('image_size', ())) != tuple(image_size)):
        raise ValueError('Calibration identity (map/camera/resolution) mismatch')
    pixels = quadrilateral(data['pixel_points'])
    world = quadrilateral(data['map_points'])
    if world != quadrilateral(map_points):
        raise ValueError('Configured map reference points changed')
    width, height = image_size
    if any(not (0 <= x < width and 0 <= y < height) for x, y in pixels):
        raise ValueError('Reference pixel outside image')
    h = normalize_homography(data['homography'])
    # A projective pole must not intersect the calibrated quadrilateral.
    den = [h[2][0]*x + h[2][1]*y + h[2][2] for x, y in pixels]
    if not (all(w > 1e-12 for w in den) or all(w < -1e-12 for w in den)):
        raise ValueError('Projection pole intersects reference area')
    for pixel, expected in zip(pixels, world):
        x, y = pixel_to_map(*pixel, h)
        if hypot(x-expected[0], y-expected[1]) > .001:
            raise ValueError('Homography does not reproduce reference points')
    return h, pixels


def read_calibration(path, **identity):
    raw = Path(path).read_bytes()
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError('Expected a map calibration JSON object')
    h, polygon = validate_calibration(data, **identity)
    return h, polygon, hashlib.sha256(raw).hexdigest()


def save_calibration(path, *, map_id, camera_id, image_size, map_points, pixel_points, homography):
    identity = dict(map_id=map_id, camera_id=camera_id, image_size=image_size, map_points=map_points)
    data = dict(schema_version=1, frame_id=MAP_FRAME, **identity,
                pixel_points=pixel_points, homography=normalize_homography(homography))
    validate_calibration(data, **identity)
    path = Path(path)
    if path.suffix != '.json':
        raise ValueError('Map calibration must use a JSON path, not a legacy matrix file')
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = (json.dumps(data, indent=2, allow_nan=False) + '\n').encode('utf-8')
    # Atomic replacement; interrupted writes cannot look like a valid calibration.
    tmp = None
    try:
        with NamedTemporaryFile(dir=path.parent, delete=False) as f:
            tmp = Path(f.name)
            f.write(raw)
        tmp.replace(path)
    finally:
        if tmp is not None and tmp.exists():
            tmp.unlink()
    return read_calibration(path, **identity)


def calibration_approved(digest, approved_digest, explicit_camera):
    """Operator-approved exact file only; auto-probed camera is diagnostic."""
    return bool(explicit_camera and digest and len(digest) == 64
                and digest == approved_digest.strip().lower())


def populate_target_map(message, stamp, *, confidence=None, position=None, approved=False):
    """Preserve detection independently of the approved position; never leak invalid XY."""
    detected = confidence is not None and isfinite(confidence) and 0 <= confidence <= 1
    valid = bool(approved and detected and position is not None
                 and len(position) == 2 and all(map(isfinite, position)))
    message.header.stamp = stamp
    message.header.frame_id = MAP_FRAME
    message.detected = bool(detected)
    message.position_valid = valid
    message.confidence = float(confidence) if detected else 0.0
    message.position.x = float(position[0]) if valid else 0.0
    message.position.y = float(position[1]) if valid else 0.0
    message.position.z = 0.0
    return message
