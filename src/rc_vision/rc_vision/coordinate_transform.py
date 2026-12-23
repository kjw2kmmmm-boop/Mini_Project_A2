"""Pixel -> local floor helpers; map/robot transforms need separate calibration."""
from math import isfinite


def normalize_homography(matrix):
    """Return a finite, non-singular 3x3 projective matrix (arbitrary scale removed)."""
    try:
        rows = tuple(tuple(float(v) for v in row) for row in matrix)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('Expected a numeric 3x3 homography') from exc
    if len(rows) != 3 or any(len(row) != 3 for row in rows):
        raise ValueError('Expected a numeric 3x3 homography')
    if not all(isfinite(v) for row in rows for v in row):
        raise ValueError('Non-finite homography')
    scale = max(abs(v) for row in rows for v in row)
    if scale == 0:
        raise ValueError('Zero homography')
    h = tuple(tuple(v / scale for v in row) for row in rows)
    (a, b, c), (d, e, f), (g, j, k) = h
    det = a * (e * k - f * j) - b * (d * k - f * g) + c * (d * j - e * g)
    if abs(det) <= 1e-12:
        raise ValueError('Singular or ill-conditioned homography')
    return h


def pixel_to_floor(u, v, calibration):
    """Project a pixel to the calibrated *local* floor plane, not SLAM map."""
    u, v = float(u), float(v)
    if not isfinite(u) or not isfinite(v):
        raise ValueError('Non-finite pixel')
    h = normalize_homography(calibration)
    terms = (h[2][0] * u, h[2][1] * v, h[2][2])
    w = sum(terms)
    if not isfinite(w) or abs(w) <= 1e-12 * sum(abs(x) for x in terms):
        raise ValueError('Projection denominator is zero or unstable')
    x = (h[0][0] * u + h[0][1] * v + h[0][2]) / w
    y = (h[1][0] * u + h[1][1] * v + h[1][2]) / w
    if not isfinite(x) or not isfinite(y):
        raise ValueError('Non-finite local coordinate')
    return x, y


def pixel_to_map(u, v, calibration):
    # Do not equate the local floor plane with the SLAM map.
    raise NotImplementedError('SLAM map alignment/approved pixel-to-map calibration required')


def relative_target(u, v, depth, camera_info, transform):
    # Return bearing_rad and distance_m from the agreed base_link reference.
    raise NotImplementedError('OAK-D calibration and depth/TF required')
