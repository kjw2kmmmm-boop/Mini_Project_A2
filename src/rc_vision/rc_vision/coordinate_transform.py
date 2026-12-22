"""Team template: pixel/floor -> map and camera depth -> base_link."""
def pixel_to_map(u, v, calibration):
    # Use calibrated floor/map correspondences. Reject unknown calibration.
    raise NotImplementedError('External webcam calibration required')

def relative_target(u, v, depth, camera_info, transform):
    # Return bearing_rad and distance_m from the agreed base_link reference.
    raise NotImplementedError('OAK-D calibration and depth/TF required')
