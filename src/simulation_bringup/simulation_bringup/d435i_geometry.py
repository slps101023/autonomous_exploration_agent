"""Ideal pinhole depth processing for the simulated D435i (all lengths in metres)."""

import numpy as np
import cv2


def depth_to_uint16(depth, min_depth=0.195, max_depth=10.0, depth_scale=0.001):
    """Convert optical Z in metres to RealSense-style millimetres, with invalid=0."""
    valid = np.isfinite(depth) & (depth >= min_depth) & (depth <= max_depth)
    result = np.zeros(depth.shape, dtype=np.uint16)
    result[valid] = np.clip(np.rint(depth[valid] / depth_scale), 1, 65535).astype(np.uint16)
    return result


def align_depth_to_color_fast(depth, depth_k, color_k, color_shape,
                              translation, rotation, min_depth=0.195,
                              max_depth=10.0, depth_scale=0.001):
    """Register depth in C++ with calibrated SE(3) and nearest-depth occlusion.

    Pixel centers are projected with a nearest-Z buffer. Dilation is disabled
    so that invalid source measurements remain holes. Unobserved output pixels
    become zero after the unit conversion.
    """
    kd = np.asarray(depth_k, dtype=np.float64).reshape(3, 3)
    kc = np.asarray(color_k, dtype=np.float64).reshape(3, 3)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    transform[:3, 3] = translation
    valid = np.isfinite(depth) & (depth >= min_depth) & (depth <= max_depth)
    source = np.where(valid, depth, np.nan).astype(np.float32)
    height, width = color_shape
    registered = cv2.rgbd.registerDepth(
        kd, kc, None, transform, source, (width, height), depthDilation=False)
    return depth_to_uint16(registered, min_depth, max_depth, depth_scale)


def align_depth_to_color(depth, depth_k, color_k, color_shape, translation,
                         min_depth=0.195, max_depth=10.0, rotation=None,
                         depth_scale=0.001):
    """Reproject pixel footprints between parallel cameras with a Z buffer.

    Rotation and translation map depth optical coordinates into color optical
    coordinates. The output contains optical Z in the color frame.
    A source pixel covers a square bounded by its half-pixel corners at its
    measured Z. Rasterize that projected rectangle instead of just its center:
    the narrower color FOV otherwise leaves a regular grid of unassigned pixels.
    Keep the nearest Z where footprints overlap. Unobserved regions stay zero;
    no interpolation joins neighboring pixels across depth discontinuities.
    """
    kd = np.asarray(depth_k).reshape(3, 3)
    kc = np.asarray(color_k).reshape(3, 3)
    if kd[0, 0] <= 0 or kd[1, 1] <= 0 or kc[0, 0] <= 0 or kc[1, 1] <= 0:
        raise ValueError('Camera focal lengths must be positive')
    valid = np.isfinite(depth) & (depth >= min_depth) & (depth <= max_depth)
    v, u = np.nonzero(valid)
    z = depth[v, u].astype(np.float64)
    r = np.eye(3) if rotation is None else np.asarray(rotation).reshape(3, 3)
    points = np.stack(((u - kd[0, 2]) * z / kd[0, 0],
                       (v - kd[1, 2]) * z / kd[1, 1], z))
    x, y, z = r @ points + np.asarray(translation).reshape(3, 1)
    forward = (z >= min_depth) & (z <= max_depth)
    source_z = depth[v, u][forward].astype(np.float64)
    x, y, z = x[forward], y[forward], z[forward]
    u, v = u[forward], v[forward]
    # Project all four footprint corners to account for the calibrated rotation.
    corners_u = []
    corners_v = []
    for du, dv in ((-0.5, -0.5), (-0.5, 0.5), (0.5, -0.5), (0.5, 0.5)):
        corner = np.stack((((u + du - kd[0, 2]) * source_z / kd[0, 0]),
                           ((v + dv - kd[1, 2]) * source_z / kd[1, 1]), source_z))
        px, py, pz = r @ corner + np.asarray(translation).reshape(3, 1)
        corners_u.append(kc[0, 0] * px / pz + kc[0, 2])
        corners_v.append(kc[1, 1] * py / pz + kc[1, 2])
    left_edge, right_edge = np.min(corners_u, axis=0), np.max(corners_u, axis=0)
    top_edge, bottom_edge = np.min(corners_v, axis=0), np.max(corners_v, axis=0)
    height, width = color_shape
    # Include target pixel cells intersected by the projected source footprint.
    # Clip before computing loop bounds, including fully off-screen rectangles.
    left = np.clip(np.floor(left_edge + 0.5), 0, width).astype(np.int64)
    right = np.clip(np.ceil(right_edge - 0.5), -1, width - 1).astype(np.int64)
    top = np.clip(np.floor(top_edge + 0.5), 0, height).astype(np.int64)
    bottom = np.clip(np.ceil(bottom_edge - 0.5), -1, height - 1).astype(np.int64)
    inside = (left <= right) & (top <= bottom)
    left, right = left[inside], right[inside]
    top, bottom, z = top[inside], bottom[inside], z[inside]
    registered = np.full(height * width, np.inf, dtype=np.float64)
    if z.size:
        # Vectorize over all source pixels; typical D435i footprints are 2–3
        # target pixels per axis, avoiding a Python loop per depth sample.
        for dy in range(int(np.max(bottom - top)) + 1):
            rows = top + dy
            row_valid = rows <= bottom
            for dx in range(int(np.max(right - left)) + 1):
                cols = left + dx
                covered = row_valid & (cols <= right)
                np.minimum.at(registered, rows[covered] * width + cols[covered], z[covered])
    return depth_to_uint16(registered.reshape(height, width), min_depth, max_depth,
                           depth_scale)
