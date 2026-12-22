"""ROS-independent pinhole registration. All distances are metres."""
import math

import numpy as np


def offset_surface_xy(point, camera_origin, distance):
    """Estimate a landmark center behind the observed surface in the XY plane."""
    center = np.array(point, dtype=float)
    direction = center[:2] - camera_origin[:2]
    length = np.linalg.norm(direction)
    if length > 0:
        center[:2] += (distance / length) * direction
    return center


def rigid_transform(translation, quaternion):
    x, y, z, w = np.asarray(quaternion, dtype=float)
    norm = np.linalg.norm([x, y, z, w])
    if norm < 1e-12:
        raise ValueError('Invalid TF quaternion')
    x, y, z, w = np.array([x, y, z, w]) / norm
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    matrix[:3, 3] = translation
    return matrix


def register_depth(depth, depth_k, color_k, depth_to_color, color_shape,
                   minimum, maximum):
    """Backproject depth, transform, project, retaining the nearest Z per pixel."""
    dk = np.asarray(depth_k).reshape(3, 3)
    ck = np.asarray(color_k).reshape(3, 3)
    if min(dk[0, 0], dk[1, 1], ck[0, 0], ck[1, 1]) <= 0:
        raise ValueError('Invalid camera focal length')
    v, u = np.nonzero(np.isfinite(depth) & (depth >= minimum) & (depth <= maximum))
    z = depth[v, u]
    points = np.column_stack(((u - dk[0, 2]) * z / dk[0, 0],
                              (v - dk[1, 2]) * z / dk[1, 1], z))
    points = points @ depth_to_color[:3, :3].T + depth_to_color[:3, 3]
    points = points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
    h, w = color_shape
    output = np.full(h * w, np.inf)
    if len(points):
        projected = points @ ck.T
        px = np.rint(projected[:, 0] / projected[:, 2]).astype(int)
        py = np.rint(projected[:, 1] / projected[:, 2]).astype(int)
        inside = (px >= 0) & (px < w) & (py >= 0) & (py < h)
        np.minimum.at(output, py[inside] * w + px[inside], points[inside, 2])
    return output.reshape(h, w)


def sample_target(registered, box, color_k, min_pixels=3):
    """Sample the inner half of the box; output is a visible surface point, not grasp pose."""
    x1, y1, x2, y2 = box
    h, w = registered.shape
    left = max(0, int(np.ceil(x1 + (x2 - x1) * 0.25)))
    right = min(w, int(np.ceil(x2 - (x2 - x1) * 0.25)))
    top = max(0, int(np.ceil(y1 + (y2 - y1) * 0.25)))
    bottom = min(h, int(np.ceil(y2 - (y2 - y1) * 0.25)))
    roi = registered[top:bottom, left:right]
    vv, uu = np.nonzero(np.isfinite(roi))
    if len(uu) < min_pixels:
        raise ValueError('Not enough valid registered depth pixels inside target')
    z = roi[vv, uu]
    k = np.asarray(color_k).reshape(3, 3)
    points = np.column_stack(((uu + left - k[0, 2]) * z / k[0, 0],
                             (vv + top - k[1, 2]) * z / k[1, 1], z))
    return np.median(points, axis=0), len(points)


class InsufficientDepth(ValueError):
    def __init__(self, message, region):
        super().__init__(message)
        self.region = region


def sample_aligned_depth(depth, box, color_k, color_d, color_model,
                         depth_k, depth_d, depth_model, minimum, maximum, min_pixels,
                         *, roi_half=0, use_box=False, use_grasp_roi=False):
    """Sample aligned Depth, with direct pixel sampling when requested."""
    import cv2

    def calibration(k, d, model):
        k = np.asarray(k, dtype=np.float64).reshape(3, 3)
        d = np.asarray(d, dtype=np.float64)
        if not np.isfinite(k).all() or not np.isfinite(d).all() or min(k[0, 0], k[1, 1]) <= 0:
            raise ValueError('Invalid aligned camera calibration')
        if not np.any(np.abs(d) > 1e-8):
            return k, None
        if model not in ('plumb_bob', 'rational_polynomial') or len(d) not in (4, 5, 8):
            raise ValueError(f'Unsupported aligned camera distortion: {model} ({len(d)} coefficients)')
        return k, d

    ck, cd = calibration(color_k, color_d, color_model)
    x1, y1, x2, y2 = box
    h, w = depth.shape
    if roi_half or use_box or use_grasp_roi:
        # Keep the grasp point as the ray used for the reported XYZ.
        cx = min(w - 1, max(0, round((x1 + x2) / 2)))
        cy = min(h - 1, max(0, round(y1 + .72 * (y2 - y1))))
        if use_box or use_grasp_roi:
            left, right = max(0, int(np.ceil(x1))), min(w, int(np.ceil(x2)))
            top, bottom = max(0, int(np.ceil(y1))), min(h, int(np.ceil(y2)))
            if use_grasp_roi and not use_box:
                top = max(top, math.ceil(cy - (y2 - y1) / 2))
        else:
            half_w = max(roi_half, int((x2 - x1) * .15))
            half_h = max(roi_half, int((y2 - y1) * .15))
            left, right = max(0, cx - half_w), min(w, cx + half_w)
            top, bottom = max(0, cy - half_h), min(h, cy + half_h)
        if left >= right or top >= bottom:
            raise ValueError('Empty aligned depth measurement area')
        roi = depth[top:bottom, left:right]
        valid = roi[np.isfinite(roi) & (roi > 0) & (roi > minimum) & (roi < maximum)]
        if valid.size < min_pixels:
            finite = np.isfinite(roi)
            nonpositive = np.count_nonzero(finite & (roi <= 0))
            nonfinite = np.count_nonzero(~finite)
            outside = roi.size - valid.size - nonpositive - nonfinite
            raise InsufficientDepth(
                f'Not enough valid aligned depth pixels: {valid.size}/{roi.size}, need {min_pixels}; '
                f'nonpositive={nonpositive}, nonfinite={nonfinite}, outside_range={outside}',
                (left, top, right, bottom))
        if use_box:
            height, width = roi.shape
            inner = roi[height // 4:height - height // 4, width // 4:width - width // 4]
            inner_valid = inner[np.isfinite(inner) & (
                inner > 0) & (inner > minimum) & (inner < maximum)]
            if inner_valid.size >= min_pixels:
                valid = inner_valid
        z = float(np.median(valid))
        x, y = cv2.undistortPoints(np.array([[[cx, cy]]], dtype=np.float64), ck, cd)[0, 0]
        return np.array([x * z, y * z, z]), int(valid.size)

    dk, dd = calibration(depth_k, depth_d, depth_model)
    left, right = max(0, int(np.ceil(.75 * x1 + .25 * x2))
                      ), min(w, int(np.ceil(.25 * x1 + .75 * x2)))
    top, bottom = max(0, int(np.ceil(.75 * y1 + .25 * y2))
                      ), min(h, int(np.ceil(.25 * y1 + .75 * y2)))
    if left >= right or top >= bottom:
        raise ValueError('Empty target ROI')
    u, v = np.meshgrid(np.arange(left, right), np.arange(top, bottom))
    pixels = np.column_stack((u.ravel(), v.ravel())).astype(np.float64)
    rays = cv2.undistortPoints(pixels.reshape(-1, 1, 2), ck, cd).reshape(-1, 2)
    rays = np.column_stack((rays, np.ones(len(rays))))
    projected = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), dk, dd)[0].reshape(-1, 2)
    inside = (np.isfinite(projected).all(axis=1) & (projected[:, 0] >= 0) &
              (projected[:, 0] < w - .5) & (projected[:, 1] >= 0) & (projected[:, 1] < h - .5))
    uv = np.rint(projected[inside]).astype(int)
    uv, unique = np.unique(uv, axis=0, return_index=True)
    z = depth[uv[:, 1], uv[:, 0]]
    valid = np.isfinite(z) & (z > 0) & (z >= minimum) & (z <= maximum)
    if np.count_nonzero(valid) < min_pixels:
        raise ValueError('Not enough valid aligned depth pixels inside target')
    return np.median(rays[inside][unique][valid] * z[valid, None], axis=0), int(np.count_nonzero(valid))


def track_box(depth, box, previous_z):
    """Recover a recent detection from registered depth without updating the map."""
    import cv2

    left, top, right, bottom = box
    w, h = right - left, bottom - top
    cx, cy = (left + right) / 2, (top + bottom) / 2
    if min(w, h) < 4:
        return None
    dx, dy = max(50, 2 * w), max(32, 1.5 * h)
    x0, y0 = max(0, int(cx - dx)), max(0, int(cy - dy))
    roi = depth[y0:int(cy + dy), x0:int(cx + dx)]
    if not roi.size:
        return None
    # In the downward wrist view, use the surrounding floor at the same image row.
    valid = np.isfinite(roi) & (roi > .15) & (roi < 2.5)
    rows = valid.sum(axis=1) > roi.shape[1] / 2
    floor = np.zeros((len(roi), 1))
    floor[rows, 0] = np.nanmedian(np.where(valid[rows], roi[rows], np.nan), axis=1)
    mask = valid & (roi < floor - .006) & (np.abs(roi - previous_z) < .065)
    _, _, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    candidates = []
    for x, y, width, height, area in stats[1:].tolist():
        if not (.4*w <= width <= 1.8*w and .25*h <= height <= 2*h and area >= max(12, .12*w*h)):
            continue
        x, y = x + x0, y + y0
        shift = np.hypot((x + width/2 - cx) / max(24, w), (y + height/2 - cy) / max(20, h))
        if shift <= .95:
            candidates.append((shift, [x, y, x + width, y + height]))
    candidates.sort()
    if not candidates or (len(candidates) > 1 and candidates[1][0] - candidates[0][0] < .25):
        return None
    return candidates[0][1]
