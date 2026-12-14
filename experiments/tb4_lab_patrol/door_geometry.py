"""Classify a known doorway using its map plane and registered RGB-D depth."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class DoorResult:
    state: str
    detail: str
    corners: tuple = ()
    valid: float = 0.0
    near: float = 0.0
    far: float = 0.0


def transform_points(points, transform):
    rotation = transform.rotation
    q = np.array([rotation.x, rotation.y, rotation.z, rotation.w], dtype=float)
    normal = np.linalg.norm(q)
    if not np.isfinite(normal) or normal < 1e-6:
        raise ValueError("相机 TF 旋转无效")
    qx, qy, qz, qw = q / normal
    quaternion_axis = np.array([qx, qy, qz])
    cross = np.cross(quaternion_axis, points)
    rotated = points + 2 * (qw * cross + np.cross(quaternion_axis, cross))
    offset = np.array([transform.translation.x, transform.translation.y, transform.translation.z])
    return rotated + offset


def inspect(depth_m, intrinsics, door_corners_optical):
    """Depth is optical Z in metres. Only valid returns count as open evidence."""
    fx, fy, cx, cy = intrinsics
    height, width = depth_m.shape
    xyz = np.asarray(door_corners_optical, dtype=float)
    if not np.isfinite(xyz).all() or min(fx, fy) <= 0 or (xyz[:, 2] < 0.30).any():
        return DoorResult("unknown", "门在相机后方或太近")
    u = fx * xyz[:, 0] / xyz[:, 2] + cx
    v = fy * xyz[:, 1] / xyz[:, 2] + cy
    vertices = np.column_stack([u, v]).round().astype(np.int32)
    if (u < 3).any() or (v < 3).any() or (u >= width - 3).any() or (v >= height - 3).any():
        return DoorResult("unknown", "门洞未完整进入深度画面")
    corners = tuple(tuple(map(int, row)) for row in vertices)
    if abs(cv2.contourArea(vertices)) < 1500:
        return DoorResult("unknown", "门洞太小或视线过于倾斜", corners)

    mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillConvexPoly(mask, vertices, 1)
    mask = cv2.erode(mask, np.ones((7, 7), dtype=np.uint8))
    yy, xx = np.where(mask)
    normal = np.cross(xyz[1] - xyz[0], xyz[3] - xyz[0])
    rays = np.column_stack([(xx - cx) / fx, (yy - cy) / fy, np.ones(len(xx))])
    with np.errstate(divide="ignore", invalid="ignore"):
        plane_depth = (normal @ xyz[0]) / (rays @ normal)
    measured = depth_m[yy, xx]
    valid = np.isfinite(measured) & (measured > 0.25) & (measured < 7.0) & np.isfinite(plane_depth)
    difference = measured - plane_depth
    near = valid & (np.abs(difference) <= 0.17)
    far = valid & (difference >= 0.32)
    occluded = valid & (difference <= -0.24)
    if not len(yy):
        return DoorResult("unknown", "门洞有效范围太小", corners)
    valid_fraction, near_fraction, far_fraction = (float(a.mean()) for a in (valid, near, far))
    state, detail = "unknown", "深度证据不一致"
    if valid_fraction < 0.70 or occluded.mean() > 0.17:
        detail = "深度缺失或门前有遮挡"
    elif near_fraction >= 0.75 and far_fraction < 0.10:
        state, detail = "closed", "门板在门线处连续覆盖门洞"
    elif far_fraction >= 0.64 and near_fraction < 0.20:
        state, detail = "open", "门洞大部分有有效的门后深度回波"
    elif near_fraction >= 0.22 and far_fraction >= 0.24:
        # An opening should span heights, not be a small isolated reflection.
        middle = (v.min() + v.max()) / 2
        if all((far[band].mean() >= 0.15) for band in (yy < middle, yy >= middle) if band.any()):
            state, detail = "ajar", "门板与门后空间在多行深度中同时可见"
    return DoorResult(state, detail, corners, valid_fraction, near_fraction, far_fraction)
