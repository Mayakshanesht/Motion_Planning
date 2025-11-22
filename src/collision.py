import numpy as np
from .utils import VEHICLE_LENGTH, VEHICLE_WIDTH


def get_vehicle_corners(v):
    L, W = VEHICLE_LENGTH, VEHICLE_WIDTH
    yaw = getattr(v, 'yaw', 0.0)
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    rect = np.array([[-L/2, -W/2], [L/2, -W/2], [L/2, W/2], [-L/2, W/2]])
    corners = (R @ rect.T).T
    corners[:, 0] += v.x
    corners[:, 1] += v.y
    return corners


def _project(axis, corners):
    proj = corners @ axis
    return float(np.min(proj)), float(np.max(proj))


def rects_intersect(v1, v2):
    c1 = get_vehicle_corners(v1)
    c2 = get_vehicle_corners(v2)
    axes = []
    for i in range(2):
        e = c1[(i + 1) % 4] - c1[i]
        n = e / (np.linalg.norm(e) + 1e-9)
        axes.append(n)
    for i in range(2):
        e = c2[(i + 1) % 4] - c2[i]
        n = e / (np.linalg.norm(e) + 1e-9)
        axes.append(n)
    for a in axes:
        min1, max1 = _project(a, c1)
        min2, max2 = _project(a, c2)
        if max1 < min2 or max2 < min1:
            return False
    return True
