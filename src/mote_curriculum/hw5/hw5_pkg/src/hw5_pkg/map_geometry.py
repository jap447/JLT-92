"""Map conversion and conservative circular footprint checks (provided support)."""
import numpy as np


def yaw(q):
    return np.arctan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def world_to_map(poses, info, out=None):
    poses = np.atleast_2d(np.asarray(poses, dtype=float))
    result = poses.copy()
    angle = yaw(info.origin.orientation)
    c, s = np.cos(angle), np.sin(angle)
    result[:, :2] = (poses[:, :2] - [info.origin.position.x, info.origin.position.y]) @ np.array([[c, -s], [s, c]]) / info.resolution
    if poses.shape[1] >= 3:
        result[:, 2] = poses[:, 2] - angle
    if out is not None:
        out[:] = result
        return out
    return result


def map_to_world(points, info):
    angle = yaw(info.origin.orientation)
    c, s = np.cos(angle), np.sin(angle)
    return np.asarray(points)[:, :2] * info.resolution @ np.array([[c, s], [-s, c]]) + [info.origin.position.x, info.origin.position.y]


def free_centers(grid, resolution, radius):
    from scipy.ndimage import distance_transform_edt
    # Pad with occupied cells so that map borders are blocked too. Include a
    # cell diagonal to cover center-to-cell and subcell pose uncertainty.
    free = np.pad(np.asarray(grid) == 0, 1, constant_values=False)
    clearance = distance_transform_edt(free)[1:-1, 1:-1] * resolution
    return clearance > radius + np.sqrt(2) * resolution


def collides(poses, free, info):
    pixels = np.floor(world_to_map(poses, info)[:, :2]).astype(int)
    x, y = pixels.T
    inside = (x >= 0) & (x < free.shape[1]) & (y >= 0) & (y < free.shape[0])
    collision = np.ones(len(pixels), dtype=bool)
    collision[inside] = ~free[y[inside], x[inside]]
    return collision


def allow_start_clearance(start, grid, free, info, radius):
    """Relax inflation locally around a free start center, never occupied cells."""
    result = free.copy()
    if collides([start], np.asarray(grid) == 0, info)[0]:
        return result
    if not collides([start], free, info)[0]:
        return result
    pixel = world_to_map([start], info)[0, :2]
    y, x = np.ogrid[:free.shape[0], :free.shape[1]]
    # Match inflation's cell-diagonal allowance; use cell centers for distance.
    reach = radius / info.resolution + np.sqrt(2)
    nearby = (x + 0.5 - pixel[0])**2 + (y + 0.5 - pixel[1])**2 <= reach**2
    result[nearby & (np.asarray(grid) == 0)] = True
    return result


def endpoint_diagnostic(label, pose, grid, free, info):
    """Describe one endpoint without hiding an invalid start behind its goal."""
    pixel = world_to_map([pose], info)[0, :2]
    location = '{} at map ({:.3f}, {:.3f}) m'.format(label, pose[0], pose[1])
    if not np.isfinite(pixel).all():
        return location + ': non-finite coordinates'
    x, y = np.floor(pixel).astype(int)
    location += ', cell ({}, {})'.format(x, y)
    if not (0 <= y < free.shape[0] and 0 <= x < free.shape[1]):
        return location + ': outside map bounds; check localization and map origin'
    value = grid[y, x]
    if value < 0:
        return location + ': unknown map cell'
    if value != 0:
        return location + ': occupied/non-free map cell (value {})'.format(value)
    if not free[y, x]:
        return location + ': free center cell, but insufficient footprint clearance from obstacles, unknown cells or map boundary'
    return location + ': footprint-clear'
