"""Provided map-relative reference geometry; dimensions are in meters."""
import numpy as np


def with_headings(xy):
    xy = np.asarray(xy, dtype=float)
    delta = np.gradient(xy, axis=0)
    return np.column_stack((xy, np.arctan2(delta[:, 1], delta[:, 0])))


def generate(shape, length=None, radius=0.5, amplitude=0.2, cycles=2, spacing=0.025,
             track_length=0.9, track_radius=0.25,
             left_turn_before=1.0, left_turn_after=0.2,
             wave_length=None, line_length=None):
    # Explicit shape lengths override legacy callers' shared length argument.
    selected_length = wave_length if shape == 'wave' else line_length if shape == 'line' else None
    length = selected_length if selected_length is not None else (2.0 if length is None else length)
    if not np.isfinite([length, radius, amplitude, cycles, spacing]).all() or min(length, radius, spacing) <= 0 or amplitude < 0 or cycles < 1:
        raise ValueError("Invalid path dimensions")
    if shape in ('track', 'circle'):
        # 'circle' remains an alias for existing launch commands. Start with
        # the lower straight, then follow two left-turn semicircles for one lap.
        if not np.isfinite([track_length, track_radius]).all() or min(track_length, track_radius) <= 0:
            raise ValueError('Track length and radius must be finite and positive')
        straight_count = max(2, int(np.ceil(track_length / spacing)) + 1)
        arc_count = max(3, int(np.ceil(np.pi * track_radius / spacing)) + 1)
        x = np.linspace(0, track_length, straight_count)
        t = np.linspace(0, np.pi, arc_count)
        first = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
        right = np.column_stack((track_length + track_radius*np.sin(t),
                                 track_radius*(1-np.cos(t)), t))
        back = np.column_stack((x[::-1], np.full_like(x, 2*track_radius),
                                np.full_like(x, np.pi)))
        t = np.linspace(np.pi, 2*np.pi, arc_count)
        left = np.column_stack((track_radius*np.sin(t),
                                track_radius*(1-np.cos(t)), t))
        # Include junctions once and retain the final point to close the lap.
        path = np.vstack((first[:-1], right[:-1], back[:-1], left))
        path[-1, :2] = path[0, :2]
        return path
    elif shape == 'left_turn':
        if not np.isfinite([left_turn_before, left_turn_after]).all() or min(left_turn_before, left_turn_after) <= 0:
            raise ValueError('Left-turn straight distances must be finite and positive')
        x = np.linspace(0, left_turn_before, max(2, int(np.ceil(left_turn_before/spacing)) + 1))
        theta = np.linspace(0, np.pi/2, max(3, int(np.pi*radius/2/spacing)))
        straight = np.column_stack((x, np.zeros_like(x)))
        arc = np.column_stack((left_turn_before+radius*np.sin(theta), radius*(1-np.cos(theta))))
        y = np.linspace(
            radius, radius + left_turn_after,
            max(2, int(np.ceil(left_turn_after / spacing)) + 1),
        )
        after = np.column_stack((np.full_like(y, left_turn_before+radius), y))
        xy = np.vstack((straight[:-1], arc[:-1], after))
    elif shape in ('wave', 'line'):
        x = np.linspace(0, length, max(3, int(length/spacing)))
        y = amplitude * np.sin(2*np.pi*cycles*x/length) if shape == 'wave' else np.zeros_like(x)
        xy = np.column_stack((x, y))
    else:
        raise ValueError('Unknown path shape: '+shape)
    return with_headings(xy)


def place(path, start, align_tangent=True):
    # Waves use their local x axis (zero-amplitude centerline) as the heading.
    # Other shapes retain first-tangent alignment.
    angle = start[2] - path[0, 2] if align_tangent else start[2]
    c, s = np.cos(angle), np.sin(angle)
    result = path.copy()
    result[:, :2] = (path[:, :2]-path[0, :2]) @ np.array([[c,s],[-s,c]]) + start[:2]
    result[:, 2] += angle
    return result


def densify(points, spacing=0.025):
    points = np.asarray(points)
    parts = []
    for a, b in zip(points[:-1], points[1:]):
        count = max(1, int(np.ceil(np.linalg.norm(b-a)/spacing)))
        parts.append(np.linspace(a,b,count,endpoint=False))
    return with_headings(np.vstack(parts+[points[-1:]]))


def tracking_window(path, cursor, lookahead):
    """Provide a local suffix to the student's reference-selection method.

    A complete circle has coincident endpoints. Excluding distant segments
    prevents the nearest-waypoint search from choosing the finish at the start.
    The student still selects the target within this window on every update.
    """
    remaining = path[cursor:]
    if len(remaining) < 3:
        return remaining
    total_length = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1).sum()
    distance = min(max(2 * lookahead, 0.5), total_length / 2)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(remaining[:, :2], axis=0), axis=1))]
    end = min(len(remaining), max(2, int(np.searchsorted(arc, distance)) + 1))
    return remaining[:end]
