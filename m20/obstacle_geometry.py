"""Validate body-frame samples against the 20 cm cells produced by sensing."""
import math

RESOLUTION = .2
# Six metres of source data plus two cells of translated recovery preview.
MAX_CELL = math.ceil(6 / RESOLUTION) + 2
# Both sensing backends round extrema to four decimal places, in metres.
ROUNDING = .00005 + 1e-9


def validate_cells(scan):
    resolution = scan.get('resolution', RESOLUTION)
    if (isinstance(resolution, bool) or not isinstance(resolution, (int, float))
            or not math.isclose(resolution, RESOLUTION, abs_tol=1e-9)
            or scan.get('frame_id', 'base_link') != 'base_link'):
        raise ValueError('局部观测需要机身坐标系和 0.2 米栅格')
    for key in ('obstacles', 'floor', 'measured_floor'):
        if key not in scan and key != 'obstacles':
            continue
        rows = scan.get(key)
        if not isinstance(rows, (tuple, list, set)) or any(
                not isinstance(p, (tuple, list)) or len(p) != 2
                or type(p[0]) is not int or type(p[1]) is not int
                or abs(p[0]) > MAX_CELL or abs(p[1]) > MAX_CELL
                for p in rows):
            raise ValueError('局部观测栅格需要测量范围内成对的整数编号')


def precise_bounds(scan):
    """Invalid rectangles lose all sub-cell privileges, never occupied cells."""
    import numpy as np
    validate_cells(scan)
    if scan.get('geometry_version') != 2:
        return None
    cells = scan['obstacles']
    rows = scan.get('obstacle_bounds', [])
    if (not isinstance(cells, (tuple, list)) or not isinstance(rows, (tuple, list))
            or len(rows) != len(cells)):
        return None
    if not rows:
        return np.empty((0, 4), float)
    try:
        for row, (ix, iy) in zip(rows, cells):
            if not isinstance(row, (list, tuple)) or len(row) != 4 or any(
                    isinstance(v, bool) or not isinstance(v, (float, int)) for v in row):
                return None
            left, bottom, right, top = row
            if not ((ix-.5)*RESOLUTION-ROUNDING <= left <= right <= (ix+.5)*RESOLUTION+ROUNDING
                    and (iy-.5)*RESOLUTION-ROUNDING <= bottom <= top <= (iy+.5)*RESOLUTION+ROUNDING):
                return None
        return np.asarray(rows, dtype=float)
    except (TypeError, OverflowError, ValueError):
        return None
