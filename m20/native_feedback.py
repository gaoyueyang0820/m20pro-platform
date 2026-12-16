"""Shared interpretation of native navigation evidence. No network or actuator I/O."""
import math
import time

from m20.platform_core import age_of


ACTIVE = (1, 2, 3, 5, 255)
IDLE = (0, 4)


def after(record, wall=None, monotonic=None, *, max_age=2.):
    """Use one clock domain. A timestamp from the future cannot authorize a transition."""
    if age_of(record) >= max_age:
        return False
    try:
        if 'monotonic_at' in record and monotonic is not None:
            return record['monotonic_at'] > monotonic
        return wall is not None and record.get('at', 0.) > wall
    except (ValueError, TypeError):
        return False


def stationary(record, wall=None, monotonic=None):
    motion = record.get('items', {}).get('MotionStatus', {})
    limits = (('LinearX', .08), ('LinearY', .08), ('OmegaZ', .12))
    return (after(record, wall, monotonic, max_age=.5)
            and isinstance(motion, dict)
            and all(type(motion.get(key)) in (float, int) and abs(motion[key]) < limit
                    for key, limit in limits))


def idle(record, allowed_values, wall=None, monotonic=None):
    status = record.get('items', {})
    return (after(record, wall, monotonic)
            and type(status.get('Status')) is int and status['Status'] in IDLE
            and (status.get('Value') is None or
                 type(status['Value']) is int and (status['Value'] == 0 or status['Value'] in allowed_values)))


def stop_receipt(record, request):
    if (not request or type(request.get('seq')) is not int or type(record.get('seq')) is not int
            or request['seq'] != record['seq']
            or not after(record, request.get('sent_at'), request.get('sent_monotonic'), max_age=1.)):
        return None
    code = record.get('items', {}).get('ErrorCode')
    return code == 0 if type(code) is int else None


def goal_result(records, value, wall=None, monotonic=None, *, max_age=2.):
    """Newest meaningful status wins. A bare ACK or general idle does not erase a result.

    For tied timestamps, a conflicting active/error result always blocks arrival.
    Only records for the currently dispatched value participate.
    """
    latest = None
    clock_offset = time.monotonic() - time.time()
    for row in records:
        if not after(row, wall, monotonic, max_age=max_age):
            continue
        fields = row.get('items', {})
        if type(fields.get('Value')) is not int or fields['Value'] != value:
            continue
        code, state = fields.get('ErrorCode', 0), fields.get('Status')
        if type(code) is not int or state is not None and type(state) is not int:
            continue
        if state == 255 or code == 0x2302:
            kind, priority = 'override', 3
        elif code not in (0, 12, 0x2300):
            kind, priority = 'failed', 2
        elif state in ACTIVE:
            kind, priority = 'active', 1
        elif (state in IDLE and code == 0x2300) or (state == 4 and code == 0):
            kind, priority = 'arrived', 0
        else:
            continue
        # Real records have monotonic_at. Use receive wall time only for legacy fixtures.
        stamp = row.get('monotonic_at')
        if stamp is None:
            stamp = row['at'] + clock_offset
        if latest is None or (stamp,priority) > latest[:2]:
            latest = (stamp, priority, kind, row)
    return latest[2:] if latest is not None else (None, None)


class WaypointProgress:
    """Bounded per-target progress, independent of the wall clock and pose oscillations.

    A new best distance, meaningful alignment or movement into previously unseen
    space is progress. Repeating an old segment alone cannot restart the timer.
    """
    def __init__(self):
        self.visited = set()
        self.best_distance = math.inf
        self.best_heading = math.inf
        self.last_position = None
        self.last_change = None

    def observe(self, position, distance, heading_error, now=None):
        now = time.monotonic() if now is None else now
        cell = tuple(math.floor(v/.20) for v in position)
        first = self.last_position is None
        advanced = self.best_distance - distance > .15
        aligned = self.best_heading - heading_error > .12
        moved = (first or (math.dist(position, self.last_position) > .15
                           and cell not in self.visited))
        if advanced:
            self.best_distance = distance
        if aligned:
            self.best_heading = heading_error
        if moved or advanced or aligned:
            self.last_position = tuple(position)
            self.last_change = now
            if len(self.visited) < 20000:
                self.visited.add(cell)
        return max(0., now - self.last_change), not first and (moved or advanced or aligned)
