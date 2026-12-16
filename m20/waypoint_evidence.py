"""Waypoint policy and JSON reports shared by native, platform and GOS routes."""
import math


class WaypointMismatch(ValueError):
    """A route may resume this waypoint only after a fresh approach."""


def kind(point):
    if point.get('station_action'):
        return 'station'
    return 'transit' if point.get('type', 1) == 0 else 'target'


def planning_tolerance(point):
    # Leave the follower's arrival window (18 cm at a stop, 25 cm in
    # transit) inside the requested waypoint's overall position tolerance.
    return {'station': 0., 'target': .07, 'transit': .40}[kind(point)]


def requested_yaw(point):
    return None if point.get('yaw_mode') == 'auto' else point.get('yaw')


def _pose(value):
    if value is None:
        return None
    x, y, yaw = ((value['x'], value['y'], value.get('yaw')) if isinstance(value, dict) else value)
    for v in [x, y] + ([] if yaw is None else [yaw]):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise WaypointMismatch('航点位置和朝向必须是有限数值')
    return dict(x=x, y=y, yaw=yaw)


def _offset(requested, pose, heading):
    if pose is None:
        return None, None
    distance = math.hypot(pose['x']-requested['x'], pose['y']-requested['y'])
    if heading is None or pose['yaw'] is None:
        return distance, None
    delta = pose['yaw'] - heading
    return distance, abs(math.atan2(math.sin(delta), math.cos(delta)))


def waypoint_report(index, point, planned=None, actual=None, *, reason=''):
    """Offsets are against the original waypoint, never a shifted substitute."""
    role = kind(point)
    requested = _pose(point)
    requested['yaw'] = requested_yaw(point)
    planned, actual = _pose(planned), _pose(actual)
    tolerance, angle = {'station': (.18, .14), 'target': (.25, .35), 'transit': (.65, None)}[role]
    heading = requested['yaw']
    if heading is None and planned:
        heading = planned['yaw']
    offset, rotation = _offset(requested, planned, requested['yaw'])
    measured, heading_error = _offset(requested, actual, heading)
    status = 'planned' if planned else 'unreachable'
    if planned and (offset > planning_tolerance(point)+1e-7 or
                    angle is not None and requested['yaw'] is not None and
                    (rotation is None or rotation > angle)):
        status = 'out_of_tolerance'
        reason = '规划点超出允许偏差，请重新核对航点'
    elif actual and planned:
        if measured > tolerance or angle is not None and heading is not None and (
                heading_error is None or heading_error > angle):
            status = 'out_of_tolerance'
            reason = '实测位置或朝向超出航点允许偏差，请重新接近目标'
        else:
            status = 'reached'
    if not reason and offset and offset > 1e-7:
        reason = '原位置机身空间不足，已在允许范围内调整停靠位置'
    return dict(index=index, type=point.get('type', 1), kind=role, requested=requested,
                planned=planned, actual=actual, offset_m=offset, yaw_offset_rad=rotation,
                actual_offset_m=measured, actual_yaw_offset_rad=heading_error,
                tolerance_m=tolerance, yaw_tolerance_rad=angle, reason=reason, status=status)


def record_waypoint(nav, row):
    """Update both the route ledger and its current preview under the owner's lock."""
    index = row['index']
    rows = {r['index']: r for r in nav.get('waypoint_reports', [])}
    rows[index] = row
    nav['waypoint_reports'] = [rows[i] for i in sorted(rows)]
    plan = nav.get('plan')
    if plan and plan.get('waypoint_reports'):
        plan['waypoint_reports'] = [row if r['index'] == index else r for r in plan['waypoint_reports']]
