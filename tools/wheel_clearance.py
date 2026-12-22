"""Offline planar LIMO tire-width estimates. Never supplies driving inputs."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from .course_check import APPROACH, CourseCheck, MERGE, bend, wheel_dimensions
from .route_check import CENTER_X, HALF_WIDTH, RADIUS, RouteCheck

NAMES = ('front_left', 'front_right', 'rear_left', 'rear_right')


def wheel_points(poses, angles):
    """Two ends of each projected tire contact line, shape (time, 4, 2, 2).

    Hub joints sit at +/-track/2. The tire cylinder extends outwards by
    wheel_length. The right hinge has a flipped frame AND a negative axis.
    """
    base, track, width = wheel_dimensions()
    side = np.array([1, -1, 1, -1])
    longitudinal = np.array([1, 1, -1, -1])*base/2
    yaw = poses[:, 2:3]
    x = poses[:, :1] + longitudinal*np.cos(yaw) - side*track/2*np.sin(yaw)
    y = poses[:, 1:2] + longitudinal*np.sin(yaw) + side*track/2*np.cos(yaw)
    a = yaw + np.column_stack((angles, np.zeros_like(angles)))
    inner = np.stack((x, y), axis=-1)
    outer = np.stack((x-side*width*np.sin(a), y+side*width*np.cos(a)), axis=-1)
    return np.stack((inner, outer), axis=2)


def offsets(points, reference):
    """Signed normal distance to the nearest line segment, positive to the left."""
    start = np.asarray(reference[:-1])
    delta = np.diff(reference, axis=0)
    length = np.linalg.norm(delta, axis=1)
    unit = delta/length[:, None]
    flat = points.reshape(-1, 2)
    result = np.empty(len(flat))
    for i in range(0, len(flat), 1024):
        diff = flat[i:i+1024, None, :] - start
        along = np.clip(np.einsum('ijk,jk->ij', diff, unit), 0, length)
        residual = diff-along[:, :, None]*unit
        norm = np.einsum('ijk,ijk->ij', residual, residual)
        index = norm.argmin(axis=1)
        rows = np.arange(len(index))
        dx, dy = diff[rows, index].T
        ux, uy = unit[index].T
        result[i:i+len(index)] = np.copysign(np.sqrt(norm[rows, index]), ux*dy-uy*dx)
    return result.reshape(points.shape[:-1])


def summarize(times, errors, end_time):
    # Use the next segment boundary for intervals spanning a transition.
    gaps = HALF_WIDTH - np.abs(errors).max(axis=2)
    count = (gaps < 0).sum(axis=1)
    two = count >= 2
    starts, = np.where(np.diff(np.r_[0, two, 0]) == 1)
    ends, = np.where(np.diff(np.r_[0, two, 0]) == -1)
    intervals = [(float(times[i]), float(times[j] if j < len(times) else end_time))
                 for i, j in zip(starts, ends)]
    return dict(samples=len(times), two_outside=int(two.sum()), intervals_s=intervals,
                two_outside_s=sum(b-a for a, b in intervals),
                min_gap_m=dict(zip(NAMES, gaps.min(axis=0).tolist())),
                left_excess_m=max(0., float(errors.max()-HALF_WIDTH)),
                right_excess_m=max(0., float(-errors.min()-HALF_WIDTH)))


def measure(directory):
    report = json.loads((directory/'summary.json').read_text())
    course = report.get('course', False)
    opts = dict(lateral_cm=report['lateral_cm'], heading_deg=report['heading_deg'])
    judge = (CourseCheck(report['route'], report['spawn'], **opts) if course else
             RouteCheck(report['route'], report['spawn'], roundabout=True, **opts))
    judge.check_start(*report['start_pose'])
    with (directory/'trajectory.csv').open(newline='') as f:
        for row in csv.DictReader(f):
            if judge.done:
                raise ValueError('Unexpected samples after verdict')
            judge.observe(*(float(row[k]) for k in ('sim_s', 'x_m', 'y_m', 'yaw_rad')))
    events = report['events']
    if (not judge.report()['route_ok'] or not report['route_ok']
            or judge.report()['events'] != events):
        raise ValueError('Trajectory must reproduce a successful run')
    trajectory = np.asarray(judge.trace)
    t = trajectory[:, 0]
    joints = directory/'joints.csv'
    angles = np.zeros((len(t), 2))
    source = 'straight_approximation'
    if joints.is_file() and report.get('joint_samples'):
        raw = np.loadtxt(joints, delimiter=',', skiprows=1, ndmin=2)
        if (raw.shape != (report['joint_samples'], 3) or not np.isfinite(raw).all()
                or np.any(np.diff(raw[:, 0]) < 0) or raw[0, 0] > .2 or raw[-1, 0] < t[-1]-.2
                or np.any(np.diff(raw[:, 0]) > .2)):
            raise ValueError('Incomplete joint time series')
        for col in range(2):
            angles[:, col] = np.interp(t, raw[:, 0], raw[:, col+1])
        source = 'joint_states'
    points = wheel_points(trajectory[:, 1:4], angles)
    xy = trajectory[:, 1:3]
    # At the north tangent the exit and ring coincide. Use the last
    # eastward crossing of the centre meridian before leaving the ring.
    north = np.where((t >= events['lap']) & (t < events['leave']) & (xy[:, 0] <= CENTER_X))[0]
    if not north.size:
        raise ValueError('Missing exit tangent')
    tangent = t[north[-1]]
    exit_end = events['exit'] if course else math.inf
    ranges = [('approach', -1, events['join'], APPROACH[:-1]+[(-1.975, .3)]),
              ('lap', events['join'], events['lap'], None),
              ('before_exit', events['lap'], tangent, None),
              ('exit', tangent, exit_end, [(CENTER_X-.3, 1.46),
               *reversed(list(bend(CENTER_X, 2.43, .965, 0, -90))), *MERGE])]
    if course:
        names = [name for name, *_ in judge.zones]
        bounds = [exit_end] + [events[n] for n in names] + [math.inf]
        for name, first, last in zip(['merge']+names, bounds, bounds[1:]):
            ranges.append((name, first, last, judge.road.points))
    result = {}
    for name, first, last, reference in ranges:
        selected = (t >= first) & (t < last)
        wheels = points[selected]
        errors = (offsets(wheels, reference) if reference is not None else
                  np.hypot(wheels[..., 0]-CENTER_X, wheels[..., 1])-RADIUS)
        result[name] = summarize(t[selected], errors, min(last, t[-1]))
    return dict(steering=source, segments=result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    print(json.dumps(measure(parser.parse_args().run), indent=2))
