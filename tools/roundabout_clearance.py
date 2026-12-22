"""Project the simulated LIMO base box onto the ideal first-lap annulus.

This offline diagnostic measures the base collision geometry in the ground
plane. It does not model openings in the paint, wheels, roll or pitch.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from xml.etree import ElementTree

from .route_check import CENTER_X, HALF_WIDTH, RADIUS, RouteCheck

MODEL = Path(__file__).resolve().parents[1]/'vendor/limo_car/gazebo/ackermann.xacro'


def base_dimensions():
    """Read the two unrotated horizontal dimensions in the vehicle frame."""
    root = ElementTree.parse(MODEL)
    joint = root.find(".//joint[@name='base_joint']/origin")
    box = root.find(".//link[@name='base_link']/collision")
    if (joint is None or box is None or box.find('origin') is None
            or box.find('geometry/box') is None
            or box.find('geometry/box').get('size', '').split()[:2]
            != ['${base_x_size}', '${base_y_size}']):
        raise ValueError('Review changed LIMO base geometry')
    for origin in (joint, box.find('origin')):
        if any(map(float, origin.attrib['rpy'].split() + origin.attrib['xyz'].split()[:2])):
            raise ValueError('The collision box must be aligned and centred on the odometry pose')
    properties = {node.get('name'): node.get('value') for node in root.iter()
                  if node.get('value') is not None}
    dimensions = float(properties['base_x_size']), float(properties['base_y_size'])
    if not all(math.isfinite(d) and d > 0 for d in dimensions):
        raise ValueError('Invalid LIMO dimensions')
    return dimensions


def margins(x, y, yaw, length, width):
    """Signed inner/outer gaps in metres, negative where the box crosses a boundary."""
    # Express the centre of the ring in the box frame. The nearest point
    # can be on an edge. Only the farthest point is necessarily a corner.
    c, s = math.cos(yaw), math.sin(yaw)
    u = abs((x-CENTER_X)*c + y*s)
    v = abs(y*c - (x-CENTER_X)*s)
    near = math.hypot(max(0., u-length/2), max(0., v-width/2))
    far = math.hypot(u+length/2, v+width/2)
    return near-(RADIUS-HALF_WIDTH), RADIUS+HALF_WIDTH-far


def measure(directory):
    report = json.loads((directory/'summary.json').read_text())
    if 'lap' not in report.get('events', {}):
        raise ValueError('A completed first lap is required')
    check = RouteCheck(report['route'], report['spawn'], roundabout=True,
                       lateral_cm=report['lateral_cm'], heading_deg=report['heading_deg'])
    check.check_start(*report['start_pose'])
    with (directory/'trajectory.csv').open(newline='') as stream:
        for row in csv.DictReader(stream):
            check.observe(*(float(row[k]) for k in ('sim_s', 'x_m', 'y_m', 'yaw_rad')))
    expected = report['events']
    if report.get('course'):
        expected = {k: expected[k] for k in ('join', 'lap', 'leave') if k in expected}
        if 'exit' in report['events']:
            expected['finish'] = report['events']['exit']
    if check.lap.events != expected or check.report()['route_ok'] != ('finish' in expected):
        raise ValueError('Trajectory does not reproduce the recorded events')
    length, width = base_dimensions()
    times = check.lap.events
    samples = [(*margins(x, y, yaw, length, width), t) for t, x, y, yaw, *_ in check.trace
               if times['join'] <= t <= times['lap']]
    inner, outer, when = min(samples, key=lambda row: min(row[:2]))
    return dict(length_m=length, width_m=width, samples=len(samples),
                outside_samples=sum(min(a, b) < 0 for a, b, _ in samples),
                min_inner_m=round(min(row[0] for row in samples), 6),
                min_outer_m=round(min(row[1] for row in samples), 6),
                min_clearance_m=round(min(inner, outer), 6), worst_s=round(when, 3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='directory saved by sim --verify-roundabout')
    args = parser.parse_args()
    try:
        print(json.dumps(measure(args.run), indent=2))
    except (OSError, KeyError, ValueError, ElementTree.ParseError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
