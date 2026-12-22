"""Clockwise IN course. Reference geometry is only visible to the odometry judge."""
import json
import math
from pathlib import Path
from xml.etree import ElementTree

if __package__:
    from .route_check import HALF_WIDTH, RouteCheck
else:
    from route_check import HALF_WIDTH, RouteCheck

ROOT = Path(__file__).resolve().parents[1]
REFERENCE = ROOT/'data/out_best_route/reference_segments.json'
MODEL = ROOT/'vendor/limo_car/gazebo/ackermann.xacro'
FINISH_X, FINISH_Y = 2.60, -3.929


def wheel_dimensions():
    values = {n.get('name'): n.get('value') for n in ElementTree.parse(MODEL).iter()
              if n.get('value') is not None}
    return tuple(float(values[key]) for key in ('wheelbase', 'track', 'wheel_length'))


def bend(x, y, radius, start, stop):
    """Clockwise turn, measured in degrees from the positive x-axis."""
    for deg in range(start, stop-1, -5):
        a = math.radians(deg)
        yield x + radius*math.cos(a), y + radius*math.sin(a)


# Measured centre of the painted split and merge on track_cw_real.png.
APPROACH = [(3., FINISH_Y), *bend(-1.2, -3.154, .775, 270, 180), (-1.975, -1.9)]
MERGE = [(.45, 2.8), *bend(1.04, 3.131, .59, 180, 90)]


class Corridor:
    """Preserve the along-track distance of projections between sampled points."""

    def __init__(self, points):
        self.points = points
        self.segments = []
        self.distances = [0.]
        for (x, y), (a, b) in zip(points, points[1:]):
            length = math.hypot(a-x, b-y)
            self.segments.append((x, y, (a-x)/length, (b-y)/length, length, self.distances[-1]))
            self.distances.append(self.distances[-1]+length)

    def project(self, x, y):
        best = math.inf
        for a, b, ux, uy, length, start in self.segments:
            dx, dy = x-a, y-b
            u = min(length, max(0., dx*ux + dy*uy))
            d = (dx-u*ux)**2 + (dy-u*uy)**2
            if d < best:
                best = d
                result = start+u, math.sqrt(d), math.atan2(uy, ux)
        return result


def return_route():
    data = json.loads(REFERENCE.read_text())
    wps = next(s['waypoints'] for s in data['trusted_segments'] if s['id'] == 'east_loop_close')
    path = Corridor(MERGE+[(p['x_m'], p['y_m']) for p in wps])
    positions = {p['i']: d for p, d in zip(wps, path.distances[len(MERGE):])}
    zones = []
    for zone in data['evaluation']['zones']:
        if zone['parent_segment'] == 'east_loop_close':
            first, last = zone['wp_range']
            zones.append((zone['id'], positions[first], positions[last], zone['pass_criteria']))
    return path, zones


class CourseCheck(RouteCheck):
    def __init__(self, route, spawn, **kwargs):
        if spawn != 'start':
            raise ValueError('Full IN course requires spawn_pose:=start')
        super().__init__(route, spawn, roundabout=True, **kwargs)
        self.approach = Corridor(APPROACH)
        self.road, self.zones = return_route()
        base, track, width = wheel_dimensions()
        self.axle = base/2
        self.rear_half_track = (track+width)/2
        self.samples = {name: [] for name, *_ in self.zones}
        self.peak_s = 0.
        self.max_merge = 0.
        self.finished = False
        self.phase = 'split'
        self.return_events = {}

    @property
    def done(self):
        return self.error is not None or self.finished

    def follow(self, road, x, y, yaw):
        distance, error, heading = road.project(x, y)
        if error > HALF_WIDTH:
            self.error = 'outside_'+self.phase
        elif math.cos(yaw-heading) <= 0:
            self.error = 'wrong_direction'
        elif distance < self.peak_s-.03:
            self.error = 'backwards'
        self.peak_s = max(distance, self.peak_s)
        return distance, error, heading

    def before_split(self, sample):
        self.follow(self.approach, *sample[1:4])

    def after_split(self, prev, sample):
        if not self.lap.finished:
            super().after_split(prev, sample)
            self.phase = self.lap.phase
            if self.lap.finished:
                self.phase = 'merge'
                self.peak_s = 0.
            return
        t, x, y, yaw = sample[:4]
        s, error, heading = self.follow(self.road, x, y, yaw)
        if self.error:
            return
        if s < self.zones[0][1]:
            self.max_merge = max(self.max_merge, error)
        for name, lo, hi, _ in self.zones:
            if lo <= s <= hi:
                self.phase = name
                self.return_events.setdefault(name, t)
                self.samples[name].append((error, math.remainder(yaw-heading, math.tau)))
                break
        # The grid overlaps the spawn. Only accept the returning rear axle.
        last_wheel_x = x-self.axle*math.cos(yaw) + self.rear_half_track*abs(math.sin(yaw))
        if self.phase == 'eval_straight_bottom' and last_wheel_x <= FINISH_X:
            lateral = abs(y-self.axle*math.sin(yaw)-FINISH_Y)
            if not all(self.samples.values()) or math.cos(yaw) >= 0:
                self.error = 'missed_zone'
            elif lateral + self.rear_half_track*abs(math.cos(yaw)) > HALF_WIDTH:
                self.error = 'outside_grid'
            else:
                self.finished = True
                self.phase = 'finished'
                self.return_events['finish'] = t

    def report(self):
        report = super().report()
        events = dict(report['events'])
        if 'finish' in events:
            events['exit'] = events.pop('finish')
        events.update(self.return_events)
        metrics = {}
        for name, _, _, criteria in self.zones:
            points = self.samples[name]
            if not points:
                continue
            rms = math.sqrt(sum(d*d for d, _ in points)/len(points))
            peak = max(d for d, _ in points)
            angle = math.sqrt(sum(a*a for _, a in points)/len(points))
            metrics[name] = dict(samples=len(points), rms_m=rms, max_m=peak, heading_rms_rad=angle,
                                 within_target=(rms <= criteria['cte_rms_m_max']
                                                and peak <= criteria['cte_abs_max_m']
                                                and angle <= criteria['heading_err_rms_rad_max']))
        quality = self.finished and all(zone['within_target'] for zone in metrics.values())
        report.update(course=True, quality_ok=quality, phase=self.phase, events=events, zones=metrics,
                      max_merge_m=self.max_merge, mission_stops=False)
        return report
