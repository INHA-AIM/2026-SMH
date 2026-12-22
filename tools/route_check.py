"""Independent judge for the CW split and roundabout. Nothing here feeds the controller."""
import csv
import json
import math
from pathlib import Path

# Intersections of full_in and out_best centerlines with two transverse lines.
GATES = ((-2.85, {'in': -1.94, 'out': -2.82}), (-2.15, {'in': -1.97, 'out': -2.91}))
HALF_WIDTH = 0.175
SIM_ROOT = Path(__file__).resolve().parents[1] / 'src/dracer_sim'


def launch_pose(spawn, lateral_cm, heading_deg):
    import yaml
    if not all(math.isfinite(n) for n in (lateral_cm, heading_deg)):
        raise ValueError('Invalid displacement')
    if abs(lateral_cm) >= HALF_WIDTH * 100 or abs(heading_deg) >= 90:
        raise ValueError('Start pose must be within the lane and face forwards')
    config = yaml.safe_load((SIM_ROOT/'config/spawn_poses.yaml').read_text())
    pose = config['poses'][spawn]
    yaw = float(pose['yaw'])
    return (pose['x'] - math.sin(yaw) * lateral_cm / 100,
            pose['y'] + math.cos(yaw) * lateral_cm / 100,
            yaw + math.radians(heading_deg))


class RouteCheck:
    def __init__(self, route, spawn, *, roundabout=False, lateral_cm=0., heading_deg=0.):
        self.lap = LapCheck() if roundabout else None
        if roundabout and route != 'in':
            raise ValueError('Roundabout verification requires route_mode:=in')
        self.direct = roundabout and spawn == 'in_roundabout_entry'
        self.gates = () if self.direct else GATES
        if route not in ('in', 'out') or (not self.direct and spawn not in ('start', 'inout_fork')):
            raise ValueError('Use start or inout_fork for IN/OUT, or in_roundabout_entry '
                             'for IN roundabout verification')
        self.lateral_cm = lateral_cm
        self.heading_deg = heading_deg
        self.origin = launch_pose(spawn, lateral_cm, heading_deg)
        self.route = route
        self.spawn = spawn
        self.start_pose = None
        self.trace = []
        self.crossings = []
        self.error = None

    def launch_args(self):
        args = [f'route_mode:={self.route}']
        if not self.lateral_cm and not self.heading_deg:
            return args + [f'spawn_pose:={self.spawn}']
        x, y, yaw = self.origin
        return args + ['spawn_pose:=custom', f'spawn_x:={x}', f'spawn_y:={y}', f'spawn_yaw:={yaw}']

    @property
    def done(self):
        if self.error is not None:
            return True
        if self.lap:
            return self.lap.finished
        return len(self.crossings) == len(self.gates)

    def check_start(self, x, y, yaw):
        """Validate spawn on first odometry, before physics can roll the model."""
        if self.start_pose is not None:
            return
        self.start_pose = (x, y, yaw)
        if not all(map(math.isfinite, self.start_pose)):
            self.error = 'invalid_odom'
        elif (math.dist((x, y), self.origin[:2]) > .04
              or abs(math.remainder(yaw-self.origin[2], math.tau)) > math.radians(3)):
            self.error = 'unexpected_start'

    def before_split(self, sample):
        """The short gate-only check needs no map before the first gate."""

    def after_split(self, prev, sample):
        self.error = self.lap.observe(prev, sample, self.crossings)

    def observe(self, t, x, y, yaw, steering=0., throttle=0.):
        if self.done:
            return
        prev = self.trace[-1] if self.trace else None
        self.trace.append((t, x, y, yaw, steering, throttle))
        if not all(map(math.isfinite, self.trace[-1])):
            self.error = 'invalid_odom'
            return
        if prev is None:
            self.check_start(x, y, yaw)
            if not self.error and math.dist((x, y), self.origin[:2]) > HALF_WIDTH:
                self.error = 'moved_before_start'
            return
        last_t, a, b = prev[:3]
        if (t < last_t or math.hypot(x-a, y-b) > HALF_WIDTH
                or (t == last_t and (x, y) != (a, b))):
            self.error = 'discontinuous_odom'
            return
        if self.lap and len(self.crossings) >= len(self.gates):
            self.after_split(prev, self.trace[-1])
            return
        # Keep observing the corridor between the two split gates too.
        self.before_split(self.trace[-1])
        if self.error:
            return
        for index, (line, centers) in enumerate(self.gates):
            if y < line <= b:
                self.error = 'backwards'
                return
            if b < line <= y:
                at_x = a + (x-a)*(line-b)/(y-b)
                error = at_x - centers[self.route]
                other = 'in' if self.route == 'out' else 'out'
                self.crossings.append(dict(x=at_x, y=line, lateral_m=error, time=t, yaw=yaw))
                if index != len(self.crossings)-1 or math.sin(yaw) <= 0:
                    self.error = 'wrong_direction'
                elif abs(at_x-centers[other]) <= HALF_WIDTH:
                    self.error = 'wrong_branch'
                elif abs(error) > HALF_WIDTH:
                    self.error = 'outside_gate'
                return

    def report(self):
        return dict(**(self.lap.report() if self.lap else {}), route=self.route, spawn=self.spawn,
                    start_pose=self.start_pose, lateral_cm=self.lateral_cm,
                    heading_deg=self.heading_deg, crossings=self.crossings,
                    route_ok=self.done and not self.error,
                    reason=self.error or ('passed' if self.done else 'timeout'))

    def save(self, dest, report):
        import cv2
        import numpy as np
        import yaml
        sim = SIM_ROOT
        plane = yaml.safe_load((sim/'config/track_plane.yaml').read_text())['track_plane']
        image = cv2.imread(str(sim/'models/track_plane/materials/textures/track_cw_real.png'))
        h, w = image.shape[:2]

        def pixel(x, y):
            return round(w*(.5+x/plane['width_m'])), round(h*(.5-y/plane['height_m']))

        gates = self.gates
        if self.lap:
            gates += tuple((y, {'in': x}) for y, x in EXIT_GATES)
        for line, centers in gates:
            for route, x in centers.items():
                color = (60, 235, 50) if route == self.route else (10, 50, 240)
                cv2.line(image, pixel(x-HALF_WIDTH, line), pixel(x+HALF_WIDTH, line), color, 4)
        if report.get('course'):
            for corridor in (self.approach, self.road):
                reference = [pixel(*p) for p in corridor.points]
                cv2.polylines(image, [np.int32(reference)], False, (140, 215, 60), 1)
        path = [pixel(x, y) for _, x, y, *_ in self.trace if math.isfinite(x) and math.isfinite(y)]
        if path:
            cv2.polylines(image, [np.int32(path)], False, (255, 140, 20), 3, cv2.LINE_AA)
            cv2.circle(image, path[-1], 6, (255, 70, 220), -1)
        if not cv2.imwrite(str(dest/'trajectory.png'), image):
            raise OSError('Cannot write trajectory')
        with (dest/'trajectory.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['sim_s', 'x_m', 'y_m', 'yaw_rad', 'steering', 'throttle'])
            writer.writerows(self.trace)
        (dest/'summary.json').write_text(json.dumps(report, indent=2)+'\n')


# CW map, metres. The west diametral line distinguishes a full lap from
# simply driving across the first visible exit. Only this observer sees odom.
CENTER_X = -0.515
RADIUS = 1.46
EXIT_GATES = ((1.85, .25), (2.45, .45), (3.05, .45))


class LapCheck:
    def __init__(self):
        self.phase = 'approach'
        self.angle = 0.
        self.peak = 0.
        self.max_error = 0.
        self.max_exit_error = 0.
        self.exit_index = 0
        self.events = {}

    @property
    def finished(self):
        return self.exit_index == len(EXIT_GATES)

    def report(self):
        return dict(phase=self.phase, events=self.events, exit_gates=self.exit_index,
                    clockwise_deg=round(math.degrees(self.angle), 2),
                    max_radial_m=round(self.max_error, 5),
                    max_exit_m=round(self.max_exit_error, 5))

    def observe(self, prev, sample, crossings):
        t, x, y, yaw = sample[:4]
        a, b = prev[1:3]
        if self.phase == 'approach':
            if abs(x - (CENTER_X-RADIUS)) > HALF_WIDTH:
                return 'missed_entry'
            if y < 0:
                return
            if b >= 0 or math.sin(yaw) <= 0:
                return 'wrong_direction'
            self.phase = 'circle'
            self.events['join'] = t

        if self.phase == 'circle':
            dx = x - CENTER_X
            r = math.hypot(dx, y)
            # Unwrap the clockwise bearing from the west point, across +/-pi.
            self.angle += math.remainder(math.atan2(y, -dx) - self.angle, math.tau)
            self.peak = max(self.peak, self.angle)
            if self.peak - self.angle > .03:
                return 'backwards'
            if 'lap' not in self.events:
                self.max_error = max(self.max_error, abs(r-RADIUS))
            if self.angle >= math.tau:
                self.events.setdefault('lap', t)
            if self.angle >= math.tau + math.pi/3 and y > RADIUS and r > RADIUS+HALF_WIDTH:
                self.phase = 'exit'
                self.events['leave'] = t
            else:
                if abs(r-RADIUS) > HALF_WIDTH:
                    return 'early_exit' if y > RADIUS and 'lap' not in self.events else 'outside_ring'
                if dx*math.sin(yaw) - y*math.cos(yaw) >= 0:
                    return 'wrong_direction'
                return

        # The painted exit bends from the top of the circle into a straight.
        # Test the connecting turn too, to reject cutting across the island.
        if y < 2.43:
            error = math.hypot(x-CENTER_X, y-2.43) - .965
        else:
            error = x-.45
        self.max_exit_error = max(self.max_exit_error, abs(error))
        if abs(error) > HALF_WIDTH:
            return 'outside_exit'
        line, cx = EXIT_GATES[self.exit_index]
        if y < line <= b:
            return 'backwards'
        if b < line <= y:
            at_x = a + (x-a)*(line-b)/(y-b)
            crossings.append(dict(x=at_x, y=line, lateral_m=at_x-cx, time=t, yaw=yaw))
            if abs(at_x-cx) > HALF_WIDTH or math.sin(yaw) <= 0:
                return 'outside_gate'
            self.exit_index += 1
            if self.finished:
                self.events['finish'] = t
                self.phase = 'finished'
