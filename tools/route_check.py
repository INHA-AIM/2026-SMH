"""Independent judge for the initial CW split. Nothing here feeds the controller."""
import csv
import json
import math
from pathlib import Path

# Intersections of full_in and out_best centerlines with two transverse lines.
GATES = ((-2.85, {'in': -1.94, 'out': -2.82}), (-2.15, {'in': -1.97, 'out': -2.91}))
HALF_WIDTH = 0.175


class RouteCheck:
    def __init__(self, route, spawn):
        if route not in ('in', 'out') or spawn not in ('start', 'inout_fork'):
            raise ValueError('Expected route_mode:=in|out and spawn_pose:=start|inout_fork')
        self.route = route
        self.spawn = spawn
        self.trace = []
        self.crossings = []
        self.error = None

    @property
    def done(self):
        return self.error is not None or len(self.crossings) == len(GATES)

    def observe(self, t, x, y, yaw, steering=0., throttle=0.):
        if self.done:
            return
        prev = self.trace[-1] if self.trace else None
        self.trace.append((t, x, y, yaw, steering, throttle))
        if not all(map(math.isfinite, self.trace[-1])):
            self.error = 'invalid_odom'
            return
        if prev is None:
            expected_x = 2.6 if self.spawn == 'start' else -0.3
            if math.hypot(x - expected_x, y + 3.92) > HALF_WIDTH:
                self.error = 'unexpected_start'
            return
        last_t, a, b = prev[:3]
        if t < last_t or math.hypot(x-a, y-b) > HALF_WIDTH:
            self.error = 'discontinuous_odom'
            return
        for index, (line, centers) in enumerate(GATES):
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
        return dict(route=self.route, spawn=self.spawn, crossings=self.crossings,
                    route_ok=self.done and not self.error,
                    reason=self.error or ('passed' if self.done else 'timeout'))

    def save(self, dest, report):
        import cv2
        import numpy as np
        import yaml
        sim = Path(__file__).resolve().parents[1] / 'src/dracer_sim'
        plane = yaml.safe_load((sim/'config/track_plane.yaml').read_text())['track_plane']
        image = cv2.imread(str(sim/'models/track_plane/materials/textures/track_cw_real.png'))
        h, w = image.shape[:2]

        def pixel(x, y):
            return round(w*(.5+x/plane['width_m'])), round(h*(.5-y/plane['height_m']))

        for line, centers in GATES:
            for route, x in centers.items():
                color = (60, 235, 50) if route == self.route else (10, 50, 240)
                cv2.line(image, pixel(x-HALF_WIDTH, line), pixel(x+HALF_WIDTH, line), color, 4)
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
