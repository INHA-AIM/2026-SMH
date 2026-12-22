"""Opt-in wall-clock measurements in the standalone, single-threaded Replay process."""
from contextlib import ExitStack, contextmanager
import csv
from functools import wraps
from importlib import import_module
from time import perf_counter_ns

import numpy as np

from inference.modules import aruco_detection, traffic_sign
from inference.modules.perception.entry import EntryTracker
from inference.modules.perception.fork import capture, moment
from inference.pipeline import MainPlanner
from inference.modules.perception.ring import RingTracker

blob = import_module('inference.modules.perception.blob.detect')

# Disjoint calls: the residual includes dispatch, remaining perception, state and control.
STAGES = (
    (traffic_sign, 'detect_signal', 'signal'), (traffic_sign, 'detect_led', 'signal'),
    (traffic_sign, '_detect_turn_safely', 'direction'), (aruco_detection, 'detect', 'aruco'),
    (blob, 'extract_bev_masks', 'masks'), (blob, 'extract_drivable_blob', 'corridor'),
    (blob, 'centerline_from_blob', 'centerline'), (blob, 'merge_fork_from_legacy', 'fork'),
    (capture, 'score_out_fork_capture', 'fork_score'),
    (moment, 'score_in_circle_fork_moment', 'fork_score'),
    (MainPlanner, '_pure_pursuit', 'pursuit'),
    (EntryTracker, 'update', 'entry'), (RingTracker, 'update', 'ring'),
    (RingTracker, 'exit_path', 'ring'),
)


class ReplayProfile:
    def __init__(self):
        self.rows = []
        self.elapsed = dict.fromkeys((stage for _, _, stage in STAGES), 0)

    def timed(self, function, key):
        @wraps(function)
        def wrapped(*args, **kwargs):
            start = perf_counter_ns()
            result = function(*args, **kwargs)
            self.elapsed[key] += perf_counter_ns()-start
            return result
        return wrapped

    def record(self, row, decode_ms):
        times = {key+'_ms': value/1e6 for key, value in self.elapsed.items()}
        self.rows.append(dict(frame=row['frame'], stamp_ns=row['stamp_ns'], decode_ms=decode_ms,
                              **times, other_ms=row['step_ms']-sum(times.values()),
                              step_ms=row['step_ms']))
        self.elapsed = dict.fromkeys(self.elapsed, 0)

    def save(self, dest):
        with (dest/'profile.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(self.rows[0]))
            writer.writeheader()
            writer.writerows(self.rows)
        return {key: np.percentile([row[key] for row in self.rows], [50, 95]).round(4).tolist()
                for key in self.rows[0] if key.endswith('_ms')}


@contextmanager
def profiling(enabled):
    if not enabled:
        yield None
        return
    profile = ReplayProfile()
    with ExitStack() as stack:
        for obj, name, stage in STAGES:
            original = getattr(obj, name)
            stack.callback(setattr, obj, name, original)
            setattr(obj, name, profile.timed(original, stage))
        yield profile
