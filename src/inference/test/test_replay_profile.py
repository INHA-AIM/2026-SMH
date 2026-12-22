"""Performance instrumentation must not change decisions or leave global patches."""
import csv
from unittest.mock import patch

import numpy as np
import pytest

from inference.modules import traffic_sign
from inference.pipeline import MainPlanner, load_planner_config
from inference.types import TrafficSignal, TurnSign
from tools.replay_profile import profiling


def test_profiling_records_timings_and_restores_calls_even_on_an_error(tmp_path):
    frame = np.zeros((180, 320, 3), np.uint8)
    original = traffic_sign.detect_led
    with pytest.raises(RuntimeError, match='end'), profiling(True) as profile:
        traffic_sign.detect(frame, isolated_led=True, detect_direction=False)
        profile.record(dict(step_ms=100., frame=8, stamp_ns=5), .25)
        assert profile.save(tmp_path)['decode_ms'] == [.25, .25]
        raise RuntimeError('end')
    assert traffic_sign.detect_led is original
    with (tmp_path/'profile.csv').open() as f:
        row, = csv.DictReader(f)
    assert row['frame'] == '8' and float(row['signal_ms']) > 0
    assert float(row['direction_ms']) == 0
    with profiling(False) as timer:
        assert timer is None and traffic_sign.detect_led is original


@pytest.mark.parametrize('route,ring,enabled', [('out', False, True), ('in', False, True),
                                               ('in', True, False)])
def test_only_in_paint_tracking_skips_direction_detection(route, ring, enabled):
    planner = MainPlanner(load_planner_config(profile='real', route_mode=route, replay_roundabout=ring))
    frame = np.zeros((180, 320, 3), np.uint8)
    with (patch.object(traffic_sign, '_detect_turn_safely', return_value=TurnSign.LEFT) as arrow,
          patch.object(traffic_sign, 'detect_led', return_value=TrafficSignal.RED),
          patch('inference.modules.aruco_detection.detect_markers', return_value=[]) as marker):
        result = planner.step(frame, now_sec=2.)
    assert arrow.called == enabled and marker.called
    assert result.traffic.signal == TrafficSignal.RED and result.command.throttle == 0.
