"""Camera-ground roundabout fitting, passage counting and mission gating."""
from dataclasses import replace
from unittest.mock import patch

import cv2
import numpy as np
import pytest

from inference.modules.perception.ring import PassMarker, crossing_range, fit_arc
from inference.modules.perception.types import LaneDebugFrame, LaneDetections
from inference.pipeline import MainPlanner, load_planner_config
from inference.types import DrivingState, PathSource, TrafficResult, TrafficSignal


MPP = .004


def markings(radius=1.46, *, half=.175, shift=0., bar=None, one_side=False):
    """Rasterise actual circular contours, independent of the fitter's grid."""
    mask = np.zeros((321, 386), np.uint8)
    center = (193 + round((radius-shift)/MPP), round(1.75/MPP))
    for r in ([radius + half] if one_side else [radius-half, radius+half]):
        cv2.circle(mask, center, round(r/MPP), 255, 5)
    if bar:
        x = 220
        y = round((1.5-bar)/MPP)
        cv2.line(mask, (x-37, y-16), (x+37, y+16), 255, 4)
    return mask


@pytest.mark.parametrize('shift', [-.03, 0, .03])
@pytest.mark.parametrize('one_side', [True, False])
def test_fit_near_camera_paint_with_crossing(shift, one_side):
    mask = markings(shift=shift, bar=.44, one_side=one_side)
    curve = fit_arc(mask, MPP, 1.5, 1.46, .175)
    assert curve.coverage >= 22 and curve.near >= 8
    # Grid quantisation can move cx and cy together. Check the fitted
    # lateral position directly on the section used by pure pursuit.
    x = curve.points[:, 0]
    truth = shift-1.46 + np.sqrt(1.46**2 - (x+.25)**2)
    np.testing.assert_allclose(curve.points[x<.6, 1], truth[x<.6], atol=.016)
    assert curve.cx == pytest.approx(-.25, abs=.04)
    assert np.all(np.diff(curve.points[:,0]) > 0)
    assert curve.points[0,1] < 0
    assert fit_arc(np.zeros_like(mask), MPP, 1.5, 1.46, .175, (curve.cx, curve.cy)) is None


def test_bar_has_a_direction_and_a_metric_distance():
    mask = markings(bar=.41)
    assert crossing_range(mask, MPP, 1.5) == pytest.approx(.41, abs=.03)
    assert crossing_range(cv2.flip(mask, 1), MPP, 1.5) is None
    assert crossing_range(markings(), MPP, 1.5) is None


def test_count_requires_new_approach_after_clearance():
    marker = PassMarker()
    for t in np.arange(0, 7, .1):
        assert not marker.update(.40, t, 5)
    assert marker.update(.34, 7, 5)
    for t in np.arange(7.1, 14, .1):
        assert not marker.update(.3, t, 5)
    assert not marker.update(None, 15.5, 5)
    assert not marker.update(.38, 15.6, 5)
    assert marker.update(.29, 15.9, 5)
    assert not marker.update(.55, 17.1, 5)
    assert not marker.update(.35, 17.3, 5)


def test_exit_arc_curves_left():
    mask = cv2.flip(markings(radius=.965), 1)
    curve = fit_arc(mask, MPP, 1.5, .965, .175, left=True)
    assert curve.coverage >= 18
    assert curve.points[0,1] > 0 and curve.points[-1,1] > curve.points[0,1]


def test_real_profile_preserves_previous_controller():
    real = load_planner_config(route_mode='in', profile='real')
    assert not real.track_ring
    assert real.stop_on_red and real.require_green_to_start and real.stop_on_aruco
    assert real.path_lost_stop_frames == 1
    assert load_planner_config(route_mode='in', profile='sim').track_ring


def test_camera_only_sequence_keeps_first_exit_and_takes_second():
    cfg = replace(load_planner_config(route_mode='in', profile='sim'),
                  stop_on_red=True, path_lost_stop_frames=1)
    planner = MainPlanner(cfg, steer_trim=.1)
    planner._set_state(DrivingState.ROUNDABOUT_CIRCLE, 0.)
    frame = np.zeros((180,320,3), np.uint8)
    lane = LaneDetections(meters_per_pixel=MPP, x_forward_max=1.5)

    def step(t, paint, *, red=False, white=False):
        bev = np.zeros((*paint.shape, 3), np.uint8)
        bev[paint > 0] = (35, 160, 250)
        debug = LaneDebugFrame(bev=bev, yellow_bev=paint)
        current = lane
        if white:
            xy = np.column_stack((np.linspace(.23, 1.1, 25), np.zeros(25)))
            current = replace(lane, white_centerline=xy, white_confidence=1., white_visible=True)
        signal = TrafficSignal.RED if red else TrafficSignal.UNKNOWN
        with (patch('inference.pipeline.lane_detection.detect_with_debug', return_value=(current, debug)),
              patch('inference.pipeline.lane_detection.detect', return_value=current),
              patch('inference.pipeline.traffic_sign.detect', return_value=TrafficResult(signal=signal))):
            return planner.step(frame, now_sec=t)

    assert step(1, markings()).decision == 'roundabout_keep_arc'
    blank = np.zeros_like(markings())
    lost = step(2, blank)
    assert lost.command.throttle == 0 and lost.command.steering == .1
    step(6, markings(bar=.53))
    stopped = step(6.2, markings(bar=.36), red=True)
    assert stopped.path_source == PathSource.STOP and stopped.command.throttle == 0
    assert stopped.debug['in_fork_pass_count'] == 0
    assert step(6.4, markings(bar=.33)).debug['in_fork_pass_count'] == 0
    step(10, markings(bar=.54))
    first = step(10.2, markings(bar=.38))
    assert first.debug['in_fork_pass_count'] == 1
    assert first.state == DrivingState.ROUNDABOUT_CIRCLE
    step(12, markings())
    step(23, markings(bar=.52))
    second = step(23.2, markings(bar=.37))
    assert second.state == DrivingState.ROUNDABOUT_EXIT
    assert second.debug['in_fork_pass_count'] == 2
    for i in range(3):
        merged = step(25+.1*i, blank, white=True)
    assert merged.state == DrivingState.NORMAL
    assert merged.decision == 'return_white'
    stopped = step(25.4, blank, white=True, red=True)
    assert stopped.path_source is PathSource.STOP and stopped.command.throttle == 0.
    lost = step(25.5, blank)
    assert lost.command.throttle == 0. and lost.command.steering == .1
    for i in range(3):
        assert step(26+i, markings()).state == DrivingState.NORMAL


@pytest.mark.parametrize('mpp,radius,half', [(0, 1., .15), (.004, 0, .175),
                                              (.004, np.nan, .175), (.004, .1, .11)])
def test_invalid_geometry_cannot_supply_a_path(mpp, radius, half):
    assert fit_arc(markings(), mpp, 1.5, radius, half) is None


def test_clipped_white_can_only_continue_a_recent_yellow_bend():
    from inference.modules.perception.ring import RingTracker
    cfg = load_planner_config(route_mode='in', profile='sim')
    tracker = RingTracker()
    paint = markings(bar=.36)
    yellow = np.zeros((*paint.shape, 3), np.uint8)
    yellow[paint > 0] = (40, 160, 250)
    white = np.where(yellow > 0, 255, 0).astype(np.uint8)
    lane = LaneDetections(meters_per_pixel=MPP, x_forward_max=1.5)
    clipped = LaneDebugFrame(bev=white, yellow_bev=np.zeros_like(paint))
    assert tracker.update(clipped, lane, cfg, 0.) == (None, None, False)
    observed = LaneDebugFrame(bev=yellow, yellow_bev=paint)
    arc, distance, passed = tracker.update(observed, lane, cfg, .1)
    assert arc and not arc.white and distance and not passed
    curve, distance, passed = tracker.update(clipped, lane, cfg, .2)
    assert curve.white and curve.confidence > .7 and distance is None and not passed
    glare = replace(clipped, bev=np.full_like(white, 255))
    for debug in (glare, LaneDebugFrame()):
        assert tracker.update(debug, lane, cfg, .3) == (None, None, False)
    assert tracker.update(clipped, lane, cfg, 2.) == (None, None, False)


def test_approach_requires_fresh_ordered_observations():
    marker = PassMarker()
    assert not marker.update(.54, 1., 5.)
    assert not marker.update(.35, 2., 5.)
    assert not marker.update(.54, 2.3, 5.)
    assert not marker.update(.35, 2., 5.)
    assert not marker.update(.50, 2.1, 5.)
    marker.interrupt()
    assert not marker.update(.35, 2.2, 5.)


def test_ideal_arc_uses_geometric_steering_once():
    cfg = replace(load_planner_config(route_mode='in', profile='sim'),
                  cte_gain=0., heading_gain=.35)
    planner = MainPlanner(cfg)
    planner._set_state(DrivingState.ROUNDABOUT_CIRCLE, 0.)
    radius = cfg.ring_radius_m
    x = np.linspace(.30, 1., 100)
    path = np.column_stack((x - cfg.perception_to_rear_axle_x_m,
                            np.sqrt(radius**2 - x**2) - radius))
    result = planner._pure_pursuit(path, apply_rate_limit=False, fitted_arc=True)
    target = np.arctan(cfg.wheelbase_m / radius) / cfg.max_steer_angle_rad
    assert result.valid and result.raw_steering == pytest.approx(target, abs=.001)
    assert result.heading_steering == 0.
    ordinary = planner._pure_pursuit(path, apply_rate_limit=False)
    assert ordinary.heading_steering > 0


def test_replay_opt_in_preserves_real_geometry_and_stop_policy():
    real = load_planner_config(route_mode='in', profile='real')
    replay = load_planner_config(route_mode='in', profile='real', replay_roundabout=True)
    assert replay.track_ring and replay.roundabout_lookahead_m == .65
    assert replay == replace(real, track_ring=True, roundabout_lookahead_m=.65)
    assert not load_planner_config(route_mode='out', profile='sim').track_ring
    assert not load_planner_config(route_mode='out', profile='real', replay_roundabout=True).track_ring


def test_preview_support_needs_an_independent_near_stripe_to_count():
    from inference.modules.perception.ring import preview_range

    curve = fit_arc(markings(), MPP, 1.5, 1.46, .175)
    mask = np.zeros_like(markings())
    # Mark one radial segment across the drivable width at x=0.75 m.
    angle = np.arcsin(1. / 1.46)
    at = []
    for radius in (1.33, 1.59):
        x = -.25 + radius*np.sin(angle)
        y = -1.46 + radius*np.cos(angle)
        at.append((round(193-y/MPP), round((1.5-x)/MPP)))
    cv2.line(mask, *at, 255, 5)
    assert crossing_range(mask, MPP, 1.5) is None
    distance = preview_range(mask, MPP, 1.5, 1.46, .175, curve)
    assert distance == pytest.approx(.75, abs=.04)
    marker = PassMarker()
    assert not marker.update(distance, 1., 5., sparse=True, preview=True)
    assert not marker.update(.53, 1.3, 5., sparse=True, preview=True)
    assert marker.update(.46, 1.6, 5., sparse=True)
    assert not marker.update(.31, 1.9, 5., sparse=True)
    assert not marker.update(.85, 8., 5., sparse=True, preview=True)
    assert not marker.update(.4, 10., 5., sparse=True)


def test_ordinary_sampling_keeps_the_near_threshold():
    marker = PassMarker()
    assert not marker.update(.59, 1., 5.)
    assert not marker.update(.44, 1.1, 5.)
    assert marker.update(.39, 1.2, 5.)


def test_sparse_entry_needs_adjacent_paired_measurements_and_alignment():
    from inference.modules.perception.entry import EntryTracker

    tracker = EntryTracker()
    lane = LaneDetections(meters_per_pixel=MPP, x_forward_max=1.5)

    def painted(cols):
        mask = np.zeros((321, 386), np.uint8)
        for col in cols:
            mask[:, col-2:col+3] = 255
        bev = np.zeros((*mask.shape, 3), np.uint8)
        bev[mask > 0] = (30, 180, 250)
        return LaneDebugFrame(bev=bev, yellow_bev=mask)

    pair = painted([149, 237])
    single = painted([149])
    assert tracker.update(pair, lane, .175, sparse=True).aligned
    assert not tracker.aligned_pair
    tracker.update(single, lane, .175, sparse=True)
    assert not tracker.aligned_pair
    tracker.update(pair, lane, .175, sparse=True)
    assert not tracker.aligned_pair
    tracker.update(pair, lane, .175, sparse=True)
    assert tracker.aligned_pair
    tracker.reset()
    assert not tracker.aligned_pair
    # Reacquire a complete observed pair after a stale single-edge choice.
    tracker.previous = .35
    assert tracker.update(pair, lane, .175, sparse=True).paired > 20
