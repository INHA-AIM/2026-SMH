"""Geometry, temporal hysteresis and stop behavior at the first course split."""
from dataclasses import replace
from unittest.mock import patch

import cv2
import numpy as np
import pytest

from inference.modules.perception.blob import masks
from inference.modules.perception.entry import paint_path, recover_paint
from inference.modules.perception.types import LaneDebugFrame, LaneDetections
from inference.pipeline import MainPlanner, load_planner_config
from inference.types import DrivingState, PathSource, TrafficResult, TrafficSignal


@pytest.mark.parametrize('h,w', [(180, 320), (360, 640), (180, 320)])
def test_mask_and_bgr_reference_the_same_full_frame(h, w):
    # The mapping function uses crop-relative coordinates. Check the full
    # image against the independently cropped IPM, including invalid pixels.
    params = masks.get_ipm_params()
    from metric_ipm import build_ipm_maps, resolve_crop_top_px, warp_metric_ipm
    top = resolve_crop_top_px(w, h, params)
    assert top > 0
    frame = np.zeros((h, w), np.uint8)
    frame[:top] = 180
    frame[3*h//5:4*h//5, w//4:3*w//4] = 255
    mx, my, valid = build_ipm_maps(w, h, params)
    expected = cv2.remap(frame[top:], mx, my, cv2.INTER_NEAREST)
    assert np.any(expected)
    actual = masks.warp_mask(frame)
    assert not np.any(actual[~valid]) and np.array_equal(actual, expected)
    bgr = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    assert np.array_equal(masks.warp_bgr(bgr), warp_metric_ipm(bgr, params))


def stripes(style='pair'):
    mask = np.zeros((321, 386), np.uint8)
    if style != 'none':
        mask[:, 234:240] = 255
    if style == 'pair':
        mask[:, 146:152] = 255
    if style == 'dashed':
        for y in range(0, 321, 24):
            mask[y:y+12, 146:152] = 255
    return mask


@pytest.mark.parametrize('style', ['pair', 'dashed', 'single'])
def test_paired_dashed_and_single_edge(style):
    path = paint_path(stripes(style), .004, 1.5, .175)
    assert path.valid
    assert np.max(np.abs(path.points[:, 1])) < .005
    assert path.aligned == (style == 'pair')
    if style == 'dashed':
        assert path.single and path.paired
    if style == 'single':
        assert path.paired == 0


def test_reject_missing_and_broad_paint():
    for mask in (stripes('none'), np.full((321, 386), 255, np.uint8)):
        assert not paint_path(mask, .004, 1.5, .175, previous=.1).valid
    mask = stripes('none')
    mask[210:214, 143:150] = 255
    assert not paint_path(mask, .004, 1.5, .175).valid


def test_bright_surface_recovery_respects_course_color():
    mask = stripes()
    bev = np.full((*mask.shape, 3), 125, np.uint8)
    bev[mask > 0] = (30, 160, 250)
    data = dict(bev=bev, yellow=mask)
    assert not recover_paint(data, False, .004, 1.5, .175)[0].valid
    path, yellow = recover_paint(data, True, .004, 1.5, .175)
    assert yellow and path.valid
    bev[mask > 0] = 250
    path, yellow = recover_paint(data, False, .004, 1.5, .175)
    assert not yellow and path.valid


def test_entry_confirmation_alignment_loss_and_red_stop():
    cfg = replace(load_planner_config(route_mode='in', profile='real'), require_green_to_start=False)
    planner = MainPlanner(cfg, steer_trim=.1)
    frame = np.zeros((180, 320, 3), np.uint8)
    lane = LaneDetections(meters_per_pixel=.004, x_forward_max=1.5)
    times = iter(np.arange(0., 3., .1))

    def step(style, signal=TrafficSignal.UNKNOWN):
        paint = stripes(style)
        bev = np.zeros((*paint.shape, 3), np.uint8)
        bev[paint > 0] = (30, 160, 250)
        debug = LaneDebugFrame(bev=bev, yellow_bev=paint)
        with (patch('inference.pipeline.lane_detection.detect_with_debug', return_value=(lane, debug)),
              patch('inference.pipeline.traffic_sign.detect', return_value=TrafficResult(signal=signal))):
            return planner.step(frame, now_sec=next(times))

    assert step('single').state is DrivingState.NORMAL
    assert step('dashed').state is DrivingState.NORMAL
    assert step('none').state is DrivingState.NORMAL
    assert step('dashed').state is DrivingState.NORMAL
    assert step('dashed').state is DrivingState.IN_ENTRY
    assert step('single').path_source is PathSource.YELLOW_CENTERLINE
    lost = step('none')
    assert lost.command.throttle == 0 and lost.command.steering == .1
    assert step('pair').state is DrivingState.IN_ENTRY
    assert step('pair').state is DrivingState.IN_ENTRY
    red = step('pair', TrafficSignal.RED)
    assert red.path_source is PathSource.STOP and red.command.throttle == 0
    assert step('pair').state is DrivingState.IN_ENTRY
    assert step('pair').state is DrivingState.IN_ENTRY
    assert step('pair').state is DrivingState.ROUNDABOUT_CIRCLE
