import cv2
import numpy as np

from inference.modules.perception.return_lane import ReturnLane, white_path
from inference.modules.perception.types import LaneDebugFrame, LaneDetections


def test_white_recovery_requires_pairs_and_ignores_cross_stripe():
    lane = LaneDetections(meters_per_pixel=.004, x_forward_max=1.5)
    frame = np.zeros((321, 386, 3), np.uint8)
    debug = LaneDebugFrame(bev=frame)
    assert not white_path(debug, lane, .175, missing=True).valid
    cv2.line(frame, (149, 0), (149, 320), (255,)*3, 6)
    assert not white_path(debug, lane, .175, missing=True).valid
    cv2.line(frame, (237, 0), (237, 320), (255,)*3, 6)
    cv2.line(frame, (149, 248), (237, 248), (255,)*3, 7)
    result = white_path(debug, lane, .175, missing=False)
    assert result.paired >= 30
    np.testing.assert_allclose(result.points[:, 1], 0., atol=.004)
    returning = ReturnLane(complete=True)
    assert returning.observe(debug, lane, .175, missing=False).valid
    frame.fill(0)
    assert not returning.observe(debug, lane, .175, missing=True).valid


def test_return_confirmation_requires_uninterrupted_observations():
    returning = ReturnLane()
    assert not returning.confirm(True)
    assert not returning.confirm(True)
    returning.interrupt()
    assert not returning.confirm(True)
    assert not returning.confirm(False)
    assert not returning.confirm(True)
    assert not returning.confirm(True)
    assert returning.confirm(True)
    returning.interrupt()
    assert returning.complete


def test_steering_filter_uses_elapsed_time():
    once = ReturnLane.smooth(.8, -.1, .06)
    twice = ReturnLane.smooth(.8, ReturnLane.smooth(.8, -.1, .03), .03)
    np.testing.assert_allclose(once, twice)
    assert -.1 < once < .8
    assert abs(ReturnLane.smooth(.8, -.1, .5) - .8) < .001
