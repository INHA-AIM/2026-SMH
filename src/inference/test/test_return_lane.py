import cv2
import numpy as np

from inference.modules.perception.return_lane import white_path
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
