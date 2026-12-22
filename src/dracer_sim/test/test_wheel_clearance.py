import math

import numpy as np
import pytest

from tools.wheel_clearance import offsets, summarize, wheel_points


def test_steered_tires_follow_urdf_hinges_and_cylinder_offsets():
    poses = np.array([[0., 0., 0.], [1., 2., math.pi/2]])
    tires = wheel_points(poses, np.array([[0., 0.], [.2, .3]]))
    np.testing.assert_allclose(tires[0, :, 1], [[.12, .129], [.12, -.129],
                                                [-.12, .129], [-.12, -.129]])
    assert tires[1, 0, 1, 1] < 2.12 < tires[1, 1, 1, 1]
    np.testing.assert_allclose(tires[1, 3, 1], [1.129, 1.88])


def test_segment_projection_is_signed_and_continuous():
    points = np.array([[.5, .1], [1.1, .5], [.7, -.02]])
    np.testing.assert_allclose(offsets(points, [(0, 0), (1, 0), (1, 1)]), [.1, -.1, -.02])


def test_two_wheels_counted_once_per_sample_with_actual_intervals():
    errors = np.zeros((5, 4, 2))
    errors[:, 0, 1] = .19
    errors[[0, 1, 4], 2, 1] = .18
    stats = summarize(np.array([1., 1.1, 1.5, 1.6, 1.7]), errors, 1.9)
    assert stats['two_outside'] == 3
    assert stats['two_outside_s'] == pytest.approx(.7)
    assert stats['intervals_s'] == [(1., 1.5), (1.7, 1.9)]
    assert stats['left_excess_m'] == pytest.approx(.015)
    assert stats['right_excess_m'] == 0.
