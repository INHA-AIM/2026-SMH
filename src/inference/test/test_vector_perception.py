"""Reference checks for row indexing, disjoint runs and one-pixel boundaries."""
import numpy as np
import pytest

from inference.modules.perception.blob.corridor import dt_strip_from_blob
from inference.modules.perception.blob.centerline import dt_ridge_mids, smooth_mids_1d
from inference.modules.perception.fork.ego_shape import row_segments, score_out_ego_fork_shape
from inference.modules.perception.fork.moment import dual_run_stats, gore_tip_ratio, row_runs
from inference.pipeline import MainPlanner


def test_pursuit_candidates_use_the_full_radius_at_a_float32_boundary():
    # OUT 144948 frame 2463: the original scalar test skipped the first
    # segment. Rounding the radius to float32 accepts an extra segment,
    # changing the curvature estimate and subsequent hybrid commands.
    xy = np.array([[.896, .00056726078], [.9, -.00026330567],
                   [.90399992, -.0011098023], [1.084, -.0556333]], np.float32)
    assert float(np.linalg.norm(xy[1])) < .9 < np.linalg.norm(xy[1].astype(np.float64))
    np.testing.assert_array_equal(MainPlanner._target_at_radius(xy, .9), xy[-1])


@pytest.mark.parametrize('columns', [1, 10, 385, 386])
def test_rows_match_inclusive_runs(columns):
    mask = np.random.default_rng(241).integers(0, 2, (32, columns), dtype=np.uint8)
    mask[:2] = 0
    mask[15:18] = 1
    mask[12, :] = 0
    mask[12, -1] = 1
    spans = []
    ends = []
    for row in mask:
        runs = row_runs(row)
        if len(runs) >= 2:
            spans.append((sum(runs[-1])-sum(runs[0]))*.5)
        ends.append(len(runs) > 1)
    assert dual_run_stats(mask, 0, len(mask)) == (100*len(spans)/len(mask),
                                                  np.median(spans) if spans else 0.)
    tip = -1
    for i, dual in enumerate(ends):
        if dual:
            tip = i
        elif tip >= 0:
            break
    assert gore_tip_ratio(mask) == (tip/len(mask) if tip >= 0 else -1.)
    strip, left, right = dt_strip_from_blob(mask, track_width_m=.35, meters_per_pixel=.004)
    for i, mid in enumerate(smooth_mids_1d(dt_ridge_mids(mask))):
        mid = float(mid) if np.isfinite(mid) else (columns-1)*.5
        a, b = max(0, int(np.floor(mid-43.75))), min(columns, int(np.ceil(mid+43.75))+1)
        row = mask[i].copy()
        row[:a] = row[b:] = 0
        np.testing.assert_array_equal(strip[i], row)
        indices = np.flatnonzero(row)
        expected = indices[[0, -1]] if len(indices) else [np.nan]*2
        np.testing.assert_allclose([left[i], right[i]], expected)


def test_two_widest_runs_use_first_tie_and_bridge_a_single_pixel():
    row = np.zeros(32, np.uint8)
    row[[0, 2, 8, 9, 10, 24, 25, 26]] = 1
    assert row_segments(row) == [(0, 2), (8, 10), (24, 26)]
    result = score_out_ego_fork_shape(np.tile(row, (100, 1)))
    assert result.max_sep == 8.
    assert result.w_far == 27.
