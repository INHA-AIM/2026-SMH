"""Local paint association for the initial white-to-yellow split.

All points are camera-ground (forward, left) in metres. History disambiguates
single edges; it never supplies path points for a missing observation.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class StripePath:
    points: np.ndarray
    paired: int = 0
    single: int = 0
    gaps: int = 0
    aligned: bool = False

    @property
    def valid(self) -> bool:
        return len(self.points) >= 5


EMPTY = StripePath(np.empty((0, 2), np.float32))


def paint_path(
    mask: np.ndarray,
    mpp: float,
    x_max: float,
    half_width: float,
    previous: float | None = None,
) -> StripePath:
    """Follow near-to-far runs, bridging gaps in dashed paint in metric space."""
    if not mask.size or mpp <= 0 or not np.any(mask):
        return EMPTY
    h, w = mask.shape
    # About 39 transverse samples from 0.22 to 1.15 m in the calibrated view.
    step = max(1, round(.024 / mpp))
    rows = np.arange(h-1, -1, -step)
    rows = rows[x_max - rows*mpp <= 1.15]
    # A connected stripe has two pixel edges, not two lane boundaries.
    edges = np.diff(np.pad((mask[rows] > 0).astype(np.int8), ((0, 0), (1, 1))))
    rr, starts = np.where(edges == 1)
    _, ends = np.where(edges == -1)
    runs = [[] for _ in rows]
    for i, a, b in zip(rr.tolist(), starts.tolist(), ends.tolist()):
        if .006 <= (b-a)*mpp <= .105:
            runs[i].append((w-a-b)*.5*mpp)
    points = []
    paired = single = gaps = near_pairs = 0
    slope = 0.
    for row, paint in zip(rows, runs):
        if not paint:
            continue
        x = float(x_max - row*mpp)
        if points:
            dx = x-points[-1][0]
            if dx > .22:
                break
            expected = points[-1][1] + dx*slope
        else:
            if x > .68:
                break
            expected = previous if previous is not None else 0.
        # At a bend the width measured across an image row increases.
        half = half_width * min(1.4, (1+slope*slope)**.5)
        left = min(paint, key=lambda y: abs(y-expected-half))
        right = min(paint, key=lambda y: abs(y-expected+half))
        both = 1.35*half_width < left-right < 3.1*half_width
        if both:
            center = (left+right)*.5
        else:
            center = min((left-half, right+half), key=lambda y: abs(y-expected))
        if abs(center-expected) > (.09 if points else .17):
            continue
        if points:
            gaps += int(dx > 1.5*step*mpp)
            slope = .65*slope + .35*max(-1.4, min(1.4, (center-points[-1][1])/dx))
        points.append((x, center))
        paired += int(both)
        single += int(not both)
        near_pairs += int(both and x < .65 and left > 0 > right)
    if len(points) < 5 or points[-1][0]-points[0][0] < .12:
        return EMPTY
    x, y = np.array(points).T
    # Smooth stripe quantization before heading and curvature are differentiated.
    coef = np.polyfit(x, y, 2 if np.ptp(x) > .35 else 1)
    path = np.column_stack((x, np.polyval(coef, x))).astype(np.float32)
    heading = float(np.polyval(np.polyder(coef), .4))
    # Dashed and solid stripes coexist through the split. Require nearly
    # continuous paint on both sides before reusing the circle controller.
    aligned = (near_pairs >= 8 and paired >= 23 and
               paired >= .72 * len(points) and abs(heading) < .32)
    return StripePath(path, paired, single, gaps, aligned)


def yellow_paint(bev, tuned):
    # Bright exposures clip the core of the yellow stripe. Include less
    # saturated shoulders but reject reflections on the warm road surface.
    hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
    bright = cv2.inRange(hsv, (9, 55, 170), (36, 255, 255))
    lit = cv2.inRange(hsv, (0, 0, 130), (179, 255, 255))
    mask = cv2.bitwise_or(cv2.bitwise_and(tuned, lit), bright)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))


def recover_paint(masks, prefer, mpp, x_max, half_width):
    """Recover a measured path when exposure removes the road surface mask."""
    hsv = cv2.cvtColor(masks['bev'], cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 212), (179, 92, 255))
    path = paint_path(white, mpp, x_max, half_width)
    used_yellow = False
    if prefer:
        yellow = yellow_paint(masks['bev'], masks['yellow'])
        alt = paint_path(yellow, mpp, x_max, half_width)
        if alt.valid and (not path.valid or alt.paired > path.paired):
            path, used_yellow = alt, True
    # Do not extrapolate from isolated bright specks.
    if path.paired < 3 and path.single < 10:
        return EMPTY, False
    return path, used_yellow


@dataclass
class EntryTracker:
    previous: float | None = None
    seen: int = 0
    straight: int = 0
    supported: int = 0
    aligned_pair: bool = False

    def reset(self):
        self.previous = None
        self.seen = self.straight = self.supported = 0
        self.aligned_pair = False

    def update(self, debug, lane, half_width: float, *, sparse=False) -> StripePath:
        if not debug.bev.size:
            self.reset()
            return EMPTY
        yellow = yellow_paint(debug.bev, debug.yellow_bev)
        path = paint_path(yellow, lane.meters_per_pixel, lane.x_forward_max,
                          half_width, self.previous)
        if sparse and self.previous is not None and path.paired < 4:
            # A stale single-edge choice can conceal a new matched pair.
            fresh = paint_path(yellow, lane.meters_per_pixel, lane.x_forward_max, half_width)
            if fresh.paired >= 12:
                path = fresh
        # One yellow-looking edge (e.g. a warm reflection) is ambiguous.
        # Require paired support to enter. A single edge can sustain a turn.
        self.seen = self.seen+1 if path.paired >= 4 else 0
        self.supported = self.supported + 1 if path.paired >= 12 else 0
        self.aligned_pair = self.supported >= 2 and (path.aligned or self.straight > 0)
        self.straight = self.straight+1 if path.aligned else 0
        if path.valid and (self.previous is not None or self.seen):
            self.previous = float(path.points[0, 1])
        else:
            self.previous = None
        return path
