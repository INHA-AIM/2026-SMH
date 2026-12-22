"""Fit local arcs to current camera paint in ground-plane metres (forward, left)."""
from dataclasses import dataclass
from functools import lru_cache
import math

import cv2
import numpy as np

from .entry import yellow_paint


# Longitudinal samples shared by both lane boundaries and the centre path.
FORWARD = np.arange(.24, 1.041, .032, dtype=np.float32)


@dataclass(frozen=True)
class Arc:
    points: np.ndarray
    cx: float
    cy: float
    coverage: int
    near: int
    white: bool = False

    @property
    def confidence(self):
        return self.coverage / len(FORWARD)


@lru_cache(maxsize=4)
def _templates(shape, mpp, x_max, radius, half, left):
    """Indices [centre y, centre x, boundary, sample] with a sentinel off image."""
    h, w = shape
    rows = np.rint((x_max - FORWARD) / mpp).astype(int)
    # Mirror left bends into the same frame. At the exit the arc's centre
    # starts ahead of the camera and moves back as the car rounds the turn.
    cx = np.arange(-.60, .951 if left else .201, .025, dtype=np.float32)
    cy = np.arange(-radius - .18, -radius + (.501 if left else .211), .01, dtype=np.float32)
    dx = FORWARD - cx[:, None, None]
    edge = np.array([radius + half, radius - half], np.float32)[:, None]
    y = np.sqrt(np.maximum(edge**2 - dx**2, 0)) + cy[:, None, None, None]
    cols = np.rint(w * .5 - y / mpp).astype(int)
    valid = ((rows >= 0) & (rows < h) & (cols >= 0) & (cols < w) & (np.abs(dx) < edge))
    return cx, cy, np.where(valid, rows * w + cols, h * w)


def fit_arc(mask, mpp, x_max, radius, half, prior=None, left=False, *, white=False, prior_scale=1.):
    """Score both offsets, allowing a single visible stripe near occlusions."""
    if (not mask.size or not all(map(math.isfinite, (mpp, x_max, radius, half)))
            or mpp <= 0 or not 0 < half < radius or not np.any(mask)):
        return None
    cx, cy, index = _templates(mask.shape, mpp, x_max, radius, half, left)
    if left:
        mask = cv2.flip(mask, 1)
    # Distance to current paint. Beyond 35 mm a sample casts no vote.
    dist = cv2.distanceTransform((mask == 0).astype(np.uint8), cv2.DIST_L2, 3)
    values = np.append(np.maximum(0., 1. - dist * (mpp / .035)), np.float32(0))
    votes = values[index]
    scores = votes.sum(axis=(-1, -2))
    px, py = prior if prior is not None else (-.25, -radius)
    scores -= (((cx - px) / .125)**2 + ((cy[:, None] - py) / .065)**2) / prior_scale**2
    i, j = np.unravel_index(scores.argmax(), scores.shape)
    hits = votes[i, j].max(axis=0) > .35
    a, b = float(cx[j]), float(cy[i])
    obs = FORWARD[(np.abs(FORWARD - a) < radius) & hits]
    if len(obs) < 4:
        return None
    path = np.column_stack((obs, b + np.sqrt(radius**2 - (obs - a)**2)))
    if left:
        path[:, 1] *= -1
    return Arc(path, a, b, int(hits.sum()), int(hits[:10].sum()), white)


def _bright_stripes(bev, mpp):
    """Retain narrow white runs when reflection clips the yellow channel."""
    white = cv2.inRange(bev, (212, 212, 212), (255, 255, 255))
    width = round(.135 / mpp) | 1
    broad = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((1, width), np.uint8))
    stripes = cv2.subtract(white, broad)
    return cv2.morphologyEx(stripes, cv2.MORPH_OPEN, np.ones((1, 3), np.uint8))


def crossing_range(mask, mpp, x_max):
    """Forward distance to the short transverse stripe at the diverging fork."""
    h, w = mask.shape
    if not mask.size or mpp <= 0:
        return None
    top = max(0, round((x_max - .80) / mpp))
    if top >= h:
        return None
    lines = cv2.HoughLinesP(mask[top:], 1, np.pi / 180, threshold=max(1, round(.13 / mpp)),
                            minLineLength=.17 / mpp, maxLineGap=.012 / mpp)
    if lines is None:
        return None
    candidates = []
    for x1, y1, x2, y2 in lines.reshape(-1, 4):
        dx, dy = int(x2 - x1), int(y2 - y1)
        if not .08 * dx < dy < .88 * dx:
            continue
        x = x_max - (top + (y1 + y2) * .5) * mpp
        y = (w - x1 - x2) * mpp * .5
        if .22 <= x <= .60 and -.235 < y < .095 and .18 < np.hypot(dx, dy) * mpp < .48:
            candidates.append(x)
    return float(np.median(candidates)) if candidates else None


def preview_range(mask, mpp, x_max, radius, half, arc):
    """Look for a stripe spanning the lane farther along the observed bend.

    Measure transverse paint at small angular offsets from the local radius.
    Ignore the actual boundaries. This preview can only support a later near
    observation, never count a pass or directly select an exit.
    """
    forward = np.arange(.51, 1.231, .01)
    sine = (forward - arc.cx) / radius
    side = arc.cy + radius * np.sqrt(np.maximum(0., 1. - sine**2))
    angle = np.arcsin(np.clip(sine, -1., 1.))[None, :, None]
    angle = angle + np.arange(-.30, .31, .10)[:, None, None]
    offsets = np.linspace(-half + .045, half - .045, 14)
    x = forward[None, :, None] + np.sin(angle) * offsets
    y = side[None, :, None] + np.cos(angle) * offsets
    h, w = mask.shape
    cols = np.rint(w * .5 - y / mpp).astype(int)
    rows = np.rint((x_max - x) / mpp).astype(int)
    valid = ((rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
             & (sine[None, :, None] < 1.) & (angle >= .08) & (angle < 1.38)
             & (side[None, :, None] > -.61))
    painted = mask.ravel()[np.where(valid, rows * w + cols, 0)] > 0
    support = (painted & valid).sum(axis=-1).max(axis=0)
    i = support.argmax()
    return float(forward[i]) if support[i] >= 8 else None


@dataclass
class PassMarker:
    """Count a closing approach once, requiring clearance before another pass."""
    farthest: float = 0.
    last_seen: float | None = None
    last_pass: float | None = None
    latched: bool = False

    def interrupt(self):
        self.farthest = 0.

    def update(self, distance, now, min_separation, *, preview=False, sparse=False):
        if self.last_seen is not None:
            gap = now - self.last_seen
            if gap <= 0 or gap > .65:
                self.interrupt()
            if gap > 1.:
                self.latched = False
        if distance is None:
            return False
        self.last_seen = now
        self.farthest = max(self.farthest, distance)
        closing = self.farthest - distance
        if self.latched or preview or closing < .025:
            return False
        if distance > .43 and not (sparse and closing >= .14):
            return False
        if self.last_pass is not None and now - self.last_pass < min_separation:
            return False
        self.latched = True
        self.last_pass = now
        return True


class RingTracker:
    """History ranks hypotheses. Every returned path needs fresh support."""
    def __init__(self):
        self.marker = PassMarker()
        self.prior = None
        self.last_fit = None
        self.exit_prior = None
        self.straight = False

    def update(self, debug, lane, config, now, *, sparse=False):
        preview = False
        if self.last_fit is not None and not 0 <= now - self.last_fit <= .65:
            self.prior = None
        mpp, x_max = lane.meters_per_pixel, lane.x_forward_max
        if not debug.bev.size or not math.isfinite(mpp) or mpp <= 0:
            return None, None, self.marker.update(None, now, config.min_lap_time_sec)
        paint = yellow_paint(debug.bev, debug.yellow_bev)
        geometry = mpp, x_max, config.ring_radius_m, config.track_half_width_m, self.prior
        arc = fit_arc(paint, *geometry)
        distance = None
        # Acquire on sustained yellow support across the field of view. Dashed
        # paint can leave fewer rows once the car reaches the junction.
        if arc and arc.near >= 3 and arc.coverage >= (10 if self.prior else 22):
            distance = crossing_range(paint, mpp, x_max)
            if distance is None and sparse:
                distance = preview_range(paint, mpp, x_max, config.ring_radius_m,
                                         config.track_half_width_m, arc)
                preview = distance is not None
        elif self.prior:
            # Clipped paint can sustain a bend, never start one or count a pass.
            arc = fit_arc(_bright_stripes(debug.bev, mpp), *geometry, white=True)
            if not arc or arc.near < 3 or arc.coverage < 14:
                arc = None
        else:
            arc = None
        if arc:
            self.prior = arc.cx, arc.cy
            self.last_fit = now
        event = self.marker.update(distance, now, config.min_lap_time_sec,
                                   preview=preview, sparse=sparse)
        return arc, distance, event

    def exit_path(self, debug, lane, config, *, sparse_interval=0.):
        if self.straight or not debug.bev.size:
            return None
        paint = yellow_paint(debug.bev, debug.yellow_bev)
        # Allow greater displacement between observations of the turn. The
        # first fit uses the approach geometry even if frames are far apart.
        scale = math.sqrt(30. * sparse_interval) if self.exit_prior and sparse_interval else 1.
        arc = fit_arc(paint, lane.meters_per_pixel, lane.x_forward_max, config.exit_radius_m,
                      config.track_half_width_m, self.exit_prior or (.83, -.77), left=True,
                      prior_scale=scale)
        # Once past the bend, prefer the outgoing straight over nearby
        # crossing paint. Never latch the straight on a missing approach.
        if self.exit_prior and self.exit_prior[0] < 0 and (not arc or arc.coverage < 21):
            self.straight = True
            return None
        if arc and arc.coverage >= 18 and arc.near >= 4:
            self.exit_prior = arc.cx, arc.cy
            return arc
        return None
