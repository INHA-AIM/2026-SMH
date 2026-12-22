"""White road after the IN exit. All distances use the current camera frame."""
from dataclasses import dataclass
import math

import cv2

from .entry import EMPTY, paint_path


def white_path(debug, lane, half_width, *, missing):
    """Follow paired paint across transverse markings and split road masks.

    A single bright line near the camera may be either boundary. When the
    centre strip disappears try both associations and require independent
    paired observations further up the road, never a cached path.
    """
    if debug is None or not debug.bev.size:
        return EMPTY
    white = cv2.inRange(cv2.cvtColor(debug.bev, cv2.COLOR_BGR2HSV), (0, 0, 212), (179, 92, 255))
    args = (white, lane.meters_per_pixel, lane.x_forward_max, half_width)
    best = paint_path(*args)
    if missing and best.paired < 8:
        for direction in (-1, 1):
            candidate = paint_path(*args, previous=direction*.4*half_width)
            if candidate.paired > best.paired:
                best = candidate
    return best if best.paired >= (8 if missing else 16) else EMPTY


@dataclass
class ReturnLane:
    """Commit once to white. Interrupted confirmations never carry across a stop."""
    white_frames: int = 0
    complete: bool = False
    paired: bool = False

    def interrupt(self):
        self.white_frames = 0

    def confirm(self, white):
        self.white_frames = self.white_frames + 1 if white else 0
        if self.white_frames >= 3:
            self.complete = True
        return self.complete

    def observe(self, debug, lane, half_width, *, missing):
        paint = white_path(debug, lane, half_width, missing=missing)
        # Until we see both sides, retain heading assistance for the sharp merge.
        self.paired |= paint.valid
        return paint

    @staticmethod
    def smooth(raw, previous, dt):
        return raw + math.exp(-dt/.06) * (previous-raw)
