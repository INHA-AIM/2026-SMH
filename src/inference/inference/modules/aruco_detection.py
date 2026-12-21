"""ArUco facade — do not edit unless coordinating detector + stop_logic."""

from __future__ import annotations

import numpy as np

from inference.modules.aruco import detect_markers, should_stop_for_markers
from inference.modules.aruco.stop_logic import StopDebouncer
from inference.types import ArucoResult


def detect(frame: np.ndarray, *, now: float | None = None, debouncer: StopDebouncer | None = None) -> ArucoResult:
    """Run detector + stop logic and return a unified ArucoResult."""
    marker_ids = detect_markers(frame)
    update = debouncer.update if debouncer is not None else should_stop_for_markers
    should_stop, marker_id = update(marker_ids, now=now)
    return ArucoResult(
        detected=bool(marker_ids),
        marker_id=marker_id,
        should_stop=should_stop,
    )
