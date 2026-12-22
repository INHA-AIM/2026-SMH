"""Offline-only camera diagnostics. The planner has already produced its command."""
from contextlib import contextmanager
import csv

import cv2
import numpy as np


def lamp_candidate(frame):
    """Inspect an illuminated core, chromatic rim and dark housing at 320x180.

    This comparison misses red lamps. Keep it entirely outside the planner.
    Coordinates refer to the resized image. Red candidates have priority.
    """
    if frame.shape[:2] != (180, 320):
        frame = cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(frame[:90], cv2.COLOR_BGR2HSV)
    red = cv2.inRange(hsv, (0, 105, 80), (8, 255, 255))
    red |= cv2.inRange(hsv, (170, 105, 80), (180, 255, 255))
    green = cv2.inRange(hsv, (45, 105, 80), (89, 255, 255))
    for color, mask in [('red', red), ('green', green)]:
        joined = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(joined, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if not 10 <= area <= 750:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if x <= 0 or y <= 0 or x+w >= 320 or max(w, h) > 1.65 * min(w, h):
                continue
            if area < .42*w*h or 4*np.pi*area < .50 * cv2.arcLength(contour, True)**2:
                continue
            core = frame[y+h//4:y+h-h//4, x+w//4:x+w-w//4]
            if core.max() < 245 or core.min(axis=2).max() < 140:
                continue
            patch = mask[y:y+h, x:x+w]
            rim = (patch[:h//3+1], patch[-h//3:], patch[:, :w//3+1], patch[:, -w//3:])
            if any(cv2.countNonZero(edge) < max(2, area*.06) for edge in rim):
                continue
            pad = max(2, round((w+h)/6))
            near = hsv[max(0, y-pad):y+h+pad, max(0, x-pad):x+w+pad, 2]
            dark = np.count_nonzero(near < 70) - np.count_nonzero(hsv[y:y+h, x:x+w, 2] < 70)
            if dark >= .20 * (near.size - h*w):
                return color, x, y, w, h
    return 'unknown', None, None, None, None


@contextmanager
def debug_output(dest, stride, enabled):
    if not enabled:
        yield None
        return
    name = str(dest/'debug.avi')
    # Constant-rate preview. The CSV contains actual bag timestamps.
    video = cv2.VideoWriter(name, cv2.VideoWriter_fourcc(*'MJPG'), max(1., 30/stride), (992, 380))
    try:
        if not video.isOpened():
            raise RuntimeError('OpenCV MJPEG video writer unavailable')
        with (dest/'light_audit.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['frame', 'stamp_ns', 'planner', 'candidate', 'x', 'y', 'w', 'h'])

            def capture(frame, row, planner, result):
                video.write(render(frame, row, planner, result))
                writer.writerow([row['frame'], row['stamp_ns'], row['light'], *lamp_candidate(frame)])

            yield capture
    finally:
        video.release()


def render(frame, row, planner, result):
    d = planner.lane_debug
    lane = result.lane
    overlay = np.zeros_like(d.bev)
    overlay[lane.drivable_area > 0] = (85, 65, 25)
    overlay[d.white_bev > 0] = (240, 240, 240)
    overlay[d.yellow_bev > 0] = (0, 192, 255)
    mpp = lane.meters_per_pixel
    origin = (overlay.shape[1]-1)*.5

    def pixel(x, y):
        return round(origin-y/mpp), round((lane.x_forward_max-x)/mpp)

    if row['path'] not in ('hold_previous', 'none', 'stop') and mpp > 0:
        line = [pixel(x, y) for x, y in planner.debug_path[:, :2] if np.isfinite(x+y)]
        if line:
            cv2.polylines(overlay, [np.int32(line)], False, (130, 255, 45), 3, cv2.LINE_AA)
        x = row['target_x_m']
        if row['path'] != 'mask_drivable':
            x -= planner.config.perception_to_rear_axle_x_m
        marker = pixel(x, row['target_y_m'])
        if row['path'] == 'mask_drivable' and 'mask_com_cx' in result.debug:
            marker = (round(result.debug['mask_com_cx']), round(result.debug['mask_com_cy']))
        cv2.drawMarker(overlay, marker, (220, 60, 255), cv2.MARKER_CROSS, 21, 3)

    panel = np.full((380, 992, 3), (28, 25, 23), np.uint8)

    def label(x, y, text, color=(235, 238, 239)):
        cv2.putText(panel, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .48, color, 1, cv2.LINE_AA)

    label(12, 23, f"Camera    #{row['frame']}    {row['light']} / {row['turn']}")
    label(345, 23, 'BEV')
    label(668, 23, 'Paint / road / path / target')
    panel[35:215, 12:332] = cv2.resize(frame, (320, 180))
    panel[35:305, 345:665] = cv2.resize(d.bev, (320, 270))
    panel[35:305, 668:988] = cv2.resize(overlay, (320, 270))
    label(12, 243, row['state'], (195, 230, 90))
    label(12, 269, row['decision'])
    label(12, 295, row['path'])
    label(12, 334, f"Steer {row['steering']:+.3f}    throttle {row['throttle']:.3f}    target y {row['target_y_m']:+.3f} m")
    if row['state'].startswith('roundabout'):
        bar = '-' if row['bar_range_m'] is None else f"{row['bar_range_m']:.2f} m"
        label(12, 361, f"Arc rows {row['ring_rows']}    Bar {bar}    Passes {row['passes']}")
    else:
        label(12, 361, f"IN paired / single rows {row['entry_pairs']} / {row['entry_single']}    gaps {row['entry_gaps']}    aligned {row['entry_aligned']}")
    label(682, 335, 'Centerline or mask reference', (130, 255, 45))
    label(682, 362, 'Target', (220, 100, 255))
    return panel
