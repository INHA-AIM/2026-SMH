"""Timestamped camera metrics shared by full runs and annotated windows."""
from collections import Counter

import numpy as np


def summarize(rows, trim):
    valid = [r['path'] not in ('none', 'hold_previous', 'stop') for r in rows]
    pairs = [(a, b) for i, (a, b) in enumerate(zip(rows, rows[1:])) if valid[i] and valid[i+1]]
    flips = 0
    last = 0
    for ok, row in zip(valid, rows):
        steering = row['steering'] - trim
        if not ok:
            last = 0
        elif abs(steering) > 0.03:
            flips += int(last * steering < 0)
            last = steering
    seconds = (rows[-1]['stamp_ns'] - rows[0]['stamp_ns']) * 1e-9
    def delta(key):
        return round(float(np.mean([abs(a[key]-b[key]) for a,b in pairs])), 6) if pairs else None
    largest = max(pairs, key=lambda ab: abs(ab[0]['steering'] - ab[1]['steering']), default=None)
    loss = streak = 0
    start = None
    for index, row in enumerate(rows):
        streak = streak + 1 if row['path'] in ('none', 'hold_previous') else 0
        if streak > loss:
            loss, start = streak, rows[index + 1 - streak]['frame']
    return dict(
        largest_steer_step_frame=largest[1]['frame'] if largest else None,
        longest_loss_frames=loss, longest_loss_start=start,
        frames=len(rows), seconds=round(seconds, 6), valid_pairs=len(pairs),
        lost=sum(r['path'] in ('none', 'hold_previous') for r in rows),
        stops=sum(r['path'] == 'stop' for r in rows),
        mean_abs_target_y_delta_m=delta('target_y_m'), mean_abs_steer_delta=delta('steering'),
        flips=flips, flips_per_sec=round(flips/seconds, 4) if seconds else None,
        saturated=sum(abs(r['steering']) >= 0.99 for r in rows),
        step_ms_p50_p95=np.percentile([r['step_ms'] for r in rows], [50, 95]).round(3).tolist(),
        paths=Counter(r['path'] for r in rows), signals=Counter(r['light'] for r in rows),
        signs=Counter(r['turn'] for r in rows), forks=sum(r['fork'] for r in rows),
    )
