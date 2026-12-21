"""Offline, unpaced rosbag2 evaluation. No ROS context, publishers or devices."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import platform
import sqlite3
import time
from collections import Counter
from contextlib import closing
from dataclasses import replace
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml
from control_msgs.msg import Control
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

from inference.pipeline import MainPlanner, load_planner_config
from inference.modules.direction_sign import detector
from bag_paths import ROUTES, resolve_bag

CAMERA = '/camera/image/compressed'
ROOT = Path(__file__).resolve().parents[1]
BAGS = Path(os.environ.get('SMH_DATA', ROOT.parent / 'data')) / 'bags'


def environment():
    files = [ROOT/'config'/filename for filename in
             ('main_planner.yaml', 'lane_vision.yaml', 'vehicle_config.yaml')]
    if detector.ort is not None:
        try:
            model = detector._model_path()
            if model.is_file():
                files.append(model)
        except FileNotFoundError:
            pass
    return dict(arch=platform.machine(), opencv=cv2.__version__, numpy=np.__version__,
                onnxruntime=getattr(detector.ort, '__version__', None),
                sha256={file.name: hashlib.sha256(file.read_bytes()).hexdigest() for file in files})


def records(bag):
    """Only camera and optional reference control. Keep recorded order on ties."""
    info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if info['storage_identifier'] != 'sqlite3':
        raise ValueError('Expected a Humble sqlite3 bag')
    previous = None
    for name in info['relative_file_paths']:
        db = (bag / name).resolve(strict=True)
        if db.parent != bag or db.suffix != '.db3':
            raise ValueError(f'Unexpected bag segment {db}')
        with closing(sqlite3.connect(db.as_uri() + '?mode=ro&immutable=1', uri=True)) as conn:
            sql = """SELECT m.timestamp, t.name, t.type, t.serialization_format, m.data
                     FROM messages m JOIN topics t ON m.topic_id=t.id
                     WHERE t.name IN (?, '/control') ORDER BY m.timestamp, m.id"""
            for ns, topic, kind, fmt, data in conn.execute(sql, (CAMERA,)):
                expected, cls = (('sensor_msgs/msg/CompressedImage', CompressedImage)
                                 if topic == CAMERA else ('control_msgs/msg/Control', Control))
                if kind != expected or fmt != 'cdr' or (previous is not None and ns < previous):
                    raise ValueError(f'Invalid message at {name} {ns} {topic} {kind} {fmt}')
                previous = ns
                yield ns, topic, deserialize_message(data, cls)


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


def evaluate(bag, planner, dest, stride=1, limit=None):
    env = environment()
    dest.mkdir(parents=True, exist_ok=False)
    rows = []
    controls = index = 0
    with (dest/'recorded.csv').open('w', newline='') as ref, (dest/'predicted.csv').open('w', newline='') as out:
        reference = csv.writer(ref)
        reference.writerow(['stamp_ns', 'steering', 'throttle'])
        for ns, topic, msg in records(bag):
            if topic != CAMERA:
                reference.writerow([ns, msg.steering, msg.throttle])
                controls += 1
                continue
            index += 1
            if (index-1) % stride:
                continue
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError(f'Cannot decode frame {index} at {ns}')
            start = time.perf_counter()
            result = planner.step(frame, now_sec=ns / 1e9)
            elapsed = (time.perf_counter()-start)*1000
            row = dict(frame=index-1, stamp_ns=ns, path=result.path_source.value,
                       decision=result.decision, state=result.state.value,
                       target_y_m=result.debug['target_y'], steering=result.command.steering,
                       throttle=result.command.throttle, light=result.traffic.signal.value,
                       turn=result.traffic.turn.value, fork=int(result.lane.fork_active),
                       white=int(result.lane.white_visible), yellow=int(result.lane.yellow_visible),
                       step_ms=round(elapsed, 5))
            if not rows:
                writer = csv.DictWriter(out, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            rows.append(row)
            if limit and len(rows) >= limit:
                break
    if not rows:
        raise ValueError(f'No {CAMERA} messages in {bag}')
    env['onnx_session'] = detector._session is not None
    summary = dict(session=bag.name, stride=stride, controls=controls,
                   isolated_led=planner.config.isolated_led, stop_on_red=planner.config.stop_on_red,
                   stop_on_aruco=planner.config.stop_on_aruco,
                   require_green=planner.config.require_green_to_start, trim=planner.steer_trim, environment=env,
                   route=planner.config.route_mode.value, tracker=planner.config.normal_tracker,
                   **summarize(rows, planner.steer_trim))
    (dest/'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(os.path.relpath(dest, ROOT), json.dumps({k: v for k, v in summary.items()
                                             if k != 'environment'}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', help='alias, folder name or rosbag2 directory')
    parser.add_argument('--route', choices=['in', 'out'])
    parser.add_argument('--tracker', choices=['mask_p', 'pp', 'hybrid', 'stanley'])
    parser.add_argument('--tracking-only', action='store_true',
                        help='offline tracker comparison without mission stop gates')
    parser.add_argument('--stride', type=int, default=1)
    parser.add_argument('--limit', type=int)
    args = parser.parse_args()
    if args.stride < 1 or (args.limit is not None and args.limit < 1):
        parser.error('stride and limit must be positive')
    os.environ['SMH_VISION_PROFILE'] = 'real_car'
    bag = resolve_bag(args.session, BAGS)
    route = args.route or ROUTES.get(bag.name)
    cfg = load_planner_config(ROOT/'config/main_planner.yaml', route_mode=route, profile='real')
    if args.tracking_only:
        cfg = replace(cfg, require_green_to_start=False, stop_on_red=False, stop_on_aruco=False)
    if args.tracker:
        cfg = replace(cfg, normal_tracker=args.tracker)
    trim = float(yaml.safe_load((ROOT/'config/vehicle_config.yaml').read_text())['STEER_TRIM'])
    dest = ROOT / 'runs' / 'replay' / bag.name / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    cv2.setNumThreads(1)
    evaluate(bag, MainPlanner(cfg, steer_trim=trim), dest, args.stride, args.limit)


if __name__ == '__main__':
    main()
