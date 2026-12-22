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
from replay_debug import debug_output
from replay_metrics import summarize
from replay_profile import profiling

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


def evaluate(bag, planner, dest, stride=1, limit=None, debug=False, *, offset=0, profile=False):
    if not 0 <= offset < stride:
        raise ValueError('Offset must be in [0, stride)')
    planner.capture_debug = debug
    env = environment()
    dest.mkdir(parents=True, exist_ok=False)
    rows = []
    controls = index = 0
    with (profiling(profile) as timing, debug_output(dest, stride, debug) as capture,
          (dest/'recorded.csv').open('w', newline='') as ref,
          (dest/'predicted.csv').open('w', newline='') as out):
        reference = csv.writer(ref)
        reference.writerow(['stamp_ns', 'steering', 'throttle'])
        for ns, topic, msg in records(bag):
            if topic != CAMERA:
                reference.writerow([ns, msg.steering, msg.throttle])
                controls += 1
                continue
            index += 1
            if (index-1) % stride != offset:
                continue
            if timing:
                decode_start = time.perf_counter()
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
                       step_ms=round(elapsed, 5), target_x_m=result.debug['target_x'],
                       confidence=result.debug['path_confidence'],
                       entry_pairs=result.debug['entry_pairs'], entry_single=result.debug['entry_single'],
                       entry_gaps=result.debug['entry_gaps'], entry_aligned=int(result.debug['entry_aligned']),
                       ring_rows=result.debug['ring_rows'], bar_range_m=result.debug['bar_range_m'],
                       passes=result.debug['in_fork_pass_count'], pass_event=int(result.debug['moment_rising']))
            if timing:
                timing.record(row, (start-decode_start)*1000)
            if capture is not None:
                capture(frame, row, planner, result)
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
    summary = dict(session=bag.name, stride=stride, stride_offset=offset, controls=controls,
                   entry_tracking=planner.config.track_in_entry, debug_video=debug,
                   ring_tracking=planner.config.track_ring, direction_enabled=not planner.config.track_ring,
                   states=Counter(r['state'] for r in rows),
                   isolated_led=planner.config.isolated_led, stop_on_red=planner.config.stop_on_red,
                   stop_on_aruco=planner.config.stop_on_aruco,
                   require_green=planner.config.require_green_to_start, trim=planner.steer_trim, environment=env,
                   route=planner.config.route_mode.value, tracker=planner.config.normal_tracker,
                   **summarize(rows, planner.steer_trim))
    if timing:
        summary['profile_p50_p95_ms'] = timing.save(dest)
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
    parser.add_argument('--roundabout', action='store_true',
                        help='evaluate the IN circle tracker offline, preserving the real camera profile')
    parser.add_argument('--profile', action='store_true', help='write stage timings to profile.csv')
    parser.add_argument('--debug', action='store_true', help='save debug.avi and independent light_audit.csv')
    parser.add_argument('--stride', type=int, default=1)
    parser.add_argument('--stride-offset', type=int, default=0,
                        help='first sampled camera frame in [0, stride)')
    parser.add_argument('--limit', type=int)
    args = parser.parse_args()
    if args.stride < 1 or (args.limit is not None and args.limit < 1):
        parser.error('stride and limit must be positive')
    if not 0 <= args.stride_offset < args.stride:
        parser.error('--stride-offset must be in [0, stride)')
    os.environ['SMH_VISION_PROFILE'] = 'real_car'
    bag = resolve_bag(args.session, BAGS)
    route = args.route or ROUTES.get(bag.name)
    cfg = load_planner_config(ROOT/'config/main_planner.yaml', route_mode=route, profile='real',
                              replay_roundabout=args.roundabout)
    if args.roundabout and not cfg.track_ring:
        parser.error('--roundabout requires an IN route')
    if args.tracking_only:
        cfg = replace(cfg, require_green_to_start=False, stop_on_red=False, stop_on_aruco=False)
    if args.tracker:
        cfg = replace(cfg, normal_tracker=args.tracker)
    trim = float(yaml.safe_load((ROOT/'config/vehicle_config.yaml').read_text())['STEER_TRIM'])
    dest = ROOT / 'runs' / 'replay' / bag.name / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    cv2.setNumThreads(1)
    evaluate(bag, MainPlanner(cfg, steer_trim=trim), dest, args.stride, args.limit, args.debug,
             offset=args.stride_offset, profile=args.profile)


if __name__ == '__main__':
    main()
