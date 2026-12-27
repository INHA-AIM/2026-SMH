"""Exercise the offline boundary on real CDR without creating a ROS context."""
import csv
import json
from pathlib import Path
import sqlite3
import sys
from unittest.mock import patch

import cv2
import numpy as np
import pytest
import rclpy
from control_msgs.msg import Control
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage
import yaml

from inference.pipeline import MainPlanner, load_planner_config

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools'))
import replay
from bag_paths import resolve_bag


def bag_fixture(root, with_control):
    folder = root / 'bag_20260715_230145'
    folder.mkdir()
    (root/'sessions.csv').write_text('folder,course\n' + folder.name + ',out_cam\n')
    (folder/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'storage_identifier': 'sqlite3', 'relative_file_paths': ['sample.db3']}}))
    db = sqlite3.connect(folder/'sample.db3')
    db.executescript("""
        CREATE TABLE topics(id INTEGER PRIMARY KEY, name, type, serialization_format);
        CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id, timestamp, data);
        INSERT INTO topics VALUES
         (1,'/camera/image/compressed','sensor_msgs/msg/CompressedImage','cdr'),
         (2,'/control','control_msgs/msg/Control','cdr'),
         (3,'/joystick','joystick_msgs/msg/Joystick','cdr');
        INSERT INTO messages VALUES (1,3,100,'deliberately not CDR');
    """)
    camera = CompressedImage()
    camera.data = cv2.imencode('.jpg', np.zeros((180, 320, 3), np.uint8))[1].tobytes()
    for ns in [2500000000, 1200000000, 1750000000]:
        db.execute('INSERT INTO messages VALUES(NULL,1,?,?)', (ns, serialize_message(camera)))
    if with_control:
        db.execute('INSERT INTO messages VALUES(NULL,2,1200000000,?)',
                   (serialize_message(Control(throttle=0.5, steering=-0.25)),))
    db.commit()
    db.close()
    return folder


@pytest.mark.parametrize('with_control', [True, False])
def test_replay_cdr_and_clock(tmp_path, with_control):
    bag = bag_fixture(tmp_path, with_control)
    assert resolve_bag('out_cam', tmp_path) == resolve_bag(str(bag), tmp_path) == bag
    planner = MainPlanner(load_planner_config(route_mode='out', profile='real'))
    dest = tmp_path/'results'
    with patch.object(rclpy, 'init', side_effect=AssertionError), \
         patch.object(planner, 'step', wraps=planner.step) as step:
        replay.evaluate(bag, planner, dest, stride=2)
        assert [call.kwargs['now_sec'] for call in step.call_args_list] == pytest.approx([1.2, 2.5])
    with (dest/'recorded.csv').open() as f:
        records = list(csv.DictReader(f))
    assert len(records) == int(with_control)
    if records:
        assert float(records[0]['throttle']) == 0.5
    with (dest/'predicted.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert [row['frame'] for row in rows] == ['0', '2']
    assert all(float(row['throttle']) == 0 for row in rows)
    assert json.loads((dest/'summary.json').read_text())['frames'] == 2


def test_bad_segment_and_duplicate_alias(tmp_path):
    bag = bag_fixture(tmp_path, False)
    with (tmp_path/'sessions.csv').open('a') as file:
        file.write('another,out_cam\n')
    with pytest.raises(ValueError):
        resolve_bag('out_cam', tmp_path)
    (bag/'sample.db3').rename(tmp_path/'outside.db3')
    (bag/'sample.db3').symlink_to('../outside.db3')
    with pytest.raises(ValueError):
        list(replay.records(bag))


@pytest.mark.parametrize('gap', ['stop', 'none', 'hold_previous'])
def test_steer_delta_percentile_excludes_breaks_and_reads_old_runs(tmp_path, gap):
    from compare_replays import compare
    from replay_metrics import summarize

    rows = [dict(frame=i, stamp_ns=i*33000000, steering=value, path=gap if i == 2 else 'lane',
                 target_y_m=0., step_ms=1., light='unknown', turn='unknown', fork=0)
            for i, value in enumerate([0., .1, 1., -.8, -.5])]
    metrics = summarize(rows, 0.)
    assert metrics['valid_pairs'] == 2
    assert metrics['mean_abs_steer_delta'] == .2
    assert metrics['p95_abs_steer_delta'] == .29
    assert summarize(rows[1:4], 0.)['p95_abs_steer_delta'] is None

    summary = tmp_path/'summary.json'
    old = json.dumps(dict(session='old', route='in', stride=1, frames=len(rows)))
    summary.write_text(old)
    with (tmp_path/'predicted.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    assert compare([tmp_path])[0]['p95_abs_steer_delta'] == metrics['p95_abs_steer_delta']
    assert summary.read_text() == old


def test_comparison_refuses_shifted_time_axis(tmp_path):
    from compare_replays import compare
    a, b = tmp_path/'a', tmp_path/'b'
    for directory in (a, b):
        directory.mkdir()
        (directory/'summary.json').write_text(json.dumps(
            dict(session='same', route='in', stride=1, frames=1)))
        (directory/'predicted.csv').write_text('frame,stamp_ns\n0,23\n')
    assert len(compare([a, b])) == 2
    (b/'predicted.csv').write_text('frame,stamp_ns\n0,24\n')
    with pytest.raises(ValueError, match='timestamps'):
        compare([a, b])


def test_debug_video_preserves_predictions_and_counts(tmp_path):
    bag = bag_fixture(tmp_path, False)
    outputs = []
    for debug in (False, True):
        cfg = load_planner_config(route_mode='in', profile='real')
        dest = tmp_path/str(debug)
        replay.evaluate(bag, MainPlanner(cfg), dest, debug=debug)
        with (dest/'predicted.csv').open() as f:
            rows = list(csv.DictReader(f))
            for row in rows:
                row.pop('step_ms')
        outputs.append(rows)
        assert (dest/'debug.avi').exists() is debug
        assert (dest/'light_audit.csv').exists() is debug
        if debug:
            with (dest/'light_audit.csv').open() as stream:
                audit = list(csv.DictReader(stream))
            assert [(r['frame'], r['stamp_ns'], r['planner']) for r in audit] == [
                (r['frame'], r['stamp_ns'], r['light']) for r in rows
            ]
            assert all(r['candidate'] == 'unknown' for r in audit)
    assert outputs[0] == outputs[1]
    cap = cv2.VideoCapture(str(dest/'debug.avi'))
    try:
        for _ in outputs[0]:
            ok, frame = cap.read()
            assert ok and frame.shape == (380, 992, 3)
        assert not cap.read()[0]
    finally:
        cap.release()


def test_junction_labels_and_incomplete_runs(tmp_path):
    from compare_replays import split_metrics
    info = dict(session='bag_20260715_230316', route='in', stride=1, trim=.1)
    rows = [dict(frame=i, stamp_ns=i*33000000, path='yellow_centerline',
                 state='normal' if i < 277 else 'in_entry' if i < 380 else 'roundabout_circle',
                 steering=.1, target_y_m=.02, fork=0, step_ms=1, light='unknown', turn='unknown')
            for i in range(410)]
    with (tmp_path/'predicted.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows[:-1])
        stream.flush()
        with pytest.raises(ValueError, match='Incomplete'):
            split_metrics(tmp_path, info)
        writer.writerow(rows[-1])
    metrics = split_metrics(tmp_path, info)
    assert metrics['p95_abs_steer_delta'] == 0.
    assert (metrics['entry'], metrics['circle'], metrics['frames']) == (277, 380, 230)
    assert metrics['turn_frames'] == metrics['yellow_turn'] == 115
    with pytest.raises(ValueError, match='stride'):
        split_metrics(tmp_path, dict(info, stride=3))


def test_roundabout_scoring_requires_two_ordered_passes_and_the_exit(tmp_path):
    from compare_replays import roundabout_metrics
    info = dict(session='bag_20260715_230316', route='in', stride=1, trim=.1)
    rows = [dict(frame=i, stamp_ns=i*33000000, path='yellow_centerline',
                 state='roundabout_circle' if i < 1085 else 'roundabout_exit',
                 steering=.1, target_y_m=.02, fork=0, step_ms=1, light='unknown',
                 turn='unknown', passes=int(i >= 631) + int(i >= 1085),
                 pass_event=int(i in (631, 1085)), ring_rows=20)
            for i in range(1225)]

    def score():
        with (tmp_path/'predicted.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        return roundabout_metrics(tmp_path, info)

    result = score()
    assert result['frames'] == result['arc_frames'] == 695
    assert result['pass_frames'] == [631, 1085] and result['matched_passes']
    assert result['exit_frame'] == 1085
    rows[412]['pass_event'] = 1
    assert not score()['matched_passes']
    rows[412]['pass_event'] = 0
    rows[1085]['state'] = 'roundabout_circle'
    assert not score()['matched_passes']
    rows.pop()
    with pytest.raises(ValueError, match='Incomplete'):
        score()
    with pytest.raises(ValueError, match='stride'):
        roundabout_metrics(tmp_path, dict(info, stride=3))


def test_sparse_roundabout_scoring_keeps_camera_indices_and_checks_the_prefix(tmp_path):
    from compare_replays import roundabout_metrics
    info = dict(session='bag_20260715_230316', route='in', stride=14, stride_offset=1, trim=0.)
    rows = [dict(frame=i, stamp_ns=i*33000000, path='yellow_centerline',
                 state='roundabout_circle' if i < 1079 else 'roundabout_exit',
                 steering=0., target_y_m=.02, fork=0, step_ms=1, light='unknown',
                 turn='unknown', passes=int(i >= 631) + int(i >= 1079),
                 pass_event=int(i in (631, 1079)), ring_rows=20)
            for i in range(1, 1225, 14)]

    def score(**settings):
        with (tmp_path/'predicted.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        return roundabout_metrics(tmp_path, {**info, **settings})

    result = score()
    assert result['frames'] == 50 and result['exit_frame'] == 1079
    assert result['matched_passes'] and result['pass_frames'] == [631, 1079]
    rows[4]['state'] = 'roundabout_exit'
    assert not score()['matched_passes']
    rows[4]['state'] = 'normal'
    rows[4]['pass_event'] = 1
    assert not score()['matched_passes']
    with pytest.raises(ValueError, match='stride'):
        score(stride_offset=0)
    with pytest.raises(ValueError, match='stride'):
        score(stride_offset=14)
    rows.pop(3)
    with pytest.raises(ValueError, match='Incomplete'):
        score()


def test_stride_offsets_keep_absolute_frame_numbers_and_camera_timestamps(tmp_path):
    bag = bag_fixture(tmp_path, False)
    planner = MainPlanner(load_planner_config(route_mode='in', profile='real'))
    dest = tmp_path/'phase1'
    replay.evaluate(bag, planner, dest, stride=2, offset=1)
    with (dest/'predicted.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert [(r['frame'], r['stamp_ns']) for r in rows] == [('1', '1750000000')]
    assert json.loads((dest/'summary.json').read_text())['stride_offset'] == 1
    with pytest.raises(ValueError, match='Offset'):
        replay.evaluate(bag, planner, tmp_path/'bad', stride=2, offset=2)


def test_diagnostic_lamp_needs_core_rim_and_dark_housing():
    from replay_debug import lamp_candidate
    image = np.zeros((180, 320, 3), np.uint8)
    cv2.circle(image, (87, 46), 8, (0, 255, 0), -1)
    assert lamp_candidate(image)[0] == 'unknown'
    cv2.circle(image, (87, 46), 3, (255, 255, 255), -1)
    assert lamp_candidate(image) == ('green', 79, 38, 17, 17)
    cv2.circle(image, (190, 18), 7, (0, 0, 255), -1)
    cv2.circle(image, (190, 18), 2, (255, 255, 255), -1)
    assert lamp_candidate(image)[0] == 'red'
    image[np.all(image == 0, axis=2)] = 200
    assert lamp_candidate(image)[0] == 'unknown'


def test_return_uses_fixed_suffix_not_observed_transition(tmp_path):
    from compare_replays import return_metrics
    data = dict(route='in', session='bag_20260715_212049', stride=1, trim=.1)
    with (tmp_path/'predicted.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow('frame stamp_ns fork steering target_y_m step_ms state path light turn'.split())
        for i in range(1791):
            writer.writerow([i, i*1000000, 0, .2, .05, 30, 'normal',
                             'white_centerline' if i >= 1087 else 'none', 'unknown', 'unknown'])
    result = return_metrics(tmp_path, data)
    assert (result['white_resume'], result['frames'], result['lost']) == (1087, 726, 22)
    with pytest.raises(ValueError):
        return_metrics(tmp_path, dict(data, stride=3))
