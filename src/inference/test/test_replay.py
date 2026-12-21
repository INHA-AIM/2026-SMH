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
