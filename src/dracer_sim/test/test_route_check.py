"""World coordinates are confined to the offline Gazebo observer."""
import csv
import json
import math

import cv2
import pytest

from tools.route_check import RouteCheck


def advance(judge, x, y, yaw=math.pi / 2):
    """Sample a line densely enough that no segment looks like a teleport."""
    start = judge.trace[-1][1:3]
    count = math.ceil(math.dist(start, (x, y)) / .08)
    for i in range(1, count + 1):
        alpha = i / count
        judge.observe(judge.trace[-1][0] + .1,
                      start[0] + (x - start[0]) * alpha,
                      start[1] + (y - start[1]) * alpha, yaw)


def initial(route='in', spawn='inout_fork'):
    judge = RouteCheck(route, spawn)
    judge.observe(0., 2.6 if spawn == 'start' else -.3, -3.92, math.pi)
    return judge


@pytest.mark.parametrize('route,x', [('in', -1.96), ('out', -2.86)])
@pytest.mark.parametrize('spawn', ['start', 'inout_fork'])
def test_cross_both_gates(route, x, spawn, tmp_path):
    judge = initial(route, spawn)
    advance(judge, x, -3.1)
    advance(judge, x, -2.6)
    assert not judge.done and not judge.report()['route_ok']
    advance(judge, x, -2.11)
    assert judge.report()['route_ok']
    judge.save(tmp_path, judge.report())
    assert cv2.imread(str(tmp_path/'trajectory.png')).size
    with (tmp_path/'trajectory.csv').open() as f:
        assert len(list(csv.DictReader(f))) == len(judge.trace)
    assert len(json.loads((tmp_path/'summary.json').read_text())['crossings']) == 2


@pytest.mark.parametrize('x,yaw,reason', [
    (-2.82, 1.57, 'wrong_branch'), (-2.27, 1.57, 'outside_gate'),
    (-1.94, -1.57, 'wrong_direction'),
])
def test_reject_bad_crossing(x, yaw, reason):
    judge = initial()
    advance(judge, x, -3.)
    advance(judge, x, -2.7, yaw)
    assert judge.done and judge.report()['reason'] == reason
    advance(judge, -1.97, -2.)
    assert not judge.report()['route_ok']


def test_reject_reversing_or_skipping_motion():
    judge = initial()
    advance(judge, -1.94, -3.)
    advance(judge, -1.94, -2.7)
    advance(judge, -1.94, -3.)
    assert judge.error == 'backwards'
    judge = initial()
    judge.observe(1, -1.97, -2.1, 1.57)
    assert judge.error == 'discontinuous_odom'
    judge = initial()
    judge.observe(1, math.nan, -3.9, 1.57)
    assert judge.error == 'invalid_odom'


def test_distance_alone_does_not_pass():
    judge = initial()
    advance(judge, -4, -3.92)
    assert judge.report()['reason'] == 'timeout'
    assert not judge.report()['route_ok']
    with pytest.raises(ValueError):
        RouteCheck('in', 'in_roundabout_entry')
    judge = RouteCheck('in', 'start')
    judge.observe(0., -1.97, -2.15, 1.57)
    assert judge.error == 'unexpected_start'


@pytest.mark.parametrize('stop_ok,exit_code,launch_error,reason', [
    (False, 0, False, 'server_stop_failed'),
    (True, 0, True, 'launch_error'),
    (True, -6, False, 'launch_error'),
    (True, 0, False, 'passed'),
])
def test_shutdown_is_part_of_acceptance(stop_ok, exit_code, launch_error, reason):
    from tools.sim_probe import complete_report
    judge = initial()
    advance(judge, -1.96, -3.)
    advance(judge, -1.96, -2.)
    report = complete_report(dict(motion_ok=True, server_stop_ok=stop_ok), judge, exit_code, launch_error)
    assert report['route_ok'] and report['reason'] == reason
    assert report['passed'] == (reason == 'passed')


def test_stop_does_not_publish_to_an_exited_launch(monkeypatch):
    from tools.sim_probe import stop_server
    from unittest.mock import Mock
    launch = Mock()
    launch.poll.return_value = 0
    publish = Mock()
    monkeypatch.setattr('subprocess.run', publish)
    assert not stop_server(launch)
    publish.assert_not_called()


def test_stop_requires_launch_to_exit(monkeypatch):
    import subprocess
    from unittest.mock import Mock
    from tools.sim_probe import stop_server
    launch = Mock()
    launch.poll.return_value = None
    launch.wait.side_effect = subprocess.TimeoutExpired('ros2 launch', 15)
    publish = Mock()
    monkeypatch.setattr('subprocess.run', publish)
    assert not stop_server(launch)
    assert publish.call_args.args[0] == [
        'gz', 'topic', '-p', '/gazebo/server/control', '-m', 'stop: true']
    launch.wait.assert_called_once()


def test_stop_timeout_is_a_failure_even_after_a_successful_route(monkeypatch):
    import subprocess
    from unittest.mock import Mock
    from tools.sim_probe import stop_server
    launch = Mock()
    launch.poll.return_value = None
    publish = Mock(side_effect=subprocess.TimeoutExpired('gz topic', 15))
    monkeypatch.setattr('subprocess.run', publish)
    assert not stop_server(launch)
    assert publish.call_args.kwargs['timeout'] == 15
    launch.wait.assert_not_called()
