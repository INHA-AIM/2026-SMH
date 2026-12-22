"""The mission judge uses only odometry, never planner states or elapsed lap time."""
import csv
import json
import math

import pytest

from tools.route_check import RouteCheck
from tools.roundabout_clearance import base_dimensions, margins, measure


def line(judge, x, y, yaw=math.pi/2):
    t, a, b = judge.trace[-1][:3]
    n = max(1, math.ceil(math.hypot(x-a, y-b)/.05))
    for i in range(1, n+1):
        judge.observe(t+i*.1, a+(x-a)*i/n, b+(y-b)*i/n, yaw)


def enter(direct=True):
    judge = RouteCheck('in', 'in_roundabout_entry' if direct else 'start', roundabout=True)
    if direct:
        judge.observe(0., -1.97, -2.15, math.pi/2)
    else:
        judge.observe(0., 2.6, -3.92, math.pi)
        line(judge, -1.96, -3.1)
    line(judge, -1.975, 0.)
    return judge


def ring(judge, degrees):
    for degree in degrees:
        a = math.radians(degree)
        line(judge, -.515-1.46*math.cos(a), 1.46*math.sin(a), math.pi/2-a)


def leave(judge):
    for degree in range(2, 91, 2):
        a = math.radians(degree)
        line(judge, -.515+.965*math.sin(a), 2.425-.965*math.cos(a), a)
    line(judge, .45, 3.1)


@pytest.mark.parametrize('direct', (False, True))
def test_lap_and_exit(direct):
    judge = enter(direct)
    ring(judge, range(1, 451))
    assert not judge.done
    leave(judge)
    result = judge.report()
    assert result['route_ok'] and result['exit_gates'] == 3
    assert list(result['events']) == ['join', 'lap', 'leave', 'finish']
    assert len(result['crossings']) == (3 if direct else 5)


def test_first_exit_is_too_early_even_after_long_wait():
    judge = enter()
    ring(judge, range(1, 91))
    judge.observe(500, -.515, 1.46, 0.)
    leave(judge)
    assert judge.error == 'early_exit' and not judge.report()['route_ok']


def test_clockwise_lap_required_and_exit_mandatory():
    judge = enter()
    ring(judge, range(1, 361))
    assert not judge.report()['route_ok']
    ring(judge, range(359, 345, -1))
    assert judge.error == 'backwards'
    judge = enter()
    ring(judge, range(1, 181))
    line(judge, .1, 0, -math.pi/2)
    assert judge.error == 'outside_ring'


def test_roundabout_must_start_before_join():
    with pytest.raises(ValueError):
        RouteCheck('in', 'in_roundabout_exit', roundabout=True)
    with pytest.raises(ValueError):
        RouteCheck('out', 'start', roundabout=True)
    judge = RouteCheck('in', 'in_roundabout_entry', roundabout=True)
    judge.observe(0, 0, 0, 0)
    assert judge.error == 'unexpected_start'


@pytest.mark.parametrize('lateral,heading', [(float('nan'), 2), (-20, 0), (1, 90)])
def test_invalid_offsets(lateral, heading):
    with pytest.raises(ValueError):
        RouteCheck('in', 'start', roundabout=True, lateral_cm=lateral, heading_deg=heading)


def test_offset_is_relative_to_forward_and_checked_on_first_sample():
    judge = RouteCheck('in', 'in_roundabout_entry', roundabout=True,
                       lateral_cm=5, heading_deg=-5)
    assert judge.origin == pytest.approx((-2.02, -2.15, math.radians(85)))
    assert 'spawn_pose:=custom' in judge.launch_args()
    judge.observe(0., -1.97, -2.15, math.pi/2)
    assert judge.error == 'unexpected_start'
    judge = RouteCheck('in', 'start', roundabout=True, lateral_cm=5, heading_deg=-5)
    assert judge.origin == pytest.approx((2.6, -3.97, -math.pi-math.radians(5)))
    judge.observe(0., 2.6, -3.97, math.radians(175))
    assert not judge.error


def test_exit_corridor_has_to_be_followed_between_gates():
    judge = enter()
    ring(judge, range(1, 451))
    for degree in range(2, 91, 2):
        a = math.radians(degree)
        line(judge, -.515+.965*math.sin(a), 2.425-.965*math.cos(a), a)
    line(judge, .45, 2.55)
    assert judge.report()['exit_gates'] == 2
    line(judge, .65, 2.85)
    assert judge.error == 'outside_exit'


def test_spawn_uses_first_odometry_even_if_the_camera_starts_late():
    judge = RouteCheck('in', 'in_roundabout_entry', roundabout=True)
    judge.check_start(*judge.origin)
    judge.observe(0., -1.97, -2.10, math.pi/2)
    assert not judge.error
    assert judge.report()['start_pose'] == judge.origin
    judge = RouteCheck('in', 'in_roundabout_entry', roundabout=True)
    judge.check_start(*judge.origin)
    judge.observe(0., -1.97, -1.95, math.pi/2)
    assert judge.error == 'moved_before_start'


def test_wrong_side_approach_and_unfinished_exit_are_failures():
    judge = RouteCheck('in', 'in_roundabout_entry', roundabout=True)
    judge.observe(0., *judge.origin)
    line(judge, -1.75, -1.8)
    assert judge.error == 'missed_entry'
    judge = enter()
    ring(judge, range(1, 451))
    assert judge.report()['reason'] == 'timeout'
    assert 'lap' in judge.report()['events'] and not judge.report()['route_ok']


def test_limo_box_uses_the_closest_edge_and_farthest_corner():
    size = base_dimensions()
    assert size == (.19, .31)
    gap = margins(-1.975, 0., math.pi/2, *size)
    assert gap == pytest.approx((.020, 1.635 - math.hypot(1.615, .095)))
    assert margins(-.515, 1.46, 0., *size) == pytest.approx(gap)
    # A reference point just 3 cm outside the centreline still passes
    # the position check but the outer edge of the box is over the line.
    assert margins(-.515, 1.49, 0., *size)[1] < 0.
    assert margins(-.515, 1.43, 0., *size)[0] < 0.


def test_clearance_requires_and_replays_the_first_lap(tmp_path):
    judge = enter()
    summary = tmp_path/'summary.json'
    summary.write_text(json.dumps(judge.report()))
    with pytest.raises(ValueError, match='first lap'):
        measure(tmp_path)
    ring(judge, range(1, 451))
    leave(judge)
    summary.write_text(json.dumps(judge.report()))
    with (tmp_path/'trajectory.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['sim_s', 'x_m', 'y_m', 'yaw_rad', 'steering', 'throttle'])
        writer.writerows(judge.trace)
    result = measure(tmp_path)
    assert result['outside_samples'] == 0
    assert result['min_inner_m'] == pytest.approx(.020)
    assert result['min_outer_m'] == pytest.approx(.017208, abs=.00001)
    changed = judge.report()
    changed['events']['lap'] += 1.
    summary.write_text(json.dumps(changed))
    with pytest.raises(ValueError, match='recorded events'):
        measure(tmp_path)


def course_start():
    from tools.course_check import CourseCheck
    judge = CourseCheck('in', 'start')
    judge.observe(0., *judge.origin)
    assert not judge.done
    for x, y in judge.approach.points[1:]:
        _, a, b = judge.trace[-1][:3]
        line(judge, x, y, math.atan2(y-b, x-a))
    line(judge, -1.975, 0.)
    ring(judge, range(1, 451))
    leave(judge)
    assert not judge.done and judge.phase == 'merge'
    return judge


def test_course_grid_is_armed_only_after_return_and_rear_axle():
    judge = course_start()
    assert 'exit' in judge.report()['events'] and 'finish' not in judge.report()['events']
    for x, y in judge.road.points[1:]:
        if y < -3.9 and x < 2.6:
            break
        _, a, b = judge.trace[-1][:3]
        line(judge, x, y, math.atan2(y-b, x-a))
    line(judge, 2.51, -3.929, math.pi)
    assert not judge.done
    line(judge, 2.47, -3.929, math.pi)
    result = judge.report()
    assert result['route_ok'] and result['quality_ok']
    assert len(result['zones']) == 5
    assert result['events']['finish'] > result['events']['exit']
    assert result['mission_stops'] is False


def test_course_shortcuts_and_wrong_direction():
    from tools.course_check import CourseCheck
    for mode, spawn in [('out', 'start'), ('in', 'inout_fork')]:
        with pytest.raises(ValueError):
            CourseCheck(mode, spawn)
    judge = CourseCheck('in', 'start')
    judge.observe(0., *judge.origin)
    line(judge, 2., -3.6, math.pi)
    assert judge.error == 'outside_split'
    judge = course_start()
    line(judge, .45, 3., -math.pi/2)
    assert judge.error == 'wrong_direction'
    judge = course_start()
    line(judge, 1., 3.1, 0.)
    assert judge.error == 'outside_merge'


def test_course_still_checks_the_line_between_the_two_split_gates():
    from tools.course_check import CourseCheck
    judge = CourseCheck('in', 'start')
    judge.observe(0., *judge.origin)
    for x, y in judge.approach.points[1:-1]:
        _, a, b = judge.trace[-1][:3]
        line(judge, x, y, math.atan2(y-b, x-a))
    line(judge, -1.975, -2.80)
    assert len(judge.crossings) == 1
    line(judge, -1.70, -2.50)
    assert judge.error == 'outside_split'
