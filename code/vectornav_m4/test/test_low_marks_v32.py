"""v3.2 low marks (low_mode full, report M5 section 4.5): the wall check, the 0.50 m limit, where a mark goes,
when a mark is sent, kept marks on the grid, the mission (reverse, forget once), the low node on fake ROS,
and whole runs in the fake world. Everything here is offline, with fakes: no robot, no ROS."""
import csv
import math
import os
import re
import subprocess
import sys
import types

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, 'tools'))

import fake_ros  # noqa: E402
fake_ros.install()

import fake_passage  # noqa: E402
import sim_nav  # noqa: E402
from test_scripts_v3 import env, ready as ready_script  # noqa: E402,F401  the made-up robot of the v3 tests
import sim_passage  # noqa: E402
from fake_world import World  # noqa: E402
from vectornav_m4 import follower, follower_node, gridmap, low, low_node, mission, ros_io  # noqa: E402
from vectornav_m4.hybrid_astar import PlanResult  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402

from nav_msgs.msg import OccupancyGrid  # noqa: E402
from sensor_msgs.msg import Range  # noqa: E402
from std_msgs.msg import Bool, Float32, Float32MultiArray, String  # noqa: E402

P = Params()
PF = Params(low_mode='full')
LINE_S = 0.09                   # one round of the Arduino
CLEAR = '800,900,1000'
BASE = (1.0, 1.0, 0.0)          # base_footprint on the map: the centre sensor face is at (1.199, 1.0)
NEW_SETTINGS = {'low_mark_max_m': 0.50, 'low_wall_match_m': 0.05, 'low_beam_deg': 15.0, 'low_mark_width_m': 0.15,
                'low_backup_clear_m': 0.60, 'low_backup_max_m': 0.60, 'low_retry_max': 3, 'low_wall_hold_s': 2.0,
                'low_forget_after_s': 10.0}


def walls(cells, w=60, h=60, ox=0.0, oy=0.0, value=100, p=PF):
    """A saved map of 0.05 m cells that is free but for these cells."""
    data = np.zeros((h, w), dtype=np.int16)
    for ix, iy in cells:
        data[iy, ix] = value
    return low.WallMap(w, h, 0.05, ox, oy, data.ravel().tolist(), p)


# 1. is it a mapped wall? (report 4.5 point 1)
# one wall cell (20, 20): its centre is 0.525 m straight ahead of a sensor face at (0.5, 1.025)

def test_wall_match_band_is_0_05_m_on_both_sides():
    wm = walls([(20, 20)])
    for r in (0.525, 0.525 - 0.049, 0.525 + 0.049):
        assert low.wall_match(wm, 0.5, 1.025, 0.0, r, PF), r
    for r in (0.525 - 0.051, 0.525 + 0.051, 0.30, 0.80):
        assert not low.wall_match(wm, 0.5, 1.025, 0.0, r, PF), r
    # the band is the setting
    wide = Params(low_mode='full', low_wall_match_m=0.10)
    assert low.wall_match(wm, 0.5, 1.025, 0.0, 0.525 + 0.09, wide)


def test_wall_match_only_inside_the_beam():
    # 0.05 m to the side at 0.525 m: inside the 15 deg cone (0.069 m to each side there)
    r1 = math.hypot(0.525, 0.05)
    assert low.wall_match(walls([(20, 21)]), 0.5, 1.025, 0.0, r1, PF)
    # 0.10 m to the side: outside, at its own range and at every other one
    wm = walls([(20, 22)])
    for r in np.arange(0.30, 0.80, 0.01):
        assert not low.wall_match(wm, 0.5, 1.025, 0.0, float(r), PF), r
    # a wider beam setting takes it in
    assert low.wall_match(wm, 0.5, 1.025, 0.0, math.hypot(0.525, 0.10), Params(low_mode='full', low_beam_deg=40.0))
    # a wall behind the sensor never counts
    assert not low.wall_match(walls([(5, 20)]), 0.5, 1.025, 0.0, 0.225, PF)


def test_wall_match_takes_a_cell_that_only_reaches_into_the_beam():
    # at 0.225 m the cone is 0.030 m to each side: a cell centre 0.05 m off still has its edge in the beam
    assert low.wall_match(walls([(14, 21)]), 0.5, 1.025, 0.0, math.hypot(0.225, 0.05), PF)
    assert not low.wall_match(walls([(14, 22)]), 0.5, 1.025, 0.0, math.hypot(0.225, 0.10), PF)


def test_wall_match_takes_a_cell_whose_corner_only_touches_the_beam():
    """Review finding: a 0.05 m cell reaches 0.035 m from its centre at the corner. A wall cell that touches the
    cone with a corner gives the echo, so it must count, whichever way the robot is turned."""
    yaw = math.radians(45.0)
    c, s = math.cos(yaw), math.sin(yaw)
    half = math.tan(math.radians(PF.low_beam_deg) / 2.0)
    found = 0
    for k in range(400):
        # sensor faces on a line, each looking at 45 deg at the wall cell (20, 20), centre (1.025, 1.025)
        sx, sy = 0.60 + 0.001 * k, 0.75
        dx, dy = 1.025 - sx, 1.025 - sy
        along, side = c * dx + s * dy, -s * dx + c * dy
        corner = abs(side) - 0.025 * math.sqrt(2.0)            # the corner that points at the beam axis
        r = math.hypot(dx, dy)
        if along * half + 0.026 < abs(side) and corner < along * half - 0.003:
            # the centre is more than half a cell outside the cone, the corner is inside it
            found += 1
            assert low.wall_match(walls([(20, 20)]), sx, sy, yaw, r, PF), (k, along, side)
        if corner > (along + 0.036) * half + 0.003:
            assert not low.wall_match(walls([(20, 20)]), sx, sy, yaw, r, PF), (k, along, side)      # no part of it
    assert found > 5


def test_wall_match_with_a_turned_sensor_and_a_map_origin():
    wm = walls([(20, 20)])
    assert low.wall_match(wm, 1.025, 0.5, math.pi / 2, 0.525, PF)
    assert not low.wall_match(wm, 1.025, 0.5, 0.0, 0.525, PF)           # looking along x the wall is to the side
    moved = walls([(20, 20)], ox=-2.0, oy=-1.0)                         # the same cell is now at (-0.975, 0.025)
    assert low.wall_match(moved, -1.5, 0.025, 0.0, 0.525, PF)
    assert not low.wall_match(moved, 0.5, 1.025, 0.0, 0.525, PF)


def test_wall_match_unknown_cells_and_places_off_the_map_are_no_wall():
    assert not low.wall_match(walls([(20, 20)], value=-1), 0.5, 1.025, 0.0, 0.525, PF)      # grey cell
    assert not low.wall_match(walls([(20, 20)], value=P.occupied_thresh - 1), 0.5, 1.025, 0.0, 0.525, PF)
    assert not low.wall_match(walls([(20, 20)]), -9.0, -9.0, 0.0, 0.3, PF)
    assert not low.wall_match(walls([]), 0.5, 1.025, 0.0, 0.525, PF)


# 2. a new obstacle is a reading under 0.50 m that no wall explains

def marker(cells=(), p=PF):
    m = low.Marker(p)
    m.set_map(walls(cells, p=p))
    return m


def test_new_obstacle_only_under_low_mark_max_m():
    judge = marker().judge(BASE)
    assert judge('centre', 0.20) == 'new' and judge('centre', 0.499) == 'new'
    assert judge('centre', 0.50) == '' and judge('centre', 0.80) == ''
    assert marker(p=Params(low_mode='full', low_mark_max_m=0.30)).judge(BASE)('centre', 0.35) == ''


def test_a_mapped_wall_is_not_a_new_obstacle_and_each_sensor_has_its_own_beam():
    # wall cell (29, 20): 0.277 m ahead of the centre face
    judge = marker([(29, 20)]).judge(BASE)
    assert judge('centre', 0.28) == 'wall'
    assert judge('centre', 0.20) == 'new'           # 8 cm in front of that wall: something else
    # wall cell (29, 21) is in the left sensor's beam only
    judge = marker([(29, 21)]).judge(BASE)
    assert (judge('left', 0.28), judge('centre', 0.28), judge('right', 0.28)) == ('wall', 'new', 'new')
    # a wall far away is still a wall, there is no 0.50 m limit for that
    assert marker([(39, 20)]).judge(BASE)('centre', 0.78) == 'wall'


def test_nothing_is_judged_without_full_mode_a_map_and_a_pose():
    assert marker().judge(None) is low.no_wall                      # no pose, or an old one
    assert low.Marker(PF).judge(BASE) is low.no_wall                # no saved map yet
    for mode in ('off', 'stop', False, 'ful'):
        m = low.Marker(Params(low_mode=mode))
        m.set_map(walls([]))
        assert not m.on and m.judge(BASE) is low.no_wall, mode
    assert marker().judge(BASE) is not low.no_wall


# 3. where the mark goes (report 4.5 point 2)

def test_sensor_faces_on_the_map():
    assert low.sensor_xy(BASE, PF) == pytest.approx([(1.199, 1.05), (1.199, 1.0), (1.199, 0.95)])
    turned = low.sensor_xy((1.0, 1.0, math.pi / 2), PF)
    assert [pytest.approx(q) for q in ((0.95, 1.199), (1.0, 1.199), (1.05, 1.199))] == turned


@pytest.mark.parametrize('i,y', [(0, 1.06), (1, 1.01), (2, 0.96)])
def test_mark_is_three_cells_0_15_m_wide_across_the_beam_axis(i, y):
    sx, sy = low.sensor_xy((1.0, 1.01, 0.0), PF)[i]
    pts = low.mark_points(sx, sy, 0.0, 0.30, PF)
    assert pts == pytest.approx([(1.499, y + 0.075), (1.499, y), (1.499, y - 0.075)])
    gm = grid()
    assert gm.add_marks(pts, 0.0, keep=True)
    cells = sorted(gm.kept)
    assert len(cells) == 3 and {c[0] for c in cells} == {29}            # three cells in one line across the beam
    assert cells[-1][1] - cells[0][1] in (3, 4)                         # 0.15 m on a 0.05 m grid


@pytest.mark.parametrize('yaw_deg', [90.0, 30.0, -135.0])
def test_mark_of_a_turned_robot(yaw_deg):
    yaw = math.radians(yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    for sx, sy in low.sensor_xy((2.0, 1.5, yaw), PF):
        left, mid, right = low.mark_points(sx, sy, yaw, 0.40, PF)
        assert mid == pytest.approx((sx + 0.40 * c, sy + 0.40 * s))                 # at the range, on the axis
        assert math.hypot(left[0] - right[0], left[1] - right[1]) == pytest.approx(0.15)
        assert (left[0] - right[0]) * c + (left[1] - right[1]) * s == pytest.approx(0.0, abs=1e-9)    # across it
        assert -s * (left[0] - mid[0]) + c * (left[1] - mid[1]) == pytest.approx(0.075)     # left is left
    if yaw_deg == 90.0:
        sx, sy = low.sensor_xy((1.0, 1.0, yaw), PF)[1]
        assert low.mark_points(sx, sy, yaw, 0.30, PF) == pytest.approx([(0.925, 1.499), (1.0, 1.499), (1.075, 1.499)])


def test_mark_width_is_the_setting():
    left, _, right = low.mark_points(1.0, 1.0, 0.0, 0.3, Params(low_mode='full', low_mark_width_m=0.30))
    assert left[1] - right[1] == pytest.approx(0.30)


# 4. when a mark is sent: the filter and the marker, fed line by line

def feed(m, f, lines, t=0.0, state='DRIVING', base=BASE):
    """Lines through the stop filter and the marker, one every 90 ms. Returns ([(t, batch)], the time after)."""
    out = []
    for text in lines:
        t = round(t + LINE_S, 3)
        f.update(t, low.parse_line(text), state, m.judge(base))
        batch = m.step(t, f, state, base)
        if batch:
            out.append((t, batch))
    return out, t


def ready(m, p=PF, state='DRIVING', base=BASE):
    f = low.LowFilter(p)
    sent, t = feed(m, f, [CLEAR] * 15, state=state, base=base)
    assert sent == [] and not f.stop
    return f, t


def test_new_obstacle_is_marked_at_the_stop_after_two_readings_in_a_row():
    m = marker()
    f, t = ready(m)
    sent, t = feed(m, f, ['1000,200,1000'], t)
    assert sent == [] and not f.stop and f.cls == ['clear', 'new', 'clear']      # one reading: no stop, no mark
    sent, t = feed(m, f, ['1000,200,1000'], t)
    assert f.stop and len(sent) == 1
    (i, r, kind, pts, first), = sent[0][1]
    assert (i, r, kind, first) == (1, 0.2, 'new', True)
    assert pts == pytest.approx([(1.399, 1.075), (1.399, 1.0), (1.399, 0.925)])


def test_a_lost_echo_between_two_readings_does_not_break_the_row():
    m = marker()
    f, t = ready(m)
    sent, t = feed(m, f, ['1000,200,1000', '1000,0,1000', '1000,200,1000'], t)
    assert f.stop and len(sent) == 1 and sent[0][1][0][2] == 'new'


def test_one_false_echo_of_another_sensor_is_not_marked_two_in_a_row_are():
    m = marker()
    f, t = ready(m)
    sent, t = feed(m, f, ['1000,200,1000'] * 2, t)              # the centre holds the stop and is marked
    assert [b[0] for b in sent[0][1]] == [1]
    # 12 lines later the marks go out again: one echo of the right sensor on that very line is left out
    sent, t = feed(m, f, ['1000,200,1000'] * 11 + ['1000,200,300'], t)
    assert len(sent) == 1 and [b[0] for b in sent[0][1]] == [1]
    # two in a row are a new obstacle
    sent, t = feed(m, f, ['1000,200,1000'] * 10 + ['1000,200,300'] * 2, t)
    assert len(sent) == 1 and [(b[0], b[1], b[2]) for b in sent[0][1]] == [(1, 0.2, 'new'), (2, 0.3, 'new')]


def test_no_mark_without_a_stop():
    """A reading under 0.50 m that does not stop the robot (0.25 m or more) is logged as new, but not marked."""
    m = marker()
    f, t = ready(m)
    sent, t = feed(m, f, ['1000,400,1000'] * 40, t)
    assert f.cls[1] == 'new' and not f.stop and sent == []


def test_marks_are_sent_again_every_second_while_the_stop_holds():
    m = marker()
    f, t = ready(m)
    sent, t = feed(m, f, ['1000,200,1000'] * 40, t)             # 3.6 s
    times = [s[0] for s in sent]
    assert len(times) == 4
    assert all(low.RESEND_S - 1e-6 <= b - a <= low.RESEND_S + LINE_S for a, b in zip(times, times[1:]))
    assert [s[1][0][4] for s in sent] == [True, False, False, False]        # "first" only once per stop
    # after the stop let go, the next stop is a first mark again
    sent, t = feed(m, f, [CLEAR] * 15, t)
    assert sent == [] and not f.stop
    sent, t = feed(m, f, ['1000,200,1000'] * 2, t + 5.0)
    assert len(sent) == 1 and sent[0][1][0][4] is True


@pytest.mark.parametrize('state', ['', 'WAIT', 'PLANNING', 'REPLANNING', 'BACKING_UP', 'NO_PATH_RETRY', 'NO_PATH',
                                   'ARRIVED', 'APPROACH', 'HOLD', 'FIND_DOT', 'PASSAGE', 'FINISHED'])
def test_marks_only_while_the_planner_drives_a_path(state):
    m = marker()
    f, t = ready(m, state=state)
    sent, t = feed(m, f, ['1000,150,1000'] * 40, t, state=state)
    assert f.stop and sent == []                    # Phase 2 and every other state: the stop only
    m = marker()
    f, t = ready(m)
    assert feed(m, f, ['1000,150,1000'] * 40, t)[0]                 # the same lines while DRIVING give marks


@pytest.mark.parametrize('mode', ['off', 'stop', False])
def test_modes_off_and_stop_never_mark(mode):
    p = Params(low_mode=mode)
    m = marker(p=p)
    f, t = ready(m, p)
    sent, t = feed(m, f, ['1000,200,1000'] * 40, t)
    assert f.stop and sent == [] and f.cls == ['clear', 'near', 'clear']        # the v3.1 classes


def test_no_mark_without_the_map_or_the_pose_but_the_stop_is_the_same():
    stops = []
    for m, base in ((marker(), BASE), (low.Marker(PF), BASE), (marker(), None)):
        f = low.LowFilter(PF)
        trace = []
        sent, t = feed(m, f, [CLEAR] * 15, base=base)
        for k in range(30):
            more, t = feed(m, f, ['1000,200,1000'], t, base=base)
            sent += more
            trace.append((t, f.stop, f.why))
        stops.append(trace)
        assert bool(sent) == (m.wm is not None and base is not None)
        assert f.stop
    assert stops[0] == stops[1] == stops[2]


def test_a_stop_on_a_mapped_wall_is_marked_after_low_wall_hold_s():
    # wall cell (27, 20): 0.178 m ahead of the centre face, so a reading of 0.20 m matches it
    m = marker([(27, 20)])
    f, t = ready(m)
    sent, t0 = feed(m, f, ['1000,200,1000'] * 2, t)
    assert f.stop and f.cls[1] == 'wall' and sent == []         # a wall: the stop, but no mark yet
    sent, t = feed(m, f, ['1000,200,1000'] * 40, t0)
    held = sent[0][0] - t0
    assert 2.0 - 1e-6 <= held <= 2.0 + LINE_S
    (i, r, kind, pts, first), = sent[0][1]
    assert (i, kind, first) == (1, 'wall', True) and pts[1] == pytest.approx((1.399, 1.0))
    # the time is the setting
    m = marker([(27, 20)], Params(low_mode='full', low_wall_hold_s=1.0))
    f, t = ready(m, m.p)
    sent, t0 = feed(m, f, ['1000,200,1000'] * 2, t)
    sent, t = feed(m, f, ['1000,200,1000'] * 40, t0)
    assert 1.0 - 1e-6 <= sent[0][0] - t0 <= 1.0 + LINE_S


def test_the_wall_time_only_runs_while_driving_and_only_under_the_stop_distance():
    m = marker([(27, 20)])
    f, t = ready(m, state='')
    sent, t0 = feed(m, f, ['1000,200,1000'] * 34, t, state='')      # 3 s of stop with no path being driven
    assert f.stop and sent == []
    sent, t = feed(m, f, ['1000,200,1000'] * 40, t0, state='DRIVING')
    assert 2.0 <= sent[0][0] - t0 <= 2.0 + 2 * LINE_S           # counted from the first line while driving
    # a wall at 0.30 m does not stop the robot and is never marked
    m = marker([(29, 20)])
    f, t = ready(m)
    sent, t = feed(m, f, ['1000,300,1000'] * 60, t)
    assert f.cls[1] == 'wall' and not f.stop and sent == []


def test_an_error_in_the_wall_check_never_reaches_the_stop():
    def broken(name, r):
        raise RuntimeError('map gone')
    f = low.LowFilter(PF)
    for k in range(15):
        f.update(round(LINE_S * (k + 1), 3), low.parse_line(CLEAR), 'DRIVING', broken)
    assert not f.stop and f.judge_error.startswith('RuntimeError')
    for k in range(15, 17):
        f.update(round(LINE_S * (k + 1), 3), (1000, 200, 1000), 'DRIVING', broken)
    assert f.stop and f.why == 'close centre 0.20 m' and f.cls[1] == 'near'


# 5. kept marks on the grid (report 4.5 point 3)

def grid(p=PF, w=80, h=60):
    return gridmap.GridMap(w, h, 0.05, 0.0, 0.0, [0] * (w * h), p)


LOW_PTS = [(2.01, 1.085), (2.01, 1.01), (2.01, 0.935)]


def test_low_marks_never_fade_and_lidar_marks_do():
    gm = grid()
    assert gm.add_marks([(1.01, 1.01)], 0.0)
    assert gm.add_marks(LOW_PTS, 0.0, keep=True)
    assert len(gm.kept) == 3 and len(gm.marks) == 4
    assert gm.expire_marks(P.mark_keep_s + 1.0, P.mark_keep_s) == 1
    assert gm.cell(1.01, 1.01) not in gm.marks and gm.dist_at(1.01, 1.01) > 0.3
    assert set(gm.marks) == gm.kept and gm.dist_at(2.01, 1.01) == 0.0
    assert gm.expire_marks(1e6, P.mark_keep_s) == 0 and len(gm.marks) == 3        # the whole run
    assert gm.dist_at(2.01, 1.01 + 0.075 + 0.10) < P.inflate_m                    # grown like a wall


def test_forget_kept_drops_the_low_marks_and_leaves_the_lidar_marks():
    gm = grid()
    gm.add_marks([(1.01, 1.01)], 0.0)
    gm.add_marks(LOW_PTS, 0.0, keep=True)
    assert gm.forget_kept() == 3
    assert gm.kept == set() and list(gm.marks) == [gm.cell(1.01, 1.01)] and gm.dist_at(2.01, 1.01) > 0.3
    assert gm.forget_kept() == 0
    gm.add_marks(LOW_PTS, 1.0, keep=True)
    gm.clear_marks()
    assert gm.kept == set() and gm.marks == {}


def test_marks_without_keep_are_the_v31_marks():
    gm = grid()
    gm.add_marks(LOW_PTS, 0.0)
    assert gm.kept == set() and gm.expire_marks(61.0, 60.0) == 3 and gm.marks == {}
    assert not gm.add_marks([(math.nan, 1.0), (math.inf, 1.0)], 0.0) and gm.marks == {}     # a broken point is skipped


# 6. the source on /vn/obstacles

def test_the_source_travels_in_the_layout_label_and_old_messages_read_as_before():
    msg = ros_io.marks_msg(LOW_PTS, ros_io.MARK_LOW)
    assert ros_io.mark_source(msg) == 'low' == ros_io.MARK_LOW
    assert ros_io.points_to_array(msg) == pytest.approx(LOW_PTS)
    assert (msg.layout.dim[0].size, msg.layout.dim[0].stride) == (3, 2)
    plain = ros_io.marks_msg(LOW_PTS)
    assert plain.layout.dim == [] and ros_io.mark_source(plain) == ''
    old = Float32MultiArray(data=[1.0, 2.0])                    # what the LiDAR watch has always sent
    assert ros_io.mark_source(old) == '' and ros_io.points_to_array(old) == [(1.0, 2.0)]
    assert ros_io.mark_source(types.SimpleNamespace(data=[1.0, 2.0])) == ''
    forget = ros_io.marks_msg([], ros_io.MARK_FORGET_LOW)
    assert forget.data == [] and ros_io.mark_source(forget) == 'forget_low'


# 7. the mission: reverse after a low mark, plan again, forget once (report 4.5 points 4 to 6)

class Plans:
    """A planner that finds a path or not, as the test says."""

    def __init__(self):
        self.ok, self.calls = (lambda: True), 0

    def plan(self, start, goal):
        self.calls += 1
        if self.ok():
            return PlanResult(True, 'ok', [(0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)], 0.01, 1, 1.0)
        return PlanResult(False, 'no_path', [], 0.01, 1, 0.0)


POSE = (0.5, 0.5, 0.0)


def driving(mode='full', **settings):
    p = Params(low_mode=mode, **settings)
    gm = grid(p)
    ms = mission.Mission(gm, p, planner=Plans(), log=lambda *a: ms.logged.append(a), say=lambda s: ms.said.append(s))
    ms.logged, ms.said = [], []
    ms.set_goal((1.0, 0.0, 0.0), 0.0)
    assert ms.tick(POSE, 0.1) and ms.state == mission.DRIVING
    return ms, gm


def low_mark(ms, gm, now, pts=LOW_PTS):
    ms.low_marked(gm.add_marks(pts, now, keep=True))


CLOSE = (0.23, 0.23, 0.23)


def test_low_request_backs_up_until_the_low_sensors_read_0_60_m():
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.BACKING_UP and ms.low_backing
    ms.tick(POSE, 1.1, low=CLOSE)
    ms.tick(POSE, 2.0, low=(0.59, 0.59, 0.59))
    assert ms.state == mission.BACKING_UP
    ms.tick(POSE, 2.1, low=(0.70, 0.60, 0.59))                  # centre clear, the right one not yet
    assert ms.state == mission.BACKING_UP
    ms.tick(POSE, 2.2, low=(0.70, 0.60, 0.60))
    assert ms.state == mission.REPLANNING and 'read 0.60 m or more' in ms.why
    assert ms.backed_up is False                                # the one reverse of the LiDAR cases is still there
    assert ms.tick(POSE, 2.3, low=(0.70, 0.60, 0.60)) and ms.state == mission.DRIVING and ms.path_id == 2
    ms.replan_request('lidar', 3.0, 0.30, rear_ok=True)
    assert ms.state == mission.BACKING_UP and not ms.low_backing


def test_low_reverse_does_not_wait_for_a_quiet_side_sensor():
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    ms.tick(POSE, 1.1, low=CLOSE)
    assert ms.state == mission.BACKING_UP
    ms.tick(POSE, 1.2, low=(None, 0.70, 0.70))
    assert ms.state == mission.REPLANNING and 'read 0.60 m or more' in ms.why


@pytest.mark.parametrize('ranges', [(math.inf, math.inf, math.inf), (0.9, math.inf, None), (math.inf, 0.9, 0.9)])
def test_low_reverse_ends_on_no_echo_only_when_it_has_lasted_low_stale_s(ranges):
    """Review finding: one lost echo ended the reverse after 1 to 2 cm. No echo now counts as "0.60 m or more"
    only after low_stale_s (0.5 s), as in the stop filter. A real reading of 0.60 m or more still ends it at once."""
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    ms.tick(POSE, 1.1, low=CLOSE)
    for t in (1.2, 1.3, 1.4, 1.5, 1.6):
        ms.tick(POSE, t, low=ranges)
        assert ms.state == mission.BACKING_UP, t            # 0.4 s of no echo: not yet
    ms.tick(POSE, 1.2 + P.low_stale_s, low=ranges)
    assert ms.state == mission.REPLANNING and 'read 0.60 m or more' in ms.why


@pytest.mark.parametrize('lost', [(0.23, math.inf, 0.23), (math.inf, math.inf, math.inf), (math.inf, 0.9, 0.9)])
def test_one_lost_echo_does_not_end_the_low_reverse(lost):
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    ms.tick(POSE, 1.1, low=CLOSE)
    t = 1.1
    for k in range(8):                  # a lost line now and then between close readings, for 2.4 s
        for ranges in (lost, (0.30, 0.30, 0.30), (0.31, 0.31, 0.31)):
            t = round(t + 0.1, 3)
            ms.tick(POSE, t, low=ranges)
            assert ms.state == mission.BACKING_UP, (t, ranges)
    ms.tick(POSE, t + 0.1, low=(0.60, 0.60, 0.60))
    assert ms.state == mission.REPLANNING


def test_low_reverse_clear_distance_is_the_setting():
    ms, gm = driving(low_backup_clear_m=0.40)
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    ms.tick(POSE, 1.1, low=(0.39, 0.39, 0.39))
    assert ms.state == mission.BACKING_UP
    ms.tick(POSE, 1.2, low=(0.40, 0.40, 0.40))
    assert ms.state == mission.REPLANNING


@pytest.mark.parametrize('rear_ok,ranges,why', [
    (False, CLOSE, 'behind is not clear'),
    (True, (0.3, None, 0.3), 'centre low sensor is quiet or faulty'),
    (True, None, 'centre low sensor is quiet or faulty')])
def test_low_reverse_hard_ends(rear_ok, ranges, why):
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    ms.tick(POSE, 1.1, low=CLOSE)
    assert ms.state == mission.BACKING_UP
    ms.tick(POSE, 1.2, rear_ok=rear_ok, low=ranges)
    assert ms.state == mission.REPLANNING and why in ms.why and ms.backed_up is False


def test_low_reverse_time_limit_and_distance_limit():
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    ms.tick(POSE, 1.1, low=CLOSE)                               # the reverse starts
    limit = 3.0 * P.low_backup_max_m / P.speed_mps
    assert limit == pytest.approx(12.0)
    ms.tick(POSE, 1.1 + limit - 0.1, low=CLOSE)
    assert ms.state == mission.BACKING_UP
    ms.tick(POSE, 1.1 + limit + 0.1, low=CLOSE)
    assert ms.state == mission.REPLANNING and 'time limit' in ms.why
    # the follower's word after low_backup_max_m ends it too
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    ms.follower_status('backed_up', 5.0)
    assert ms.state == mission.REPLANNING and ms.backed_up is False


@pytest.mark.parametrize('rear_ok,ranges,why', [
    (False, CLOSE, 'behind is not clear'),
    (True, (0.23, None, 0.23), 'centre low sensor is quiet or faulty'),
    (True, None, 'centre low sensor is quiet or faulty')])
def test_no_reverse_when_behind_is_not_clear_or_the_centre_sensor_is_lost(rear_ok, ranges, why):
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=rear_ok, low=ranges)
    assert ms.state == mission.REPLANNING and not ms.low_backing and why in ms.why
    assert mission.BACKING_UP not in [a[3] for a in ms.logged if a[0] == 'state']


def test_only_a_request_with_a_new_mark_counts():
    ms, gm = driving()
    ms.replan_request('low', 0.5, 0.51, rear_ok=True, low=CLOSE)        # no mark on the grid: nothing
    assert ms.state == mission.DRIVING and ms.replans == 0 and ms.said == []
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.BACKING_UP and ms.replans == 1
    ms.tick(POSE, 1.1, low=CLOSE)
    ms.tick(POSE, 2.0, low=(0.7, 0.7, 0.7))
    assert ms.tick(POSE, 2.1) and ms.state == mission.DRIVING
    # the same mark again (the low node repeats itself while its stop holds): no second reverse
    low_mark(ms, gm, 3.0)
    for k in range(5):
        ms.replan_request('low', 3.0 + k, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.DRIVING and ms.replans == 1
    assert len([s for s in ms.said if 'already on the grid' in s]) == 1
    assert len([a for a in ms.logged if a[0] == 'low_wait']) == 1
    # a mark with a new cell counts again
    low_mark(ms, gm, 9.0, [(3.01, 1.01)])
    ms.replan_request('low', 9.0, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.BACKING_UP and ms.replans == 2


def low_reverse(ms, gm, t, k, ranges_after=(0.7, 0.7, 0.7)):
    """One more low mark with a new cell (cell row k) at time t, the request, and the reverse it starts (if any)
    ended by ranges_after. Returns the time after."""
    low_mark(ms, gm, t, [(3.01, 0.26 + 0.05 * k)])
    ms.replan_request('low', t, 0.51, rear_ok=True, low=CLOSE)
    if ms.state == mission.BACKING_UP:
        ms.tick(POSE, t + 0.1, low=CLOSE)
        ms.tick(POSE, t + 0.2, low=ranges_after)
    return t + 0.3


def test_at_most_low_retry_max_reverses_after_low_marks_per_goal():
    """Review finding (blocker): there was no limit on the number of low reverses."""
    ms, gm = driving()
    t = 1.0
    for k in range(P.low_retry_max):
        t = low_reverse(ms, gm, t, k)
        assert ms.state == mission.REPLANNING and 'read 0.60 m or more' in ms.why
        assert ms.tick(POSE, t) and ms.state == mission.DRIVING
    assert ms.low_tries == P.low_retry_max == 3
    backs = len([a for a in ms.logged if a[0] == 'state' and a[3] == mission.BACKING_UP])
    low_reverse(ms, gm, t, 7)                                   # a fourth new mark: no reverse any more
    assert ms.state == mission.REPLANNING and 'no reverse: already 3 reverses after low marks' in ms.why
    assert len([a for a in ms.logged if a[0] == 'state' and a[3] == mission.BACKING_UP]) == backs == 3
    # a new goal starts the count again
    ms.set_goal((1.0, 0.0, 0.0), t + 5.0)
    assert ms.tick(POSE, t + 5.1) and ms.low_tries == 0
    low_reverse(ms, gm, t + 6.0, 8, ranges_after=CLOSE)
    assert ms.state == mission.BACKING_UP
    # the number is the setting, and 0 means never
    ms, gm = driving(low_retry_max=0)
    low_reverse(ms, gm, 1.0, 0)
    assert ms.state == mission.REPLANNING and 'no reverse' in ms.why


def reverse_to_the_limit(how):
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.BACKING_UP
    if how == 'time':
        ms.tick(POSE, 1.1, low=CLOSE)
        ms.tick(POSE, 1.1 + 12.1, low=CLOSE)
    else:
        t, x = 1.0, POSE[0]
        while x > POSE[0] - (0.60 if how == 'distance' else 0.25) + 1e-9:       # the robot rolls back, still reading close
            t, x = round(t + 0.1, 3), x - 0.015
            ms.tick((x, POSE[1], 0.0), t, low=CLOSE)
            assert ms.state == mission.BACKING_UP
        ms.follower_status('backed_up', t + 0.05)
    return ms, gm


@pytest.mark.parametrize('how', ['distance', 'time'])
def test_a_low_reverse_that_runs_to_its_limit_is_the_last_one_for_this_goal(how):
    """Review finding (blocker): a reading that moves with the robot (a floor echo, a cable in front of a can, a
    stuck sensor) made the robot reverse 0.60 m again and again. 0.60 m further back a real obstacle reads far."""
    ms, gm = reverse_to_the_limit(how)
    assert ms.state == mission.REPLANNING and ms.low_stuck
    assert len([s for s in ms.said if 'still read close after backing up' in s and 'Check the low sensors' in s]) == 1
    assert [a for a in ms.logged if a[0] == 'low_stuck']
    assert ms.tick(POSE, 20.0, low=CLOSE) and ms.state == mission.DRIVING
    # the same reading is marked again from the new place (a new cell): no second reverse
    low_mark(ms, gm, 20.1, [(3.01, 1.01)])
    ms.replan_request('low', 20.1, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.REPLANNING and 'no reverse: the low sensors still read close' in ms.why
    assert len([a for a in ms.logged if a[0] == 'state' and a[3] == mission.BACKING_UP]) == 1
    # a new goal may try once more
    ms.set_goal((1.0, 0.0, 0.0), 30.0)
    assert not ms.low_stuck


def test_a_low_reverse_that_ended_early_is_not_called_stuck():
    """The follower's backed_up after only backup_m (its limit message was lost) says nothing about the sensors,
    and neither does a reverse that the sensors ended."""
    ms, gm = reverse_to_the_limit('short')
    assert ms.state == mission.REPLANNING and not ms.low_stuck
    ms, gm = driving()
    low_reverse(ms, gm, 1.0, 0)
    assert ms.state == mission.REPLANNING and not ms.low_stuck and ms.said == []


def test_a_low_stop_that_no_reverse_answers_ends_the_run_after_no_path_wait_s():
    """Review finding: a low stop at a mark that is already on the grid (a mapped wall in a turn, for example)
    made the robot wait in DRIVING for ever. It now waits no_path_wait_s and then says so and stops."""
    ms, gm = driving()
    low_reverse(ms, gm, 1.0, 0)
    assert ms.tick(POSE, 2.0, low_stop=True) and ms.state == mission.DRIVING
    t0 = 3.0
    low_mark(ms, gm, t0, [(3.01, 0.26)])                        # the same mark again: nothing new on the grid
    t = t0
    while t < t0 + P.no_path_wait_s - 0.05:
        ms.replan_request('low', t, 0.51, rear_ok=True, low=CLOSE)
        ms.tick(POSE, t, low_stop=True, low=CLOSE)
        assert ms.state == mission.DRIVING, t
        t = round(t + 0.1, 3)
    assert len([s for s in ms.said if 'already on the grid' in s]) == 1
    ms.tick(POSE, t0 + P.no_path_wait_s, low_stop=True, low=CLOSE)
    assert ms.state == mission.NO_PATH and 'low stop held 10 s' in ms.why
    assert len([s for s in ms.said if s.startswith('STOPPED: the low sensors held a stop for 10 s')]) == 1
    assert [a for a in ms.logged if a[0] == 'low_hold']
    assert len([a for a in ms.logged if a[0] == 'state' and a[3] == mission.BACKING_UP]) == 1


def test_the_wait_at_a_known_mark_starts_again_when_the_stop_lets_go_and_follows_the_setting():
    ms, gm = driving(no_path_wait_s=4.0)
    low_reverse(ms, gm, 1.0, 0)
    assert ms.tick(POSE, 2.0, low_stop=True)
    low_mark(ms, gm, 3.0, [(3.01, 0.26)])
    ms.replan_request('low', 3.0, 0.51, rear_ok=True, low=CLOSE)
    ms.tick(POSE, 6.0, low_stop=True)
    assert ms.state == mission.DRIVING and ms.low_wait_t0 == 3.0
    ms.tick(POSE, 6.5, low_stop=False)                          # the stop let go: the robot drives on
    assert ms.low_wait_t0 is None
    ms.replan_request('low', 8.0, 0.51, rear_ok=True, low=CLOSE)    # met again later: the time starts again
    ms.tick(POSE, 11.9, low_stop=True)
    assert ms.state == mission.DRIVING
    ms.tick(POSE, 12.0, low_stop=True)
    assert ms.state == mission.NO_PATH and 'low stop held 4 s' in ms.why
    # a new mark that gets no reverse (behind not clear) counts as waiting too: plan in place, then the same end
    ms, gm = driving(no_path_wait_s=4.0)
    low_mark(ms, gm, 1.0)
    ms.replan_request('low', 1.0, 0.51, rear_ok=False, low=CLOSE)
    assert ms.state == mission.REPLANNING and ms.low_wait_t0 == 1.0
    assert ms.tick(POSE, 1.1, low_stop=True) and ms.state == mission.DRIVING
    ms.tick(POSE, 4.9, low_stop=True)
    assert ms.state == mission.DRIVING
    ms.tick(POSE, 5.0, low_stop=True)
    assert ms.state == mission.NO_PATH
    # modes off and stop never use this rule
    for mode in ('off', 'stop'):
        ms, gm = driving(mode)
        ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
        assert ms.low_wait_t0 is None


@pytest.mark.parametrize('state', mission.PHASE2_STATES)
def test_no_low_replan_in_phase_2(state):
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.state = state
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == state and ms.replans == 0 and not ms.low_backing


def no_path_run(ms, t0, t1, step=0.1):
    """Tick from t0 to t1. Returns [(t, state, forgets)] at every tick."""
    out, t = [], t0
    while t < t1 - 1e-9:
        t = round(t + step, 3)
        ms.tick(POSE, t, low=(0.7, 0.7, 0.7))
        out.append((t, ms.state, ms.low_forgets))
    return out


def test_no_path_for_10_s_forgets_the_low_marks_once_and_plans_again_at_once():
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.planner.ok = lambda: not gm.kept                         # the low mark closes the only way
    ms.replan_request('lidar', 1.0)
    trace = no_path_run(ms, 1.0, 14.0)
    assert trace[0][1] == mission.NO_PATH_RETRY
    t_fail = trace[0][0]
    t_forget = next(t for t, s, n in trace if n == 1)
    assert P.low_forget_after_s - 1e-6 <= t_forget - t_fail <= P.low_forget_after_s + P.no_path_retry_s + 0.11
    before = [row for row in trace if row[0] < t_forget]
    assert all(s == mission.NO_PATH_RETRY and n == 0 for _, s, n in before)
    assert len(before) > 90                                     # the retries every 2 s did not drop the low marks
    # the same tick planned again and found the way
    assert next(s for t, s, n in trace if t == t_forget) == mission.DRIVING
    assert gm.kept == set() and gm.marks == {}
    assert [a for a in ms.logged if a[0] == 'low_forget'][0][2] == 3
    assert any('forgotten once (3 cells)' in s for s in ms.said)


def test_a_real_obstacle_is_marked_again_and_the_marks_are_not_forgotten_twice_for_one_goal():
    ms, gm = driving()
    low_mark(ms, gm, 1.0)
    ms.planner.ok = lambda: not gm.kept
    ms.replan_request('lidar', 1.0)
    trace = no_path_run(ms, 1.0, 14.0)
    assert ms.state == mission.DRIVING and ms.low_forgets == 1
    t = trace[-1][0]
    low_mark(ms, gm, t)                                          # met again: marked again
    ms.replan_request('low', t, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.BACKING_UP
    trace = no_path_run(ms, t, t + 40.0)
    assert ms.low_forgets == 1 and len(gm.kept) == 3            # kept this time
    states = [s for _, s, _ in trace]
    assert mission.NO_PATH_RETRY in states and states[-1] == mission.NO_PATH
    # a new goal may forget once more
    ms.set_goal((1.0, 0.0, 0.0), t + 50.0)
    no_path_run(ms, t + 50.0, t + 64.0)
    assert ms.low_forgets == 2 and gm.kept == set() and ms.state == mission.DRIVING


def test_forget_time_is_the_setting_and_nothing_is_forgotten_without_low_marks():
    ms, gm = driving(low_forget_after_s=4.0)
    low_mark(ms, gm, 1.0)
    ms.planner.ok = lambda: not gm.kept
    ms.replan_request('lidar', 1.0)
    trace = no_path_run(ms, 1.0, 8.0)
    t_forget = next(t for t, s, n in trace if n == 1)
    assert 4.0 - 1e-6 <= t_forget - trace[0][0] <= 4.0 + P.no_path_retry_s + 0.11
    # no low marks: the v3.1 no path rule alone
    ms, gm = driving()
    ms.planner.ok = lambda: False
    ms.replan_request('lidar', 1.0)
    no_path_run(ms, 1.0, 30.0)
    assert ms.low_forgets == 0 and not [a for a in ms.logged if a[0] == 'low_forget']


@pytest.mark.parametrize('wait_s,rear_ok', [(6.0, False), (8.0, False), (8.0, True)])
def test_the_low_marks_are_forgotten_before_the_no_path_rule_of_v31_can_end_the_try(wait_s, rear_ok):
    """Review finding: the robot keeps its own settings file. With no_path_wait_s under low_forget_after_s there,
    the v3.1 rule fired first: NO_PATH (or a reverse for room) with the low marks still on the grid."""
    ms, gm = driving(no_path_wait_s=wait_s)
    assert ms.p.low_forget_after_s == 10.0
    low_mark(ms, gm, 1.0)
    ms.planner.ok = lambda: not gm.kept
    ms.replan_request('lidar', 1.0)
    out, t = [], 1.0
    while t < 20.0:
        t = round(t + 0.1, 3)
        ms.tick(POSE, t, rear_ok=rear_ok, low=(0.7, 0.7, 0.7))
        out.append((t, ms.state, ms.low_forgets))
    t_fail = out[0][0]
    t_forget = next(t for t, s, n in out if n == 1)
    assert wait_s - 1e-6 <= t_forget - t_fail <= wait_s + P.no_path_retry_s + 0.11
    states = [s for _, s, _ in out]
    assert mission.NO_PATH not in states and mission.BACKING_UP not in states
    assert states[-1] == mission.DRIVING and gm.kept == set()


@pytest.mark.parametrize('mode', ['off', 'stop'])
def test_modes_off_and_stop_keep_the_v31_mission(mode):
    ms, gm = driving(mode)
    assert not ms.low_full
    gm.add_marks(LOW_PTS, 1.0, keep=True)                       # even if kept marks were there
    ms.low_marked(True)
    ms.replan_request('low', 1.0, 0.51, rear_ok=True, low=CLOSE)
    assert ms.state == mission.REPLANNING and not ms.low_backing        # a word like any other, as in v3.1
    ms.planner.ok = lambda: False
    no_path_run(ms, 1.0, 40.0)
    assert ms.low_forgets == 0 and len(gm.kept) == 3 and ms.state == mission.NO_PATH


# 8. the follower: how far a reverse may go

def test_backup_step_goes_to_backup_m_or_to_the_limit_it_is_given():
    pp = follower.PurePursuit(P)
    assert pp.backup_step((0.0, 0.0, 0.0))[2] == follower.DRIVING
    assert pp.backup_step((-0.24, 0.0, 0.0))[0] < 0.0
    assert pp.backup_step((-0.25, 0.0, 0.0)) == (0.0, 0.0, follower.BACKED_UP)       # backup_m, as in v3.1
    pp.reset_backup()
    pp.backup_step((0.0, 0.0, 0.0), 0.60)
    v, wz, status = pp.backup_step((-0.30, 0.0, 0.0), 0.60)
    assert v < 0.0 and status == follower.DRIVING                                    # on past backup_m
    assert (v, wz) == pp.backup_step((-0.10, 0.0, 0.0), 0.60)[:2]                    # the same straight reverse
    assert pp.backup_step((-0.60, 0.0, 0.0), 0.60) == (0.0, 0.0, follower.BACKED_UP)


def test_follower_node_takes_the_limit_only_fresh_and_never_above_the_settings(tmp_path):
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path)}
    node = follower_node.FollowerNode()
    assert node.backup_limit(0.0) == P.backup_m
    fake_ros.Clock.t = 1.0
    fake_ros.Bus.publish('/vn/backup_limit', Float32(data=0.6))
    assert node.backup_limit(1.0) == pytest.approx(0.6)
    assert node.backup_limit(1.0 + P.follow_timeout_s + 0.01) == P.backup_m         # old: back to backup_m
    assert node.backup_limit(0.9) == P.backup_m                                     # stamped ahead of the clock
    # a real Float32 gives 0.60 back as 0.6000000238: cut to the setting, not refused
    for big in (float(np.float32(0.6)), 0.61, 5.0):
        fake_ros.Bus.publish('/vn/backup_limit', Float32(data=big))
        assert node.backup_limit(1.0) == P.low_backup_max_m, big
    for bad in (0.0, -1.0, math.nan, math.inf):
        fake_ros.Bus.publish('/vn/backup_limit', Float32(data=bad))
        assert node.backup_limit(1.0) == P.backup_m, bad


# 9. the low node on fake ROS

class Lines:
    """A made-up Arduino for the node: one line every 90 ms. Stands in for low_node.LowPort."""

    def __init__(self, texts):
        self.lines = [(round(LINE_S * (k + 1), 3), s.encode()) for k, s in enumerate(texts)]
        self.end = self.lines[-1][0]
        self.fd = None

    def poll(self, now):
        out = []
        while self.lines and self.lines[0][0] <= now + 1e-9:
            out.append(self.lines.pop(0)[1])
        return out, False

    def close(self):
        pass


def occupancy(cells=(), w=60, h=60):
    g = OccupancyGrid()
    g.info.width, g.info.height, g.info.resolution = w, h, 0.05
    data = [0] * (w * h)
    for ix, iy in cells:
        data[iy * w + ix] = 100
    g.data = data
    return g


HEARD = ('/vn/obstacles', '/vn/replan', '/vn/low_stop', '/vn/low_status')


def make_node(tmp_path, monkeypatch, texts, mode='full', cells=(), base=BASE, send_map=True, **overrides):
    monkeypatch.setattr(low_node, 'pick_port', lambda want, *a: (None, 'no port in the tests'))
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path), 'low_mode': mode, **overrides}
    node = low_node.LowSensorNode()
    node.port = Lines(texts)
    node.heard = []
    for topic in HEARD:
        fake_ros.Bus.subs.setdefault(topic, []).append(
            lambda m, topic=topic: node.heard.append((fake_ros.Clock.t, topic, m)))
    if base is not None:
        fake_ros.Tf.frames = {'base_footprint': base}
    if send_map:
        fake_ros.Bus.publish('/map', occupancy(cells))
    return node


def spin(node, seconds=None, state='DRIVING'):
    """Run the node. The planner's state comes every 0.2 s (None = the planner is quiet)."""
    end = fake_ros.Clock.t + (node.port.end + 0.1 if seconds is None else seconds)
    while fake_ros.Clock.t < end - 1e-9:
        fake_ros.Clock.t = round(fake_ros.Clock.t + 0.01, 3)
        if state is not None and round(fake_ros.Clock.t * 100) % 20 == 0:
            fake_ros.Bus.publish('/vn/state', String(data=state))
        node.run_timers()


def heard(node, topic):
    return [(round(t, 2), m) for t, top, m in node.heard if top == topic]


def log_rows(node):
    node.on_stop()
    return list(csv.reader(open(node.log.path)))


LOG_HEAD = 't,left_mm,centre_mm,right_mm,left_class,centre_class,right_class,stop,near,why,mark_x,mark_y,state'
BOX_LINES = [CLEAR] * 15 + ['1000,200,1000'] * 30


def test_node_marks_a_new_obstacle_and_asks_for_a_new_route(tmp_path, monkeypatch):
    node = make_node(tmp_path, monkeypatch, BOX_LINES)
    assert '/vn/obstacles' in node.pub_topics and '/vn/replan' in node.pub_topics
    spin(node)
    marks = heard(node, '/vn/obstacles')
    assert len(marks) == 3                                      # the first one and one more each second
    for t, m in marks:
        assert ros_io.mark_source(m) == 'low'
        assert ros_io.points_to_array(m) == pytest.approx([(1.399, 1.075), (1.399, 1.0), (1.399, 0.925)], abs=1e-4)
    # the request gives the distance from the rear axle: 0.20 + 0.199 + 0.085
    assert [m.data for _, m in heard(node, '/vn/replan')] == ['low 0.484'] * 3
    # in order and at the same moment: the stop flag, the mark, then the request
    k = next(i for i, x in enumerate(node.heard) if x[1] == '/vn/obstacles')
    t, topic, m = node.heard[k - 1]
    assert topic == '/vn/low_stop' and m.data is True and t == node.heard[k][0]
    assert node.heard[k + 1][1] == '/vn/replan' and node.heard[k + 1][0] == t
    said = [ln[1] for ln in node.logger.lines]
    assert len([s for s in said if s.startswith('LOW MARK: centre 0.20 m, new obstacle, marked at (1.40, 1.00)')]) == 1
    rows = log_rows(node)
    assert ','.join(rows[0]) == LOG_HEAD and all(len(r) == 13 for r in rows)
    assert ['1000', '200', '1000', 'clear', 'new', 'clear'] in [r[1:7] for r in rows]
    mark_rows = [r for r in rows[1:] if r[10]]
    assert len(mark_rows) == 1
    r = mark_rows[0]
    assert r[1:7] == [''] * 6 and r[7] == '1' and r[9] == 'mark centre 0.20 m new'
    assert (float(r[10]), float(r[11]), r[12]) == (1.399, 1.0, 'DRIVING')
    assert all(r[10:12] == ['', ''] for r in rows[1:] if r[1])          # reading rows never carry a mark


def test_node_log_shows_no_echo_mapped_wall_and_new_obstacle(tmp_path, monkeypatch):
    # wall cell (27, 21) explains 0.20 m of the left sensor, nothing explains 0.40 m of the right one
    node = make_node(tmp_path, monkeypatch, [CLEAR] * 15 + ['200,0,400'] * 3 + ['1000,550,1500'] * 2,
                     cells=[(27, 21)])
    spin(node)
    rows = log_rows(node)
    classes = [r[1:7] for r in rows[1:]]
    assert ['200', '0', '400', 'wall', 'no_echo', 'new'] in classes
    assert ['1000', '550', '1500', 'clear', 'near', 'clear'] in classes         # over 0.50 m: the v3.1 classes


def stop_flags(node):
    return [(t, m.data) for t, m in heard(node, '/vn/low_stop')]


def tick_flags(node):
    """/vn/low_stop as the 20 Hz tick sent it: without the one more "true" that goes out just before each mark."""
    seq = [(round(t, 2), topic, m) for t, topic, m in node.heard if topic in ('/vn/low_stop', '/vn/obstacles')]
    return [(t, m.data) for k, (t, topic, m) in enumerate(seq)
            if topic == '/vn/low_stop' and not (k + 1 < len(seq) and seq[k + 1][1] == '/vn/obstacles')]


WALL_MATCH = low.wall_match


def test_node_stop_is_the_same_whatever_the_marks_do(tmp_path, monkeypatch):
    """Modes off and stop, full with the map and the pose, full without the map, without the pose, with an old
    pose, with a wall check that breaks: the same lines give the same /vn/low_stop and the same status."""
    lines = BOX_LINES + [CLEAR] * 15
    out = {}
    for name, kw in (('stop', {'mode': 'stop'}), ('off', {'mode': 'off'}), ('full', {}),
                     ('no_map', {'send_map': False}), ('no_pose', {'base': None}), ('old_pose', {}),
                     ('broken', {})):
        node = make_node(tmp_path / name, monkeypatch, lines, **kw)
        if name == 'old_pose':
            fake_ros.Tf.stamp = 0.0                         # TF stood still at the start
        if name == 'broken':
            monkeypatch.setattr(low, 'wall_match', lambda *a: 1 / 0)
        spin(node)
        monkeypatch.setattr(low, 'wall_match', WALL_MATCH)
        marks = heard(node, '/vn/obstacles')
        out[name] = (tick_flags(node), [m.data for _, m in heard(node, '/vn/low_status')])
        stops = [s for _, s in out[name][0]]
        assert stops.count(True) > 20 and stops[-1] is False, name
        assert len(stop_flags(node)) == len(out[name][0]) + len(marks), name
        said = [ln[1] for ln in node.logger.lines]
        if name == 'full':
            assert len(marks) == 3
        else:
            assert marks == [] and heard(node, '/vn/replan') == [], name
        if name == 'no_map':
            assert len([s for s in said if s.startswith('LOW STOP WITHOUT A MARK: no saved map yet')]) == 1
        if name == 'no_pose':
            assert len([s for s in said if 'WITHOUT A MARK: the place on the map is not known yet' in s]) == 1
        if name == 'old_pose':
            assert any(re.search(r'WITHOUT A MARK: the place on the map is 1\.\d s old', s) for s in said)
        if name == 'broken':
            assert len([s for s in said if s.startswith('LOW MARKS: the wall check failed (ZeroDivisionError')]) == 1
        node.on_stop()
    for name in out:
        assert out[name] == out['stop'], name


@pytest.mark.parametrize('mode', ['off', 'stop'])
def test_node_in_modes_off_and_stop_has_no_way_to_send_a_mark(tmp_path, monkeypatch, mode):
    node = make_node(tmp_path, monkeypatch, BOX_LINES, mode=mode)
    assert '/vn/obstacles' not in node.pub_topics and '/vn/replan' not in node.pub_topics
    assert node.tf is None and not hasattr(node, 'obs_pub') and not hasattr(node, 'replan_pub')
    assert node.on_map not in fake_ros.Bus.subs.get('/map', [])         # it does not even read the map
    spin(node)
    assert heard(node, '/vn/obstacles') == [] and heard(node, '/vn/replan') == []
    assert any(s for _, s in stop_flags(node)[25:])                     # the stop is there
    rows = log_rows(node)
    assert ','.join(rows[0]) == LOG_HEAD
    assert ['1000', '200', '1000', 'clear', 'near', 'clear'] in [r[1:7] for r in rows]     # the v3.1 log
    assert not [r for r in rows[1:] if r[10] or 'new' in r[4:7] or 'wall' in r[4:7]]


@pytest.mark.parametrize('state', ['DRIVING', 'APPROACH', 'HOLD', 'FIND_DOT', 'PASSAGE', 'FINISHED', 'WAIT',
                                   'BACKING_UP', 'REPLANNING', 'NO_PATH_RETRY', None])
def test_node_marks_only_while_driving_never_in_phase_2(tmp_path, monkeypatch, state):
    node = make_node(tmp_path, monkeypatch, [CLEAR] * 15 + ['1000,150,1000'] * 30)
    spin(node, state=state)
    assert stop_flags(node)[-1][1] is True                              # 0.15 m stops in every state
    marks, asks = heard(node, '/vn/obstacles'), heard(node, '/vn/replan')
    if state == 'DRIVING':
        assert len(marks) == 3 and len(asks) == 3
    else:
        assert marks == [] and asks == []
        assert not [r for r in log_rows(node)[1:] if r[10]]


def test_node_marks_a_stop_on_a_mapped_wall_after_2_s(tmp_path, monkeypatch):
    node = make_node(tmp_path, monkeypatch, [CLEAR] * 15 + ['1000,200,1000'] * 40, cells=[(27, 20)])
    spin(node)
    t_stop = next(t for t, s in stop_flags(node)[25:] if s)
    marks = heard(node, '/vn/obstacles')
    assert marks and 2.0 - 0.06 <= marks[0][0] - t_stop <= 2.0 + LINE_S
    assert ros_io.mark_source(marks[0][1]) == 'low'
    said = [ln[1] for ln in node.logger.lines]
    assert any(s.startswith('LOW MARK: centre 0.20 m, a stop of 2.0 s on a mapped wall') for s in said)
    rows = log_rows(node)
    assert ['1000', '200', '1000', 'clear', 'wall', 'clear'] in [r[1:7] for r in rows]
    assert [r[9] for r in rows[1:] if r[10]] == ['mark centre 0.20 m wall']


def test_node_with_a_map_it_cannot_read_still_stops(tmp_path, monkeypatch):
    node = make_node(tmp_path, monkeypatch, BOX_LINES, send_map=False)
    bad = occupancy()
    bad.data = [0] * 7                                          # not width x height
    fake_ros.Bus.publish('/map', bad)
    assert node.marker.wm is None
    assert any(ln[0] == 'error' and ln[1].startswith('LOW MARKS OFF') for ln in node.logger.lines)
    spin(node)
    assert stop_flags(node)[-1][1] is True and heard(node, '/vn/obstacles') == []
    node.on_stop()


def test_node_takes_a_map_that_differs_from_the_one_it_has(tmp_path, monkeypatch):
    """The low sensor tab outlives the map tab. Its first map here has no wall where the centre sensor reads
    0.20 m, the map that comes later has one: the reading must be judged against the later map."""
    node = make_node(tmp_path, monkeypatch, [CLEAR] * 15 + ['1000,200,1000'] * 40)
    first = node.marker.wm
    assert first is not None
    fake_ros.Bus.publish('/map', occupancy())                       # map_server latches the same map: nothing
    assert node.marker.wm is first
    fake_ros.Bus.publish('/map', occupancy([(27, 20)]))             # the lab was mapped again
    second = node.marker.wm
    assert second is not first
    said = [ln for ln in node.logger.lines if 'MAP' in ln[1].upper() and 'LOW MODE' not in ln[1]]
    assert [ln[1][:28] for ln in said] == ['saved map 60 x 60 cells at 0', 'NEW MAP 60 x 60 cells at 0.0']
    assert said[1][0] == 'warn' and 'the wall check of the low readings now uses this map' in said[1][1]
    bad = occupancy()
    bad.data = [0] * 7                                              # a map it cannot read: the one in use stays
    fake_ros.Bus.publish('/map', bad)
    fake_ros.Bus.publish('/map', occupancy([(27, 20)]))
    assert node.marker.wm is second
    assert len([ln for ln in node.logger.lines if ln[0] == 'error' and 'a new map could not be read' in ln[1]]) == 1
    assert len([ln for ln in node.logger.lines if ln[1].startswith('NEW MAP')]) == 1
    spin(node)
    rows = log_rows(node)
    classes = [r[1:7] for r in rows[1:]]
    assert ['1000', '200', '1000', 'clear', 'wall', 'clear'] in classes
    assert ['1000', '200', '1000', 'clear', 'new', 'clear'] not in classes
    assert [r[9] for r in rows[1:] if r[10]] == ['mark centre 0.20 m wall']         # the 2 s rule, not a new obstacle


@pytest.mark.parametrize('what', ['origin', 'cell size', 'size'])
def test_node_takes_a_map_with_another_origin_cell_size_or_size(tmp_path, monkeypatch, what):
    node = make_node(tmp_path, monkeypatch, [CLEAR])
    first = node.marker.wm
    g = occupancy(w=80 if what == 'size' else 60)
    if what == 'origin':
        g.info.origin.position.x = -1.0
    if what == 'cell size':
        g.info.resolution = 0.10
    fake_ros.Bus.publish('/map', g)
    assert node.marker.wm is not first
    assert len([ln for ln in node.logger.lines if ln[1].startswith('NEW MAP')]) == 1
    node.on_stop()


@pytest.mark.parametrize('mode', ['off', 'stop', 'full'])
def test_node_says_its_mode_with_every_status(tmp_path, monkeypatch, mode):
    """v3.2: the planner compares this with its own low_mode before it takes a goal."""
    node = make_node(tmp_path, monkeypatch, BOX_LINES, mode=mode)
    said = []
    fake_ros.Bus.subs.setdefault('/vn/low_mode', []).append(lambda m: said.append(m.data))
    spin(node)
    assert '/vn/low_mode' in node.pub_topics
    assert said and set(said) == {mode} and len(said) == len(heard(node, '/vn/low_status'))
    assert len(said) >= int(node.port.end / 0.5)                    # at least every 0.5 s
    node.on_stop()


def test_node_marks_need_a_fresh_word_from_the_planner(tmp_path, monkeypatch):
    """One DRIVING at the start and then a quiet planner: when the box comes 1.35 s later that word is older
    than state_timeout_s, so the stop is there but no mark and no request."""
    node = make_node(tmp_path, monkeypatch, BOX_LINES)
    fake_ros.Bus.publish('/vn/state', String(data='DRIVING'))
    spin(node, state=None)
    assert P.state_timeout_s < 15 * LINE_S
    assert stop_flags(node)[-1][1] is True
    assert heard(node, '/vn/obstacles') == [] and heard(node, '/vn/replan') == []
    rows = log_rows(node)
    assert not [r for r in rows[1:] if r[10]]
    assert {r[12] for r in rows[1:] if r[2] == '200'} == {''}       # the log shows that no state was trusted


# 10. the planner and the LiDAR watch keep the same marks

def cells_of(gm, pts):
    return {gm.cell(x, y) for x, y in pts}


FREE_LOW = [(4.01, 5.085), (4.01, 5.01), (4.01, 4.935)]        # open floor of the lab
FREE_LIDAR = [(4.51, 5.01)]


def parked(tmp_path, mode):
    """The world after a short run to a goal: the planner only looks after its marks once it has a goal.
    The box stays 1 m ahead: the low sensors need something within 2 m for their self test."""
    w = low_world(tmp_path, [BOX], BOX_START, (2.0, 3.5), mode=mode)
    drive(w, 60.0)
    assert w.state() == 'ARRIVED' and w.planner.gm.marks == {}
    return w


def test_low_marks_stay_past_mark_keep_s_in_both_copies_while_a_lidar_mark_fades(tmp_path):
    w = parked(tmp_path, 'full')
    t0 = w.t
    fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg(FREE_LOW, 'low'))
    fake_ros.Bus.publish('/vn/obstacles', Float32MultiArray(data=[4.51, 5.01]))     # as the LiDAR watch sends it
    for gm in (w.planner.gm, w.watch.gm):
        assert gm.kept == cells_of(gm, FREE_LOW) and len(gm.marks) == 4
    w.run(P.mark_keep_s + 2.0)
    assert w.t - t0 > 60.0
    for gm in (w.planner.gm, w.watch.gm):
        assert set(gm.marks) == gm.kept == cells_of(gm, FREE_LOW)       # the LiDAR mark is gone, the low ones stay
        assert gm.dist_at(4.01, 5.01) == 0.0 and gm.dist_at(4.51, 5.01) > 0.3
    # the planner's word that it forgot them reaches the LiDAR watch's copy
    fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg([], 'forget_low'))
    assert w.watch.gm.kept == set() and w.watch.gm.marks == {}
    assert len(w.planner.gm.kept) == 3                                  # its own word changes nothing in the planner
    w.close()


@pytest.mark.parametrize('mode', ['off', 'stop'])
def test_in_modes_off_and_stop_a_mark_without_a_label_fades_as_in_v31_and_a_low_mark_is_not_taken(tmp_path, mode):
    """A low sensor tab that was left running in mode full must change nothing on a TAB 3 in off or stop:
    its marks and its requests are dropped, and that is said once."""
    w = parked(tmp_path, mode)
    assert '/vn/backup_limit' not in w.planner.pub_topics and '/vn/obstacles' not in w.planner.pub_topics
    fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg(FREE_LOW, 'low'))
    fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg(FREE_LOW, 'low'))
    fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg([], 'forget_low'))
    for gm in (w.planner.gm, w.watch.gm):
        assert gm.kept == set() and gm.marks == {}
    said = [s for s in w.lines(w.planner) if s.startswith('DROPPED a low mark')]
    assert len(said) == 1 and 'TAB 3 is on low_mode %s' % mode in said[0] and 'vn_low_start.sh' in said[0]
    fake_ros.Bus.publish('/vn/obstacles', Float32MultiArray(data=[4.51, 5.01]))     # as the LiDAR watch sends it
    for gm in (w.planner.gm, w.watch.gm):
        assert gm.kept == set() and len(gm.marks) == 1
    w.run(P.mark_keep_s + 2.0)
    assert w.planner.gm.marks == {} and w.watch.gm.marks == {}
    w.close()


@pytest.mark.parametrize('mode', ['off', 'stop'])
def test_planner_in_modes_off_and_stop_takes_no_low_request(tmp_path, mode):
    """The planner drives a path, and a "low" request with a low mark arrives from a tab left in mode full."""
    w = World(tmp_path, low_mode=mode, start=BOX_START, goals='FINISH:%.2f,%.2f,0' % BOX_GOAL)
    if mode == 'stop':
        fake_ros.Bus.publish('/vn/low_status', String(data='ok'))
        fake_ros.Bus.publish('/vn/low_stop', Bool(data=False))
    w.run_to(P.goal_hold_s + 0.5)
    if mode == 'stop':
        fake_ros.Bus.publish('/vn/low_status', String(data='ok'))
    w.go()
    w.run(1.0, until=lambda: w.state() == 'DRIVING')
    assert w.state() == 'DRIVING'
    ms = w.planner.ms
    before = (ms.state, ms.replans, ms.path_id, ms.backed_up)
    for _ in range(3):
        fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg(LOW_PTS, 'low'))
        fake_ros.Bus.publish('/vn/replan', String(data='low 0.484'))
    assert (ms.state, ms.replans, ms.path_id, ms.backed_up) == before
    assert not ms.low_new and not ms.low_backing and w.planner.gm.marks == {} and w.planner.gm.kept == set()
    assert len([s for s in w.lines(w.planner) if s.startswith('DROPPED ')]) == 1
    fake_ros.Bus.publish('/vn/replan', String(data='blocked'))       # the LiDAR watch is still heard as in v3.1
    assert ms.replans == before[1] + 1
    w.close()


class LowTab:
    """The test speaks for the low sensor tab: its status, its stop flag, its three ranges and (v3.2) its mode.
    mode None = a low sensor node from before v3.2, which never says its mode."""

    def __init__(self, w, mode='full', ranges=(0.8, 0.8, 0.8), stop=False, status='ok'):
        self.w, self.mode, self.ranges, self.stop, self.status = w, mode, ranges, stop, status

    def say(self):
        fake_ros.Bus.publish('/vn/low_status', String(data=self.status))
        fake_ros.Bus.publish('/vn/low_stop', Bool(data=self.stop))
        if self.mode is not None:
            fake_ros.Bus.publish('/vn/low_mode', String(data=self.mode))
        for name, r in zip(('left', 'centre', 'right'), self.ranges):
            fake_ros.Bus.publish('/vn/low/' + name, Range(range=r))

    def run(self, seconds, until=None):
        end = self.w.t + seconds
        while self.w.t < end - 1e-9:
            self.say()
            self.w.step()
            if until is not None and until():
                return True
        return until is None


def tab_world(tmp_path, mode, tab_mode, **kw):
    """The real nodes on low_mode `mode` (TAB 3) and a low sensor tab that says it runs in `tab_mode`."""
    w = World(tmp_path, low_mode=mode, start=BOX_START, goals='FINISH:%.2f,%.2f,0' % BOX_GOAL)
    tab = LowTab(w, tab_mode, **kw)
    tab.run(P.goal_hold_s + 0.5)
    tab.say()
    w.go()
    return w, tab


AHEAD_1 = [(2.25, 3.575), (2.25, 3.5), (2.25, 3.425)]         # low marks on the first route, ahead of the robot
AHEAD_2 = [(2.25, 3.725), (2.25, 3.65)]                         # and two cells next to them


def low_tab_marks(tab, pts):
    """What the low sensor node sends at a stop: the stop flag, the mark, the request."""
    tab.stop, tab.ranges = True, (0.8, 0.2, 0.8)
    tab.say()
    fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg(pts, 'low'))
    fake_ros.Bus.publish('/vn/replan', String(data='low 0.484'))


def test_planner_backs_up_once_for_a_low_mark_that_is_sent_again_and_again(tmp_path):
    """The low node sends its mark and its request again every second while its stop holds. Only a mark that
    makes a new cell on the grid may start a reverse (and counts as a replan)."""
    w, tab = tab_world(tmp_path, 'full', 'full')
    assert tab.run(2.0, until=lambda: w.state() == 'DRIVING')
    ms, gm = w.planner.ms, w.planner.gm
    low_tab_marks(tab, AHEAD_1)
    assert ms.state == 'BACKING_UP' and ms.low_backing and ms.replans == 1 and len(gm.kept) == 3
    tab.run(1.0)
    tab.stop, tab.ranges = False, (0.8, 0.8, 0.8)               # backed away: the sensors read far again
    assert tab.run(10.0, until=lambda: w.state() == 'DRIVING') and ms.path_id == 2
    for _ in range(3):                                          # the same mark again, three times
        low_tab_marks(tab, AHEAD_1)
        assert ms.state == 'DRIVING' and ms.replans == 1 and ms.low_tries == 1 and not ms.low_new
    said = w.lines(w.planner)
    assert len([s for s in said if s.startswith('low mark at ')]) == 1
    assert len([s for s in said if 'low stop at a mark that is already on the grid' in s]) == 1
    rows = [r for r in csv.reader(open(w.planner.log.path))]
    assert len([r for r in rows if 'low_mark' in r]) == 1
    assert len([r for r in rows if 'replan_request' in r and 'low' in r]) == 1
    low_tab_marks(tab, AHEAD_1 + AHEAD_2)                       # now with two cells that are new
    assert ms.state == 'BACKING_UP' and ms.replans == 2 and ms.low_tries == 2 and len(gm.kept) == 5
    assert len([s for s in w.lines(w.planner) if s.startswith('low mark at ')]) == 2
    w.close()


@pytest.mark.parametrize('mode,tab_mode', [('full', 'stop'), ('full', 'off'), ('stop', 'full'), ('stop', 'off')])
def test_no_goal_while_the_low_sensor_tab_runs_in_another_mode_than_tab_3(tmp_path, mode, tab_mode):
    """The low sensor node reads low_mode once, when its tab starts. TAB 3 reads it at every start. After
    low_mode was changed and only TAB 3 was started again, the two differ: no goal, and the screen says why."""
    w, tab = tab_world(tmp_path, mode, tab_mode)
    tab.run(1.0)
    assert w.planner.ms.goal is None and w.state() == 'WAIT' and not w.moving()
    said = [s for s in w.lines(w.planner) if 'DROPPED' in s]
    assert len(said) == 1
    assert ('goal FINISH DROPPED: the low sensor tab runs in mode %s but TAB 3 is on low_mode %s: start the low '
            'sensor tab again (Ctrl+C there, then vn_low_start.sh). Send it again.' % (tab_mode, mode)) == said[0]
    rows = [r for r in csv.reader(open(w.planner.log.path))]
    assert any('goal_dropped' in r for r in rows)
    # the low sensor tab was started again: the goal is taken
    tab.mode = mode
    tab.say()
    w.go()
    assert tab.run(2.0, until=lambda: w.state() == 'DRIVING')
    w.close()


@pytest.mark.parametrize('tab_mode', ['stop', 'full'])
def test_tab_3_on_off_takes_the_goal_and_warns_about_a_low_sensor_tab_in_an_on_mode(tmp_path, tab_mode):
    w, tab = tab_world(tmp_path, 'off', tab_mode)
    assert tab.run(2.0, until=lambda: w.state() == 'DRIVING')          # off is the v3.1 robot: it drives
    said = [s for s in w.lines(w.planner) if s.startswith('low_mode is off here')]
    assert len(said) == 1 and 'the low sensor tab runs in mode %s but TAB 3 is on low_mode off' % tab_mode in said[0]
    w.close()


def test_a_low_sensor_node_that_never_says_its_mode_gets_the_goal_and_a_warning_in_full(tmp_path):
    """A low sensor node from before v3.2 has no /vn/low_mode. It stops the robot as before, so the goal is
    taken, but in full the screen says that it will not mark."""
    for mode, warned in (('full', 1), ('stop', 0)):
        w, tab = tab_world(tmp_path / mode, mode, None)
        assert tab.run(2.0, until=lambda: w.state() == 'DRIVING'), mode
        said = [s for s in w.lines(w.planner) if s.startswith('the low sensor tab does not say its mode')]
        assert len(said) == warned, mode
        w.close()


def test_an_old_word_about_the_mode_does_not_block_a_goal(tmp_path):
    """Only a mode heard in the last second counts: the quiet low sensors are already caught by their status."""
    w = World(tmp_path, low_mode='full', start=BOX_START, goals='FINISH:%.2f,%.2f,0' % BOX_GOAL)
    tab = LowTab(w, 'stop')
    tab.run(P.goal_hold_s + 0.5)
    assert w.planner.low_mode_mix().startswith('the low sensor tab runs in mode stop')
    tab.mode = None                                             # that tab was closed and an old node started
    tab.run(1.2)
    assert w.planner.low_mode_mix() == ''
    w.close()


@pytest.mark.parametrize('state', mission.PHASE2_STATES)
def test_planner_takes_no_low_mark_and_no_low_request_in_phase_2(tmp_path, state):
    w = World(tmp_path, low_mode='full')
    w.run(1.0)
    w.planner.ms.state = state
    fake_ros.Bus.publish('/vn/obstacles', ros_io.marks_msg(FREE_LOW, 'low'))
    fake_ros.Bus.publish('/vn/replan', String(data='low 0.484'))
    assert w.planner.gm.marks == {} and w.planner.gm.kept == set()
    assert w.planner.ms.state == state and not w.planner.ms.low_backing and not w.planner.ms.low_new
    w.planner.ms.state = mission.WAIT
    w.close()


# 11. whole runs: the real nodes, the low sensor node on a made-up Arduino, in the made-up lab

BOX = (3.0, 3.5, 0.10, 0.10)            # a low box: under the LiDAR plane and under the camera's view
BOX_START, BOX_GOAL = (1.5, 3.5, 0.0), (4.5, 3.5)
DOOR_BOX = (5.475, 5.0, 0.10, 0.10)     # in the middle of the 0.8 m door of the small room
DOOR_START, DOOR_GOAL = (3.8, 5.0, 0.0), (7.0, 5.0)
WORLD_HEARD = ('/vn/obstacles', '/vn/replan', '/vn/low_stop', '/vn/backup_limit')


def low_world(tmp_path, low_only, start, goal, mode='full', prepare=None, **settings):
    w = World(tmp_path, low_only=low_only, low_sensors=True, start=start, goals='FINISH:%.2f,%.2f,0' % goal,
              low_mode=mode, **settings)
    w.goal_xy = goal
    w.heard = []
    for topic in WORLD_HEARD:
        fake_ros.Bus.subs.setdefault(topic, []).append(lambda m, topic=topic: w.heard.append((w.t, topic, m)))
    if prepare is not None:
        prepare(w)
    w.run_to(P.goal_hold_s + 0.5)
    w.go()
    w.t_go = w.t
    return w


def drive(w, t_max, done=('ARRIVED', 'NO_PATH'), until=None):
    """Step until a done state, until() or t_max. Returns [(t, state, (x, y, yaw), last line)] at every change."""
    log, last = [], w.state()
    while w.t < t_max - 1e-9:
        w.step()
        s = w.state()
        if s != last:
            log.append((w.t, s, tuple(w.pose), w.wire.sent[-1][1] if w.wire.sent else None))
            last = s
        if s in done or (until is not None and until()):
            break
    return log


def low_marks(w):
    return [(t, ros_io.points_to_array(m)) for t, topic, m in w.heard
            if topic == '/vn/obstacles' and ros_io.mark_source(m) == 'low']


def low_asks(w):
    return [(t, m.data) for t, topic, m in w.heard if topic == '/vn/replan' and m.data.startswith('low')]


def forgets(w):
    return [t for t, topic, m in w.heard if topic == '/vn/obstacles' and ros_io.mark_source(m) == 'forget_low']


def first_stop(w):
    """When the low sensors first stopped the robot after the goal was taken."""
    return next(t for t, topic, m in w.heard if topic == '/vn/low_stop' and m.data and t > w.t_go + 1.0)


def forward_under_a_low_stop(w):
    """The commands with a forward speed that the arbiter wrote while the last /vn/low_stop before them said stop."""
    flags = [(t, m.data) for t, topic, m in w.heard if topic == '/vn/low_stop']
    bad, k, stop = [], 0, True
    for t, v in w.sent:
        while k < len(flags) and flags[k][0] < t - 1e-9:
            stop = flags[k][1]
            k += 1
        if v > 1e-9 and stop:
            bad.append((round(t, 2), v))
    return bad


def gap_to_box(x, y, box):
    """Metres from a point to the nearest face of a box (cx, cy, sx, sy)."""
    return math.hypot(max(abs(x - box[0]) - box[2] / 2.0, 0.0), max(abs(y - box[1]) - box[3] / 2.0, 0.0))


def goal_error(w):
    return math.hypot(w.pose[0] - w.goal_xy[0], w.pose[1] - w.goal_xy[1])


def mark_rows(w):
    w.low.log.flush()
    return [r for r in csv.reader(open(w.low.log.path)) if r[10] and r[0] != 't']


def test_low_box_on_the_path_stop_mark_back_up_new_route_goal(tmp_path):
    """LOW-02 in the fake world: a low box the LiDAR and the camera cannot see, on the planned route."""
    w = low_world(tmp_path, [BOX], BOX_START, BOX_GOAL)
    gaps = []
    log = drive(w, 180.0, until=lambda: gaps.append(w.face_gap(BOX)))
    states = [s for _, s, _, _ in log]
    assert states[-1] == 'ARRIVED', states
    assert w.touches == 0 and goal_error(w) <= 0.20 and w.t - w.t_go <= 180.0
    # LOW-01: where it stood at the stop, the sensor faces (the front of the robot now) are 0.15 m or more
    # from the box, and they never came closer in the whole run. The touch check counts the faces too
    assert w.touch_p.body_front_m == pytest.approx(P.low_x_m - P.rear_axle_x_m) and w.touch_p.body_front_m > P.body_front_m
    assert w.face_gap(BOX, log[states.index('BACKING_UP')][2]) >= 0.15 and min(gaps) >= 0.15
    # stop, then the mark, within 0.20 m of the box
    t_stop = first_stop(w)
    marks = low_marks(w)
    assert marks and t_stop <= marks[0][0] <= t_stop + 0.2
    for t, pts in marks:
        assert len(pts) % 3 == 0
        assert all(math.hypot(x - BOX[0], y - BOX[1]) <= 0.20 for x, y in pts)      # the LOW-02 pass rule
        assert all(gap_to_box(x, y, BOX) <= 0.10 for x, y in pts)                   # the annex: within 0.10 m
    assert low_asks(w) and low_asks(w)[0][0] == marks[0][0]
    kept = w.planner.gm.kept
    assert kept and w.watch.gm.kept == kept                     # both copies of the grid hold the mark
    # the reverse: straight, more than backup_m, until the centre sensor reads 0.60 m or more
    k = states.index('BACKING_UP')
    assert states[k + 1] == 'REPLANNING' and states[k + 2] == 'DRIVING'
    (t0, _, a, line0), (t1, _, b, line1) = log[k], log[k + 1]
    back = math.hypot(a[0] - b[0], a[1] - b[1])
    assert P.backup_m + 0.05 < back <= P.low_backup_max_m + 0.02
    assert abs(b[2] - a[2]) < math.radians(2.0)
    assert 0 < line0[1] < 250 and (line1[1] == 0 or line1[1] >= 600)
    assert any('backed up: the low sensors read 0.60 m or more' in s for s in w.lines(w.planner))
    limits = [m.data for t, topic, m in w.heard if topic == '/vn/backup_limit']
    assert limits and all(v == pytest.approx(P.low_backup_max_m) for v in limits)
    assert w.planner.ms.backed_up is False
    # a new route from where it stood, with the mark on the grid
    assert w.planner.ms.path_id == 2
    assert forward_under_a_low_stop(w) == []
    assert forgets(w) == []
    # the mark is in the low log, once per sensor that saw the box
    rows = mark_rows(w)
    assert rows and all(r[9].endswith(' new') and r[12] == 'DRIVING' for r in rows)
    assert all(math.hypot(float(r[10]) - BOX[0], float(r[11]) - BOX[1]) <= 0.20 for r in rows)
    # the LiDAR watch never labels its own marks
    assert all(ros_io.mark_source(m) == '' for m in w.watch.obs_pub.sent)
    w.close()


def test_two_low_boxes_in_one_run(tmp_path):
    """The second box is put on the new route once the robot is past the first one: a second reverse, a third
    path, the goal. The reverse after a low mark is not the one reverse per goal of the LiDAR cases."""
    w = low_world(tmp_path, [BOX], BOX_START, (6.4, 2.6))
    drive(w, 120.0, until=lambda: w.planner.ms.path_id == 2 and w.pose[0] > 3.2)
    assert w.state() == 'DRIVING' and w.planner.ms.path_id == 2
    path = w.planner.ms.path
    k = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - w.pose[0], path[i][1] - w.pose[1]))
    ahead = 0.0
    while ahead < 1.0:                  # 1 m further along the route it is driving now
        ahead += math.hypot(path[k + 1][0] - path[k][0], path[k + 1][1] - path[k][1])
        k += 1
    box2 = (path[k][0], path[k][1], 0.10, 0.10)
    w.set_low_only([BOX, box2])
    log = drive(w, 240.0)
    states = [s for _, s, _, _ in log]
    assert states[-1] == 'ARRIVED' and w.touches == 0 and goal_error(w) <= 0.20
    assert states.count('BACKING_UP') == 1 and w.planner.ms.path_id == 3        # one more of each after box 2
    rows = mark_rows(w)
    near1 = [r for r in rows if gap_to_box(float(r[10]), float(r[11]), BOX) <= 0.10]
    near2 = [r for r in rows if gap_to_box(float(r[10]), float(r[11]), box2) <= 0.10]
    assert near1 and near2 and len(near1) + len(near2) == len(rows)
    assert max(float(r[0]) for r in near1) < min(float(r[0]) for r in near2)
    assert len(w.planner.gm.kept) >= 6 and forgets(w) == [] and forward_under_a_low_stop(w) == []
    w.close()


@pytest.mark.parametrize('mode', ['stop', 'off'])
def test_low_box_in_modes_stop_and_off_no_mark_and_no_replan_ever(tmp_path, mode):
    w = low_world(tmp_path, [BOX], BOX_START, BOX_GOAL, mode=mode)
    log = drive(w, 45.0)
    assert [x for x in w.heard if x[1] in ('/vn/obstacles', '/vn/replan', '/vn/backup_limit')] == []
    assert '/vn/obstacles' not in w.low.pub_topics and '/vn/replan' not in w.low.pub_topics
    assert '/vn/backup_limit' not in w.planner.pub_topics
    assert w.planner.gm.marks == {} and w.planner.gm.kept == set() and w.planner.ms.path_id == 1
    assert 'BACKING_UP' not in [s for _, s, _, _ in log]
    assert mark_rows(w) == []
    if mode == 'stop':
        # the v3.1 robot: it stops in front of the box and waits there
        assert w.state() == 'DRIVING' and not w.moving() and w.last_reason() == 'low' and w.touches == 0
        assert forward_under_a_low_stop(w) == []
    w.close()


WALL_STRIP = (7.945, 4.9, 0.01, 1.0)    # a low strip 1 cm thick against the east wall of the lab (wall face at 7.95)
WALL_START, WALL_GOAL = (7.25, 4.6, 0.0), (6.0, 5.5)


def test_a_low_thing_against_a_mapped_wall_is_marked_after_2_s(tmp_path):
    w = low_world(tmp_path, [WALL_STRIP], WALL_START, WALL_GOAL)
    log = drive(w, 120.0)
    states = [s for _, s, _, _ in log]
    assert states[-1] == 'ARRIVED' and w.touches == 0 and goal_error(w) <= 0.20
    t_stop = first_stop(w)
    marks = low_marks(w)
    assert marks and 2.0 - 0.06 <= marks[0][0] - t_stop <= 2.0 + 0.25      # not before the stop held 2 s
    rows = mark_rows(w)
    assert rows and rows[0][9].endswith(' wall')
    # the mark lies on the wall
    assert all(abs(x - 7.95) <= 0.08 for t, pts in marks for x, y in pts)
    k = states.index('BACKING_UP')
    assert log[k][0] == pytest.approx(marks[0][0], abs=0.11) and states[k + 1] == 'REPLANNING'
    assert forward_under_a_low_stop(w) == [] and forgets(w) == []
    w.close()


def test_without_the_2_s_rule_the_robot_waits_at_that_wall(tmp_path):
    w = low_world(tmp_path, [WALL_STRIP], WALL_START, WALL_GOAL, low_wall_hold_s=1e9)
    drive(w, 60.0)
    assert w.state() == 'DRIVING' and not w.moving() and w.last_reason() == 'low'
    assert low_marks(w) == [] and w.planner.gm.kept == set() and w.touches == 0
    w.close()


def test_a_false_mark_that_closes_the_only_door_is_forgotten_once_and_the_goal_is_reached(tmp_path):
    w = low_world(tmp_path, [DOOR_BOX], DOOR_START, DOOR_GOAL)
    drive(w, 60.0, until=lambda: bool(w.planner.gm.kept))
    assert w.planner.gm.kept
    w.set_low_only(())                  # what the sensors saw is gone (a foot, a false echo): the mark stays
    log = drive(w, 180.0)
    states = [s for _, s, _, _ in log]
    assert states[-1] == 'ARRIVED', states
    assert w.touches == 0 and goal_error(w) <= 0.20
    assert len(forgets(w)) == 1
    t_no_path = next(t for t, s, _, _ in log if s == 'NO_PATH_RETRY')
    waited = forgets(w)[0] - t_no_path
    assert P.low_forget_after_s - 0.06 <= waited <= P.low_forget_after_s + P.no_path_retry_s + 0.2
    assert any('the low marks are forgotten once' in s for s in w.lines(w.planner))
    assert w.planner.gm.kept == set() and w.watch.gm.kept == set()
    assert forward_under_a_low_stop(w) == []
    w.close()


def test_without_forgetting_that_false_mark_ends_the_run(tmp_path):
    w = low_world(tmp_path, [DOOR_BOX], DOOR_START, DOOR_GOAL)
    # as if the one forget of this goal was used up. A large low_forget_after_s no longer switches the rule
    # off: the marks are forgotten after no_path_wait_s at the latest
    w.planner.ms.low_forgot = True
    drive(w, 60.0, until=lambda: bool(w.planner.gm.kept))
    w.set_low_only(())
    log = drive(w, 180.0)
    assert [s for _, s, _, _ in log][-1] == 'NO_PATH' and forgets(w) == [] and w.planner.gm.kept
    w.close()


def test_a_real_box_in_the_door_is_marked_again_and_the_marks_are_forgotten_only_once(tmp_path):
    w = low_world(tmp_path, [DOOR_BOX], DOOR_START, DOOR_GOAL)
    log = drive(w, 180.0)
    states = [s for _, s, _, _ in log]
    assert states[-1] == 'NO_PATH', states                      # no way in: the run ends with a clear word
    assert w.touches == 0 and forward_under_a_low_stop(w) == []
    assert len(forgets(w)) == 1
    t_forget = forgets(w)[0]
    times = [float(r[0]) for r in mark_rows(w)]
    assert min(times) < t_forget < max(times)                   # marked, forgotten, met again, marked again
    assert w.planner.gm.kept and w.watch.gm.kept == w.planner.gm.kept
    assert all(math.hypot(float(r[10]) - DOOR_BOX[0], float(r[11]) - DOOR_BOX[1]) <= 0.20 for r in mark_rows(w))
    w.close()


def test_the_touch_check_of_the_fake_world_reaches_to_the_sensor_faces(tmp_path):
    """The mount puts the sensor faces 0.089 m ahead of the old front. A box that only the faces reach must
    count as a touch when the low sensors are on the robot, and not on the v3.1 robot without the mount."""
    box = (2.0, 3.5, 0.10, 0.10)
    x = box[0] - 0.05 - (P.low_x_m - P.rear_axle_x_m) + 0.02       # the faces 2 cm inside the box
    assert P.body_front_m + 0.03 < box[0] - 0.05 - x                # the v3.1 body ends well before it
    hits = {}
    for mount in (True, False):
        w = World(tmp_path / str(mount), low_only=[box], low_sensors=mount, start=(x, 3.5, 0.0), low_mode='off')
        w.run(0.5)
        hits[mount] = w.touches
        w.close()
    assert hits[True] > 0 and hits[False] == 0


def reversed_m(w):
    """Metres the robot drove backwards since the goal was taken."""
    return w.back_m


def count_reverse(w):
    """Call at every step: adds up the way driven in reverse."""
    x, y = w.pose[0], w.pose[1]
    if w.cmd['v'] < 0.0 and w.last_xy is not None:
        w.back_m += math.hypot(x - w.last_xy[0], y - w.last_xy[1])
    w.last_xy = (x, y)


def phantom_world(tmp_path, mode, mm=180):
    """Open floor, no box at all. From 2 s after go the centre sensor reads 0.18 m wherever the robot is
    (the floor, a cable in front of the can, a stuck sensor)."""
    w = low_world(tmp_path, [], BOX_START, BOX_GOAL, mode=mode,
                  prepare=lambda w: setattr(w.wire, 'tamper', lambda r: (1500, 1500, 1500)))
    w.wire.tamper = lambda r: (1500, mm, 1500) if w.t >= w.t_go + 2.0 else (1500, 1500, 1500)
    w.back_m, w.last_xy = 0.0, None
    return w


def test_a_close_reading_that_moves_with_the_robot_gives_one_low_reverse_and_then_the_run_ends(tmp_path):
    """Found in the review of v3.2: this robot reversed 0.60 m nine times, 5.4 m in all. Now: one reverse after
    the low mark, the line that the sensors still read close, and the run ends by itself with NO_PATH."""
    w = phantom_world(tmp_path, 'full')
    log = drive(w, w.t_go + 90.0, until=lambda: count_reverse(w))
    states = [s for _, s, _, _ in log]
    ms = w.planner.ms
    assert states[-1] == 'NO_PATH', states
    assert w.t - w.t_go <= 60.0
    assert ms.low_tries == 1 and ms.low_stuck
    k = states.index('BACKING_UP')
    a, b = log[k][2], log[k + 1][2]
    assert math.hypot(a[0] - b[0], a[1] - b[1]) == pytest.approx(P.low_backup_max_m, abs=0.03)
    # after it only the one reverse of v3.1 for a goal without a path (backup_m) may follow
    assert states.count('BACKING_UP') <= 2
    assert reversed_m(w) <= P.low_backup_max_m + P.backup_m + 0.05
    said = w.lines(w.planner)
    assert len([s for s in said if s.startswith('the low sensors still read close after backing up 0.60 m')]) == 1
    whys = [r[-1] for r in csv.reader(open(w.planner.log.path)) if 'state' in r]
    assert 'low obstacle marked, no reverse: the low sensors still read close after the last reverse' in whys
    assert forward_under_a_low_stop(w) == [] and w.touches == 0
    t_end = w.t
    w.run(5.0)
    assert w.state() == 'NO_PATH' and not w.moving() and [v for t, v in w.sent if t > t_end and abs(v) > 1e-9] == []
    w.close()


def test_that_reading_in_mode_stop_is_the_v31_robot_it_stands_and_never_reverses(tmp_path):
    w = phantom_world(tmp_path, 'stop')
    log = drive(w, w.t_go + 60.0, until=lambda: count_reverse(w))
    assert [s for _, s, _, _ in log] == ['PLANNING', 'DRIVING'] or [s for _, s, _, _ in log] == ['DRIVING']
    assert w.state() == 'DRIVING' and not w.moving() and w.last_reason() == 'low' and reversed_m(w) == 0.0
    assert low_marks(w) == [] and forward_under_a_low_stop(w) == []
    w.close()


THIN_BOX = (3.0, 3.5, 0.04, 0.04)      # so narrow that only the centre sensor sees it up close


def first_low_reverse(tmp_path, lost):
    """The run to a thin low box. lost: the line the Arduino sends once, right after the reverse began, in
    place of the real one (0 = no echo). Returns (the world, metres of the first reverse, the state log)."""
    w = low_world(tmp_path, [THIN_BOX], BOX_START, BOX_GOAL)
    n = [0]

    def tamper(mm):
        if lost is not None and n[0] < 1 and w.state() == 'BACKING_UP' and w.planner.ms.low_backing and w.cmd['v'] < 0:
            n[0] += 1
            return lost(mm)
        return mm
    w.wire.tamper = tamper
    log = drive(w, 180.0)
    states = [s for _, s, _, _ in log]
    k = states.index('BACKING_UP')
    a, b = log[k][2], log[k + 1][2]
    assert lost is None or n[0] == 1
    return w, math.hypot(a[0] - b[0], a[1] - b[1]), log


@pytest.mark.parametrize('lost', [lambda mm: (mm[0], 0, mm[2]), lambda mm: (0, 0, 0)], ids=['centre', 'all three'])
def test_one_lost_echo_in_the_reverse_does_not_end_it_in_the_fake_world(tmp_path, lost):
    """Found in the review of v3.2: one line without an echo ended the reverse after 0.013 m, with the box
    still 0.2 m ahead. The HC-SR04 loses an echo now and then, so the reverse must not hang on one line."""
    ref, back_ref, _ = first_low_reverse(tmp_path / 'ref', None)
    w, back, log = first_low_reverse(tmp_path / 'lost', lost)
    assert back_ref > P.backup_m + 0.05
    assert back == pytest.approx(back_ref, abs=0.03)
    assert [s for _, s, _, _ in log][-1] == 'ARRIVED' and w.touches == 0 and forgets(w) == []
    assert w.planner.ms.low_tries == ref.planner.ms.low_tries == 1
    assert forward_under_a_low_stop(w) == []
    w.close()
    ref.close()


def test_the_default_route_of_the_lab_with_the_low_sensors_on_ends_with_a_clear_word(tmp_path):
    """LOW-03 in the fake world, and it does NOT pass there: no low obstacle anywhere, but in the U turn of the
    lab's own route the right sensor reads a mapped wall under 0.25 m. Mode stop stands there for ever (the
    v3.1 robot). Mode full marks the wall after 2 s, backs up as far as it can, gets a route through the same
    turn, stops again, and after no_path_wait_s the run ends with NO_PATH and one loud line. No touch."""
    w = low_world(tmp_path, [], None, sim_nav.FINISH[:2])
    log = drive(w, w.t_go + 120.0)
    states = [s for _, s, _, _ in log]
    assert states[-1] == 'NO_PATH', states
    assert w.t - w.t_go <= 60.0
    assert w.touches == 0 and forward_under_a_low_stop(w) == []
    rows = mark_rows(w)
    assert rows and all(r[9].endswith(' wall') for r in rows)           # no reading was called a new obstacle
    said = w.lines(w.planner)
    stopped = [s for s in said if s.startswith('STOPPED: the low sensors held a stop for 10 s')]
    assert len(stopped) == 1 and 'send the goal again' in stopped[0]
    t_last = max(t for t, s, _, _ in log if s == 'DRIVING')
    assert log[-1][0] - t_last == pytest.approx(P.no_path_wait_s, abs=0.3)
    assert any('low_hold' in r for r in csv.reader(open(w.planner.log.path)))
    # the robot of mode stop: the same stop, and it stands there with no end and no word from the planner
    ref = low_world(tmp_path / 'ref', [], None, sim_nav.FINISH[:2], mode='stop')
    drive(ref, ref.t_go + 120.0)
    assert ref.state() == 'DRIVING' and not ref.moving() and ref.last_reason() == 'low' and ref.touches == 0
    assert first_stop(ref) == pytest.approx(first_stop(w), abs=1e-6)
    w.close()
    ref.close()


@pytest.mark.parametrize('mode,tab_mode', [('stop', 'full'), ('full', 'stop'), ('full', 'off')])
def test_whole_robot_with_the_low_sensor_tab_in_another_mode_takes_no_goal(tmp_path, mode, tab_mode):
    """The real low sensor node, started with another low_mode than TAB 3 (low_mode was changed and only
    TAB 3 was started again). No goal is taken, the screen says which tab to start again, nothing moves."""
    w = low_world(tmp_path, [BOX], BOX_START, BOX_GOAL, mode=mode, low_tab_mode=tab_mode)
    assert w.low.mode == tab_mode and w.planner.low_mode == mode
    drive(w, 30.0)
    assert w.state() == 'WAIT' and w.planner.ms.goal is None
    assert [v for t, v in w.sent if abs(v) > 1e-9] == []
    assert any(s.startswith('goal FINISH DROPPED: the low sensor tab runs in mode %s but TAB 3 is on low_mode %s'
                            % (tab_mode, mode)) for s in w.lines(w.planner))
    assert w.planner.gm.marks == {} and w.planner.gm.kept == set()
    w.close()


def test_tab_3_on_off_with_the_low_sensor_tab_left_in_full_drives_as_with_both_on_off(tmp_path):
    """low_mode off is the robot before the mount: nothing the low sensors say may change its run, also when
    their tab still runs in mode full and sends marks and requests."""
    w = low_world(tmp_path / 'mixed', [BOX], BOX_START, BOX_GOAL, mode='off', low_tab_mode='full')
    log = drive(w, 45.0)
    ref = low_world(tmp_path / 'ref', [BOX], BOX_START, BOX_GOAL, mode='off')
    ref_log = drive(ref, 45.0)
    assert [(round(t, 2), s) for t, s, _, _ in log] == [(round(t, 2), s) for t, s, _, _ in ref_log]
    assert w.pose == pytest.approx(ref.pose, abs=1e-6)
    assert 'BACKING_UP' not in [s for _, s, _, _ in log] and w.planner.ms.replans == 0
    assert low_marks(w) and low_asks(w)                         # the tab in full did send them
    for gm in (w.planner.gm, w.watch.gm):
        assert gm.marks == {} and gm.kept == set()
    assert len([s for s in w.lines(w.planner) if s.startswith('DROPPED ')]) == 1
    assert any(s.startswith('low_mode is off here') for s in w.lines(w.planner))
    w.close()
    ref.close()


class NoPose:
    """A TfPose that never has the robot's place on the map."""

    def get(self, target, source):
        return None

    def why(self):
        return 'not known yet'


def without_map(w):
    fake_ros.Bus.subs['/map'].remove(w.low.on_map)              # the low node never gets the saved map
    w.send_map()


def without_pose(w):
    w.low.tf = NoPose()


@pytest.mark.parametrize('what', ['no map', 'no pose'])
def test_low_node_without_the_map_or_the_pose_stops_as_in_mode_stop(tmp_path, what):
    w = low_world(tmp_path, [BOX], BOX_START, BOX_GOAL, send_map=False,
                  prepare=without_map if what == 'no map' else lambda w: (w.send_map(), without_pose(w)))
    log = drive(w, 45.0)
    assert (w.low.marker.wm is None) == (what == 'no map')
    assert any(s.startswith('LOW STOP: close') for s in w.lines(w.low))
    assert w.state() == 'DRIVING' and not w.moving() and w.last_reason() == 'low' and w.touches == 0
    assert low_marks(w) == [] and low_asks(w) == [] and w.planner.gm.kept == set() and mark_rows(w) == []
    assert 'BACKING_UP' not in [s for _, s, _, _ in log]
    assert len([s for s in w.lines(w.low) if s.startswith('LOW STOP WITHOUT A MARK')]) == 1
    assert forward_under_a_low_stop(w) == []
    # the same place as the robot of mode stop
    ref = low_world(tmp_path / 'ref', [BOX], BOX_START, BOX_GOAL, mode='stop')
    drive(ref, 45.0)
    assert w.pose == pytest.approx(ref.pose, abs=1e-6)
    w.close()
    ref.close()


@pytest.mark.parametrize('fault', ['dead wire', 'cable out'])
def test_centre_sensor_lost_during_the_reverse_ends_the_reverse(tmp_path, fault):
    w = low_world(tmp_path, [BOX], BOX_START, BOX_GOAL)
    drive(w, 60.0, until=lambda: w.state() == 'BACKING_UP' and w.planner.ms.low_backing)
    assert w.state() == 'BACKING_UP'
    w.run(0.5)                                                  # the reverse is under way
    assert w.cmd['v'] < 0.0
    if fault == 'dead wire':
        w.wire.tamper = lambda mm: (mm[0], -1, mm[2])
    else:
        w.wire.on = False
    t0, x0 = w.t, w.pose[0]
    assert w.run(3.0, until=lambda: w.state() != 'BACKING_UP')
    assert w.t - t0 <= P.low_stale_s + 0.3                      # not one reading of the lost sensor is waited for
    assert any('the centre low sensor is quiet or faulty' in s for s in w.lines(w.planner))
    w.run(10.0)
    assert x0 - w.pose[0] <= 0.15                               # 0.5 s at 0.15 m/s and the last steps
    # it stands: the low stop holds (fault or no data), no forward command ever
    assert w.low.filter.stop and not w.moving() and w.touches == 0
    assert [v for t, v in w.sent if t > t0 and v > 1e-9] == []
    assert forward_under_a_low_stop(w) == []
    w.close()


def test_a_tall_block_is_still_the_lidars_job_in_mode_full(tmp_path):
    """A block the LiDAR sees: its marks come without a label, fade as before, and the run is the run of mode stop."""
    tall = [(3.0, 3.5, 0.2, 0.2)]
    w = low_world(tmp_path, [], BOX_START, BOX_GOAL, hidden_tall=tall)
    log = drive(w, 180.0)
    assert [s for _, s, _, _ in log][-1] == 'ARRIVED' and w.touches == 0
    sent = w.watch.obs_pub.sent
    assert len(sent) > 5 and all(ros_io.mark_source(m) == '' and m.layout.dim == [] for m in sent)
    assert w.planner.gm.marks and w.planner.gm.kept == set() and w.watch.gm.kept == set()
    assert low_marks(w) == [] and low_asks(w) == [] and mark_rows(w) == []
    assert [x for x in w.heard if x[1] == '/vn/backup_limit'] == []     # the LiDAR's reverse is backup_m, as before
    ref = low_world(tmp_path / 'ref', [], BOX_START, BOX_GOAL, mode='stop', hidden_tall=tall)
    ref_log = drive(ref, 180.0)
    assert [(round(t, 2), s) for t, s, _, _ in log] == [(round(t, 2), s) for t, s, _, _ in ref_log]
    assert w.pose == pytest.approx(ref.pose, abs=1e-6)
    w.close()
    ref.close()


class PassageWire:
    """The made-up Arduino in the passage world: what the three low sensors read there, every 90 ms."""

    def __init__(self, world):
        self.world, self.fd, self.next = world, None, 0.0

    def poll(self, now):
        out = []
        while self.next <= now + 1e-9:
            self.next += LINE_S
            rs = sim_passage.low_readings(self.world.pose, P, self.world.psg.segments)
            out.append(('%d,%d,%d' % tuple(0 if not math.isfinite(r) else int(round(r * 1000)) for r in rs)).encode())
        return out, False

    def close(self):
        pass


def test_phase_2_run_in_mode_full_the_low_sensors_only_stop(tmp_path):
    """The whole Phase 2 with the real low sensor node in mode full: walls and the board closer than 0.50 m,
    and still no mark and no new route."""
    psg = fake_passage.make_passage()
    w = fake_passage.PassageWorld(tmp_path, psg=psg, start=psg.waypoint(1.00), low_mode='full')
    node = low_node.LowSensorNode()
    node.port = PassageWire(w)
    node.on_map(w.grid)                 # the map came before this node was there (the fake bus keeps no map)
    w.nodes.append(node)
    heard = []
    for topic in ('/vn/obstacles', '/vn/replan'):
        fake_ros.Bus.subs.setdefault(topic, []).append(lambda m, topic=topic: heard.append((w.t, topic, m)))
    w.run(6.0)
    w.go('WAYPOINT')
    assert w.run(90.0, until=lambda: w.state() in ('FINISHED', 'NO_PATH'))
    assert w.state() == 'FINISHED' and w.touches == 0
    assert [s for _, s in w.statuses] == ['approach_done', 'target_reached']
    assert [m for t, topic, m in heard if topic == '/vn/obstacles' and ros_io.mark_source(m) == 'low'] == []
    assert [m for t, topic, m in heard if topic == '/vn/replan' and m.data.startswith('low')] == []
    assert w.planner.gm.kept == set()
    rows = log_rows(node)
    assert not [r for r in rows[1:] if r[10]]
    # not an empty test: in the passage the node did read things under 0.50 m, walls and others
    inside = [r for r in rows[1:] if r[12] in ('APPROACH', 'FIND_DOT', 'PASSAGE') and r[1]]
    assert any('wall' in r[4:7] for r in inside) and any(r[2] and 0 < int(r[2]) < 500 for r in inside)
    w.close()


# 12. settings, the yaml, the settings script, and the wording

def test_new_settings_defaults_and_yaml_lines():
    text = open(os.path.join(PKG, 'config', 'm4_params.yaml')).read()
    cfg = yaml.safe_load(text)['/**']['ros__parameters']
    for name, value in NEW_SETTINGS.items():
        assert getattr(P, name) == value and cfg[name] == value, name
        line, = [ln for ln in text.splitlines() if re.match(r'\s*%s:' % name, ln)]
        assert '# v3.2:' in line, name
    assert P.low_mode == 'off' and cfg['low_mode'] == 'off'     # the robot does nothing new until someone sets full


def test_add_settings_script_brings_a_v31_robot_file_up_to_v32(tmp_path):
    pkg = os.path.join(PKG, 'config', 'm4_params.yaml')
    lines = open(pkg).read().splitlines(True)
    robot_lines = [ln for ln in lines if not re.match(r'\s*(%s):' % '|'.join(NEW_SETTINGS), ln)
                   and 'low marks and replans (v3.2)' not in ln]
    assert len(robot_lines) == len(lines) - len(NEW_SETTINGS) - 1
    robot = tmp_path / 'm4_params.yaml'
    robot.write_text(''.join(robot_lines).replace('rear_axle_x_m: -0.085', 'rear_axle_x_m: -0.020')
                     .replace('low_mode: "off"', 'low_mode: "stop"'))
    r = subprocess.run(['bash', os.path.join(PKG, 'scripts', 'vn_add_settings.sh'), pkg, str(robot)],
                       env=dict(os.environ, HOME=str(tmp_path)), capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout + r.stderr
    for name in NEW_SETTINGS:
        assert re.search(r'^added   %s: ' % name, r.stdout, re.M), name
    assert 'DONE    %d added, 0 changed' % len(NEW_SETTINGS) in r.stdout
    assert 'REMIND  low_mode is "stop" here: from v3.2 "full" also marks' in r.stdout
    remind, = [ln for ln in r.stdout.splitlines() if ln.startswith('REMIND  low_mode')]
    assert 'After a change of low_mode start the low sensor tab again too (Ctrl+C there, then vn_low_start.sh)' in remind
    cfg = yaml.safe_load(robot.read_text())['/**']['ros__parameters']
    for name, value in NEW_SETTINGS.items():
        assert cfg[name] == value, name
    assert cfg['rear_axle_x_m'] == -0.020 and cfg['low_mode'] == 'stop'         # the robot's own values stay
    assert set(cfg) == set(yaml.safe_load(open(pkg))['/**']['ros__parameters'])


@pytest.mark.parametrize('mode,tab,differs', [('"full"', 'stop', True), ('"stop"', 'full', True),
                                              ('"off"', 'full', True), ('"full"', 'off', True),
                                              ('"full"', 'full', False), ('"stop"', 'stop', False),
                                              ('"off"', 'off', False), ('"full"', None, False)])
def test_ready_says_when_the_low_sensor_tab_runs_in_another_mode_than_the_settings_file(env, mode, tab, differs):
    """vn_ready.sh listens to /vn/low_mode once. tab None: a low sensor node from before v3.2, or none."""
    if tab is not None:
        env.echo('/vn/low_mode', tab)
    rc, out = ready_script(env, mode)
    word = mode.strip('"')
    assert out.splitlines()[-2].startswith('****  LOW MODE: ' + word) and out.count('LOW MODE: %s ' % word) == 1
    looks = [ln for ln in out.splitlines() if ln.startswith('LOOK  LOWTAB')]
    if differs:
        assert rc == 1 and 'NOT READY' in out, out
        assert looks == ['LOOK  LOWTAB   the low sensor tab runs in mode %s, but m4_params.yaml says %s. Ctrl+C in '
                         'the low sensor tab, then: bash ~/vn_scripts/vn_low_start.sh' % (tab, word)]
    else:
        assert rc == 0 and looks == [] and 'LOWTAB' not in out and out.rstrip().endswith('READY.'), out
    assert 'topic echo --once /vn/low_mode --field data' in env.calls()


def test_low_start_script_says_that_low_mode_is_read_once(tmp_path):
    b = tmp_path / 'bin'
    b.mkdir()
    (b / 'ros2').write_text('#!/usr/bin/env bash\nif [ "$1 $2" = "node list" ]; then exit 0; fi\necho "RAN: ros2 $*"\n')
    (b / 'ros2').chmod(0o755)
    e = dict(os.environ, PATH='%s:%s' % (b, os.environ['PATH']), HOME=str(tmp_path),
             VN_PARAMS=os.path.join(PKG, 'config', 'm4_params.yaml'), VN_LOGS=str(tmp_path / 'logs'))
    r = subprocess.run(['bash', os.path.join(PKG, 'scripts', 'vn_low_start.sh')], env=e, capture_output=True,
                       text=True, timeout=30)
    assert r.returncode == 0, r.stdout + r.stderr
    lines = r.stdout.splitlines()
    k = lines.index('          low_mode is read now, once. After a change of low_mode: Ctrl+C here and start this again.')
    assert lines[k - 2].startswith('LOW MODE: ') and 'RAN: ros2 run vectornav_m4 vn_low_sensors' in r.stdout


CHANGED = ['vectornav_m4/low.py', 'vectornav_m4/low_node.py', 'vectornav_m4/mission.py', 'vectornav_m4/gridmap.py',
           'vectornav_m4/planner_node.py', 'vectornav_m4/lidar_watch_node.py', 'vectornav_m4/follower.py',
           'vectornav_m4/follower_node.py', 'vectornav_m4/ros_io.py', 'vectornav_m4/params.py',
           'config/m4_params.yaml', 'scripts/vn_add_settings.sh', 'scripts/vn_low_start.sh', 'scripts/vn_ready.sh',
           'tools/sim_nav.py', 'test/fake_ros.py', 'test/fake_world.py', 'test/test_low_marks_v32.py',
           'CHANGES_v3.2.md']


def test_the_placeholder_is_gone_and_no_long_dashes_in_the_changed_files():
    for rel in CHANGED:
        text = open(os.path.join(PKG, rel), encoding='utf-8').read()
        assert chr(0x2014) not in text and chr(0x2013) not in text, rel
        assert 'come in v3.' + '2' not in text, rel
    node = open(os.path.join(PKG, 'vectornav_m4', 'low_node.py')).read()
    assert 'low sensors stop the robot, mark new obstacles and ask' in node
