"""v3 goal teaching, planner side: the goals line with an optional heading tolerance per goal."""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))

from vectornav_m4 import gridmap  # noqa: E402
from vectornav_m4.geometry import wrap  # noqa: E402
from vectornav_m4.hybrid_astar import HybridAStar, goal_tol_deg  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402
from vectornav_m4.ros_io import parse_goals  # noqa: E402

P = Params()


def parse_goals_v2(text):
    """parse_goals exactly as in v2 (16 Nov), to compare with."""
    out = {}
    for part in text.split(';'):
        if ':' not in part:
            continue
        name, nums = part.split(':', 1)
        vals = [float(v) for v in nums.split(',')]
        yaw = math.radians(vals[2]) if len(vals) > 2 else 0.0
        out[name.strip().upper()] = (vals[0], vals[1], yaw)
    return out


OLD_LINES = ['FINISH:0.0,0.0,0', 'FINISH:10.12,-5.34,0', 'FINISH:3.2,1.5,90; MID:1,2,0', 'finish : 1.5, -2 , 45 ',
             'A:1,2', 'FINISH:1,2,0;', ' ;FINISH:-0.5,0.25,-90; B:3,4,180']


@pytest.mark.parametrize('line', OLD_LINES)
def test_old_goal_lines_parse_exactly_as_in_v2(line):
    new, old = parse_goals(line), parse_goals_v2(line)
    assert new == old
    assert all(len(g) == 3 for g in new.values())         # no 4th number appears out of nothing


def test_fourth_number_is_the_goals_own_tolerance():
    g = parse_goals('FINISH:10.12,-5.34,0; ENTRANCE:1.000,1.980,90.0,10; G2:3,4,45,180')
    assert g['FINISH'] == (10.12, -5.34, 0.0)
    assert g['ENTRANCE'][:2] == (1.0, 1.98) and g['ENTRANCE'][2] == pytest.approx(math.pi / 2)
    assert g['ENTRANCE'][3] == 10.0 and g['G2'][3] == 180.0
    assert goal_tol_deg(g['ENTRANCE'], P) == 10.0
    assert goal_tol_deg(g['FINISH'], P) == P.goal_heading_tol_deg == 180.0     # the default stays 180


def room():
    g = np.zeros((60, 80), dtype=bool)                      # 4 m x 3 m, walls all round
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = True
    return gridmap.GridMap(80, 60, 0.05, 0.0, 0.0, np.where(g, 100, 0).ravel(), P)


START = (1.0, 1.5, 0.0)


def end_heading_deg(res):
    return math.degrees(res.path[-1][2])


def test_taught_goal_is_reached_within_its_own_tolerance():
    # straight ahead the robot would arrive facing 0 deg; the taught goal asks for 90 deg within 10
    res = HybridAStar(room(), P).plan(START, (3.0, 1.5, math.radians(90.0), 10.0))
    assert res.ok, res.reason
    assert abs(wrap(math.radians(end_heading_deg(res) - 90.0))) <= math.radians(10.0) + 1e-6
    end = res.path[-1]
    assert math.hypot(end[0] - 3.0, end[1] - 1.5) <= P.goal_tol_m + 1e-6


def test_goal_without_tolerance_keeps_any_heading_as_today():
    # the same spot from tape numbers (heading 0 written, no 4th number) still plans, any heading counts
    for heading in (0.0, 90.0):
        res = HybridAStar(room(), P).plan(START, (3.0, 1.5, math.radians(heading)))
        assert res.ok, res.reason
        assert abs(end_heading_deg(res)) < 30.0               # it simply drives straight in


def test_goal_tolerance_overrides_the_setting_both_ways():
    p = Params()
    p.goal_heading_tol_deg = 10.0
    goal = (3.0, 1.5, math.radians(90.0))
    tight = HybridAStar(room(), p).plan(START, goal)
    assert tight.ok and abs(end_heading_deg(tight) - 90.0) <= 10.0 + 1e-6
    free = HybridAStar(room(), p).plan(START, goal + (180.0,))    # this goal: any heading
    assert free.ok and abs(end_heading_deg(free)) < 30.0


def test_tape_goal_with_heading_0_still_plans_round_a_corner():
    g = np.zeros((60, 80), dtype=bool)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = True
    g[:40, 40:42] = True                                    # a wall: the goal is round its end, facing north
    gm = gridmap.GridMap(80, 60, 0.05, 0.0, 0.0, np.where(g, 100, 0).ravel(), P)
    res = HybridAStar(gm, P).plan((1.0, 1.0, math.pi / 2), (3.0, 1.0, 0.0))
    assert res.ok, res.reason


# the planner node: the tolerance reaches the plan, the log and the screen

def test_node_takes_a_taught_goal_and_logs_its_tolerance(tmp_path):
    from fake_world import World, sim_nav
    taught = 'G1:%.3f,%.3f,0.0,10' % sim_nav.FINISH[:2]
    w = World(tmp_path, goals='FINISH:%.2f,%.2f,0; %s' % (sim_nav.FINISH[:2] + (taught,)))
    assert set(w.planner.goals) == {'FINISH', 'G1'} and w.planner.goals['G1'][3] == 10.0
    w.run_to(P.goal_hold_s + 0.5)
    w.go('g1')
    w.run(200.0, until=lambda: w.state() in ('ARRIVED', 'NO_PATH'))
    w.close()
    assert w.state() == 'ARRIVED'
    assert any('goal G1: (7.00, 5.00), heading 0 deg within 10 deg' in ln for ln in w.lines(w.planner))
    assert abs(math.degrees(wrap(w.pose[2]))) <= 10.0 + 5.0     # planned within 10, the follower adds a little
    rows = [ln.split(',') for ln in open(w.planner.log.path).read().splitlines()]
    goal_row = [r for r in rows if r[1] == 'goal'][0]
    assert goal_row[2:] == ['G1', '7.0', '5.0', '0.0', '10.0']
    path = [ln.split(',') for ln in open(w.planner.log.path.replace('_planner.csv', '_path1.csv'))][1:]
    assert abs(math.degrees(wrap(float(path[-1][2])))) <= 10.0 + 1e-6


def test_node_logs_the_default_tolerance_for_an_old_goal(tmp_path):
    from fake_world import World
    w = World(tmp_path)
    w.run_to(P.goal_hold_s + 0.5)
    w.go()
    w.run(1.0)
    w.close()
    rows = [ln.split(',') for ln in open(w.planner.log.path).read().splitlines()]
    assert [r for r in rows if r[1] == 'goal'][0][6] == '180.0'
    assert any(ln.startswith('goal FINISH: (7.00, 5.00)') and 'within' not in ln for ln in w.lines(w.planner))
