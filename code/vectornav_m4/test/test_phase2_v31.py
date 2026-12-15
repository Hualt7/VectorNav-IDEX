"""v3.1 Phase 2: the passage maths with the map's guess, then whole runs of our nodes in the fake passage world
(waypoint -> APPROACH -> FIND_DOT -> PASSAGE -> FINISHED). Numbers for PAS-01, PAS-03 and PAS-04 come from the
same simulator (tools/sim_passage.py), with box walls as on the open floor since 21 Nov."""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))

import fake_passage as fp  # noqa: E402
import sim_passage as sp  # noqa: E402
from vectornav_m4 import passage  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402


def robot_params(**kw):
    p = Params()
    p.rear_axle_x_m = -0.020            # the robot's own yaml since 9 Nov
    for k, v in kw.items():
        setattr(p, k, v)
    return p


# --- maths ---------------------------------------------------------------------------------------------------

def test_lidar_offset_comes_from_the_rear_axle_unless_set():
    assert passage.lidar_x(robot_params()) == pytest.approx(0.0104, abs=1e-4)
    assert passage.lidar_x(Params()) == pytest.approx(0.0754, abs=1e-4)        # the M3 numbers still fit
    assert passage.lidar_x(robot_params(lidar_x_from_axle_m=0.05)) == 0.05


def test_map_guess_from_the_waypoint_points_at_the_passage():
    p = robot_params()
    psg = sp.Passage(entrance=(2.0, 1.0), psi=math.radians(45))
    e = psg.waypoint(back_m=p.body_front_m)                     # taught: front at mark E
    g = passage.map_prior(psg.waypoint(1.00), e, p)
    assert g.source == 'map' and g.n_left == g.n_right == 0
    assert g.theta == pytest.approx(0.0, abs=1e-9) and g.centre == pytest.approx(0.0, abs=1e-9)
    assert g.x_in == pytest.approx(1.00) and g.x_out == pytest.approx(1.60)
    assert g.width == pytest.approx(0.25)
    # 0.10 m left of the line, turned 15 deg left: the line is right of us and points right
    g = passage.map_prior(psg.waypoint(1.00, 0.10, 15.0), e, p)
    assert g.theta == pytest.approx(math.radians(-15.0))
    assert g.side_error(0.0) == pytest.approx(0.10, abs=1e-9)
    assert passage.map_prior(None, e, p) is None and passage.map_prior((0, 0, 0), None, p) is None


def test_a_fit_must_agree_with_the_map_guess():
    p = robot_params()
    g = passage.Walls(0.0, 0.125, -0.125, 1.0, 1.6, 0, 0, source='map')
    near = passage.Walls(math.radians(8), 0.20, -0.05, 1.0, 1.6, 5, 5)
    far = passage.Walls(0.0, 0.40, 0.15, 1.0, 1.6, 5, 5)
    turned = passage.Walls(math.radians(25), 0.125, -0.125, 1.0, 1.6, 5, 5)
    assert passage.agrees(near, g) and passage.agrees(far, None)
    assert not passage.agrees(far, g) and not passage.agrees(turned, g)
    # a kept fit that no longer agrees is dropped with the next scan
    c = passage.Control(p)
    c.walls, c.walls_t = far, 0.0
    c.set_prior(g, 0.05)
    c.update_walls(np.zeros((0, 2)), 0.1)
    assert c.walls is None and c.active(0.1) is g


def test_the_map_guess_steers_when_the_lidar_sees_no_walls():
    p = robot_params()
    c = passage.Control(p)
    assert c.active(0.0) is None
    g = passage.Walls(0.0, 0.025, -0.225, 1.0, 1.6, 0, 0, source='map')       # the line is 0.10 m to the right
    c.set_prior(g, 0.0)
    c.update_walls(np.zeros((0, 2)), 0.0)
    w = c.active(0.05)
    assert w is g
    v, wz = c.command(0.05, w)
    assert v == pytest.approx(p.pass_speed_mps) and wz < 0.0                   # steers right, towards the line
    v, _ = c.command(0.10, w, 0.05)
    assert v == 0.05
    assert not c.at_entrance(w)
    assert c.active(0.05 + p.pass_lost_s + 0.1) is None                        # an old guess is not used
    c.forget()
    assert c.walls is None and c.prior is None


def sweep(cases, thick, p, taught=(0.0, 0.0), amcl=(0.02, 1.0), width=0.25, seeds=(0,)):
    out = []
    for side, turn in cases:
        for seed in seeds:
            psg = sp.Passage(entrance=(2.0, 1.0), psi=math.radians(45), thick=thick, width=width)
            e = tuple(psg.waypoint(back_m=p.body_front_m, side_m=taught[0], turn_deg=taught[1]))
            out.append(((side, turn, seed), sp.run('t', psg, psg.waypoint(1.00, side, turn), p=p, seed=seed,
                                                   entrance_goal=e, amcl_sd=amcl)))
    return out


@pytest.mark.parametrize('thick', [0.0, 0.15])
def test_box_or_board_passage_from_offset_and_turned_waypoints(thick):
    # the waypoint as the planner leaves it: up to 0.25 m beside the line or 15 deg turned; ENTRANCE taught 0.03 m
    # and 5 deg off; AMCL 0.04 m and 2 deg off
    p = robot_params()
    cases = [(0.0, 0.0), (0.10, 15.0), (0.10, -15.0), (-0.25, 0.0), (0.15, -10.0)]
    for case, r in sweep(cases, thick, p, taught=(0.03, 5.0), amcl=(0.04, 2.0)):
        assert r['state'] == 'FINISHED' and r['touches'] == 0, (case, r['state'], r['touches'])
        assert r['worst']['bumper'] <= 0.03, case
        assert r['sources'].get(('PASSAGE', 'lidar'), 0) > 0                  # the walls steer in the passage


def test_pas01_pas03_pas04_numbers_in_the_simulator():
    """PAS-01: 0.02 m off the line at the entrance; PAS-03: about 4 deg turned; PAS-04: 0.29 m passage, 0.03 m off.
    Pass limits of the M6 table: no touch, bumper gap at least 0.01 m each side (robot 0.19 m wide)."""
    p = robot_params()
    for width, side, turn in ((0.25, 0.02, 0.0), (0.25, -0.02, 0.0), (0.25, 0.0, 4.0), (0.25, 0.0, -4.0),
                              (0.29, 0.03, 0.0), (0.29, -0.03, 0.0)):
        psg = sp.Passage(entrance=(2.0, 1.0), psi=math.radians(45), thick=0.15, width=width)
        start = psg.waypoint(back_m=p.body_front_m, side_m=side, turn_deg=turn)   # bumper at the entrance
        e = tuple(psg.waypoint(back_m=p.body_front_m))
        r = sp.run('pas', psg, start, p=p, entrance_goal=e)
        assert r['state'] == 'FINISHED' and r['touches'] == 0, (width, side, turn)
        half_gap = 0.5 * width - p.body_half_width_m - r['worst']['bumper']
        assert half_gap >= 0.0095, (width, side, turn, half_gap)       # never worse than the start


# --- whole runs of our nodes ---------------------------------------------------------------------------------

def run_world(tmp_path, start_side=0.0, start_turn=0.0, seconds=90.0, **kw):
    psg = kw.pop('psg', None) or fp.make_passage()
    w = fp.PassageWorld(tmp_path, psg=psg, start=psg.waypoint(1.00, start_side, start_turn), **kw)
    w.run(6.0)                                      # the planner drops goals in its first 5 s
    w.go('WAYPOINT')
    states = []
    w.run(seconds, until=lambda: (states.append(w.state()) or False) or w.state() in ('FINISHED', 'NO_PATH'))
    return w, states


def test_walk_through_from_the_waypoint(tmp_path):
    w, states = run_world(tmp_path)
    assert w.state() == 'FINISHED'
    assert [s for _, s in w.statuses] == ['approach_done', 'target_reached']
    assert w.touches == 0
    err_m, err_deg = w.entrance_error()
    assert err_m <= 0.02 and err_deg <= 3.0
    assert 0.15 <= w.bumper_to_board() <= 0.30
    assert all(s in states for s in ('APPROACH', 'FIND_DOT', 'PASSAGE'))
    assert max(w.worst.values()) <= 0.02


def test_offset_turned_start_and_phase1_fits_do_not_end_the_approach(tmp_path):
    # the planner drives to the waypoint first; scans from that drive must not count as the passage
    w, states = run_world(tmp_path, 0.10, -15.0)
    assert w.state() == 'FINISHED' and w.touches == 0
    assert states.count('APPROACH') * fp.DT >= 2.0                     # it really drove the approach
    err_m, err_deg = w.entrance_error()
    assert err_m <= 0.02 and err_deg <= 3.0


def test_red_square_beside_the_dot_is_not_taken(tmp_path):
    w, _ = run_world(tmp_path, square=True)
    assert w.state() == 'FINISHED' and w.touches == 0


def test_no_dot_keeps_the_robot_out_of_the_passage(tmp_path):
    w, states = run_world(tmp_path, dot=False, square=True, seconds=40.0)
    assert 'PASSAGE' not in states
    assert w.planner.ms.p2_result == 'dot not found'
    assert any('DOT NOT FOUND' in ln for ln in w.lines(w.planner))


def test_hold_at_the_entrance_until_release(tmp_path):
    w, states = run_world(tmp_path, phase2_auto=False, seconds=30.0)
    assert w.state() == 'HOLD' and not w.moving()
    w.release()
    w.run(40.0, until=lambda: w.state() == 'FINISHED')
    assert w.state() == 'FINISHED' and w.touches == 0


def test_without_an_entrance_goal_the_waypoint_gives_the_guess(tmp_path):
    psg = fp.make_passage()
    wp = psg.waypoint(1.00)
    goals = 'WAYPOINT:%.3f,%.3f,%.1f,10' % (wp[0], wp[1], math.degrees(wp[2]))
    w, _ = run_world(tmp_path, psg=psg, goals=goals)
    e = psg.waypoint(fp.P.body_front_m)                     # the front on the entrance line
    assert w.passage.entrance[:2] == pytest.approx((e[0], e[1]), abs=1e-3)
    assert w.state() == 'FINISHED' and w.touches == 0


def test_first_fit_never_uses_one_wall_alone():
    p = robot_params()
    # one long straight wall 0.30 m left of the robot, nothing else: no passage
    xs = np.linspace(0.2, 2.0, 60)
    pts = np.column_stack((xs, np.full_like(xs, 0.30)))
    assert passage.find_walls(pts, p, None) is None
    w = passage.Walls(0.0, 0.30, 0.05, 0.1, 2.0, 60, 0, single=True)
    assert not passage.Control(p).at_entrance(w)


def test_entrance_goal_from_the_waypoint_as_taught_on_the_sheet():
    from vectornav_m4 import passage_node
    p = robot_params()
    psg = sp.Passage(entrance=(2.0, 1.0), psi=math.radians(45))
    e = psg.waypoint(back_m=p.body_front_m)
    got = passage_node.entrance_goal({'WAYPOINT': tuple(psg.waypoint(1.00))}, p)
    assert got == pytest.approx(tuple(e), abs=1e-9)
    assert passage_node.entrance_goal({'ENTRANCE': tuple(e), 'WAYPOINT': (0, 0, 0)}, p) == tuple(e)
    assert passage_node.entrance_goal({'FINISH': (0, 0, 0)}, p) is None
