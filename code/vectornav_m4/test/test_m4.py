"""Offline tests: python3 -m pytest -q test/"""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))

from vectornav_m4 import arbiter, astar, camera, dubins, follower, gridmap, mission, watch  # noqa: E402
from vectornav_m4.geometry import cmd_to_real_curvature, curvature_to_cmd, steer_to_wz, wrap  # noqa: E402
from vectornav_m4.hybrid_astar import HybridAStar  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402
import sim_nav  # noqa: E402

P = Params()


def empty_map(w=80, h=60, walls=True):
    g = np.zeros((h, w), dtype=bool)
    if walls:
        g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = True
    return g


def gm_from(g, p=P):
    return gridmap.GridMap(g.shape[1], g.shape[0], 0.05, 0.0, 0.0, np.where(g, 100, 0).ravel(), p)


# geometry and settings

def test_body_circles_and_inflation():
    assert P.circle_x == pytest.approx((0.015, 0.135))
    assert P.body_r == pytest.approx(0.1124, abs=1e-3)
    assert P.inflate_m == pytest.approx(0.1624, abs=1e-3)


def test_plan_example_pure_pursuit_numbers():
    # plan PDF: look-ahead point 20 deg left, Ld 0.35 -> kappa 1.95 (R 0.51 m). The PDF's 22 deg used
    # the single 0.70 gain; the 2 Nov steer table (20 deg -> 0.65 m, 28 deg -> 0.40 m) gives 23.5 deg.
    kappa = 2 * math.sin(math.radians(20)) / 0.35
    assert kappa == pytest.approx(1.954, abs=1e-3)
    v, wz = curvature_to_cmd(0.15, kappa, P)
    assert wz == pytest.approx(0.449, abs=0.01)
    delta = math.atan(P.wheelbase_cmd_m * wz / v)
    assert math.degrees(delta) == pytest.approx(23.5, abs=0.3)


def test_curvature_cap_is_28_deg():
    v, wz = curvature_to_cmd(0.15, 50.0, P)
    assert math.degrees(math.atan(P.wheelbase_cmd_m * wz / v)) == pytest.approx(28.0, abs=0.01)


def test_never_exact_zero_wz_while_moving():
    assert steer_to_wz(0.15, 0.0, 0.145) != 0.0
    assert curvature_to_cmd(-0.15, 0.0, P)[1] != 0.0


# map

def test_distance_transform_matches_brute_force():
    rng = np.random.default_rng(3)
    occ = rng.random((40, 50)) < 0.04
    d = gridmap.distance_transform(occ)
    ys, xs = np.nonzero(occ)
    gy, gx = np.mgrid[0:40, 0:50]
    bf = np.min(np.hypot(gy[..., None] - ys, gx[..., None] - xs), axis=2)
    assert np.allclose(d, bf, atol=1e-4)


def test_marks_add_and_fade():
    gm = gm_from(empty_map())
    before = gm.dist_at(2.0, 1.5)
    gm.add_marks([(2.0, 1.5)], now=0.0)
    assert gm.dist_at(2.0, 1.5) == 0.0
    assert gm.dist_at(2.2, 1.5) == pytest.approx(0.175, abs=0.03)
    gm.expire_marks(now=100.0, keep_s=60.0)
    assert gm.dist_at(2.0, 1.5) == pytest.approx(before)
    assert gm.static_dist_at(2.0, 1.5) == pytest.approx(before)


def test_unknown_counts_as_obstacle():
    data = np.zeros((20, 20), dtype=int)
    data[10, 10] = -1
    gm = gridmap.GridMap(20, 20, 0.05, 0, 0, data.ravel(), P)
    assert gm.dist_at(0.525, 0.525) == 0.0


# Dubins

@pytest.mark.parametrize('seed', range(20))
def test_dubins_ends_at_goal(seed):
    rng = np.random.default_rng(seed)
    q0 = (0.0, 0.0, rng.uniform(-math.pi, math.pi))
    q1 = (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-math.pi, math.pi))
    path = dubins.shortest(q0, q1, 0.45)
    pts = dubins.sample(q0, path, 0.45, 0.05)
    end = pts[-1]
    assert math.hypot(end[0] - q1[0], end[1] - q1[1]) < 1e-6
    assert abs(wrap(end[2] - q1[2])) < 1e-6
    steps = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    assert steps <= path[0] + 1e-6


def test_dubins_straight_line():
    path = dubins.shortest((0, 0, 0), (2, 0, 0), 0.45)
    assert path[0] == pytest.approx(2.0)


# Hybrid A*

@pytest.fixture(scope='module')
def lab():
    gm = gridmap.GridMap(sim_nav.W, sim_nav.H, sim_nav.RES, 0, 0, sim_nav.to_occupancy(sim_nav.make_lab()), P)
    planner = HybridAStar(gm, P)
    return gm, planner, planner.plan(sim_nav.START, sim_nav.FINISH)


def test_hybrid_astar_finds_path_through_the_u(lab):
    gm, planner, res = lab
    assert res.ok and res.time_s < 3.0
    end = res.path[-1]
    assert math.hypot(end[0] - sim_nav.FINISH[0], end[1] - sim_nav.FINISH[1]) <= P.goal_tol_m + 1e-6
    # it starts facing into the U, so it has to drive round it: longer than the straight line
    assert res.length_m > math.hypot(sim_nav.FINISH[0] - sim_nav.START[0], sim_nav.FINISH[1] - sim_nav.START[1]) + 3


def test_hybrid_astar_path_keeps_the_margin(lab):
    gm, planner, res = lab
    s = 0.0
    for a, b in zip(res.path, res.path[1:]):
        s += math.hypot(b[0] - a[0], b[1] - a[1])
        need = planner.relaxed if s < P.start_relax_m else P.inflate_m
        assert planner.clearance(*b[:3]) >= need - 1e-6


def test_hybrid_astar_never_turns_tighter_than_plan_radius(lab):
    _, _, res = lab
    for a, b in zip(res.path, res.path[1:]):
        ds = math.hypot(b[0] - a[0], b[1] - a[1])
        if ds > 1e-6:
            # chord is a hair shorter than the arc, so allow 1%
            assert abs(wrap(b[2] - a[2])) / ds <= 1.01 / P.plan_radius_m


def test_astar_ignores_heading_so_drives_out_backwards(lab):
    gm, _, res = lab
    a = astar.plan(gm, sim_nav.START, sim_nav.FINISH, P)
    assert a.ok and a.length_m < res.length_m
    # its first move is east, behind the robot that faces west: the car cannot do that
    assert math.cos(a.path[1][2]) > 0.5


def test_goal_inside_wall_and_start_blocked():
    g = empty_map()
    g[30, 40] = True
    gm = gm_from(g)
    pl = HybridAStar(gm, P)
    assert pl.plan((1.0, 1.0, 0.0), (2.025, 1.525, 0.0)).reason == 'goal_blocked'
    assert pl.plan((2.0, 1.525, 0.0), (3.0, 2.0, 0.0)).reason == 'start_blocked'


def test_no_path_when_wall_cuts_the_room():
    g = empty_map()
    g[:, 40] = True
    pl = HybridAStar(gm_from(g), P)
    assert pl.plan((0.8, 1.5, 0.0), (3.2, 1.5, 0.0)).reason == 'no_path'


# follower

def test_follower_converges_to_straight_path_and_stops():
    path = [(0.05 * i, 0.0, 0.0, 0.0) for i in range(60)]
    pp = follower.PurePursuit(P)
    pp.set_path(path)
    x, y, yaw = 0.0, 0.10, 0.0
    status = follower.DRIVING
    for _ in range(600):
        v, wz, status, _ = pp.step((x, y, yaw))
        if status != follower.DRIVING:
            break
        k = cmd_to_real_curvature(v, wz, P)   # what the real robot does with that command
        x += 0.137 * math.cos(yaw) * 0.05
        y += 0.137 * math.sin(yaw) * 0.05
        yaw += 0.137 * k * 0.05
    assert status == follower.ARRIVED
    assert abs(y) < 0.03 and x > 2.85


def test_follower_reports_off_path():
    pp = follower.PurePursuit(P)
    pp.set_path([(0.05 * i, 0.0, 0.0, 0.0) for i in range(60)])
    assert pp.step((0.5, 0.5, 0.0))[2] == follower.OFF_PATH


def test_backup_goes_straight_back_then_reports():
    pp = follower.PurePursuit(P)
    v, wz, st = pp.backup_step((1.0, 1.0, 0.0))
    assert v < 0 and st == follower.DRIVING
    assert pp.backup_step((0.74, 1.0, 0.0))[2] == follower.BACKED_UP


# LiDAR watch

def test_blocking_points_ignore_walls_and_find_block():
    g = empty_map()
    gm = gm_from(g)
    path = [(0.5 + 0.05 * i, 1.5, 0.0, 0.0) for i in range(50)]
    pts = np.array([[1.3, 1.52], [1.3, 1.48], [1.32, 1.5], [1.31, 1.45],   # block on the path
                     [1.3, 2.0],                                             # off the path
                     [1.5, 0.02]])                                           # the wall
    bp = watch.blocking_points(pts, gm, path, 0, P)
    assert len(bp) == 4
    gm.add_marks([tuple(q) for q in bp], 0.0)
    assert len(watch.blocking_points(pts, gm, path, 0, P)) == 0     # already known


def test_block_detector_needs_two_scans():
    d = watch.BlockDetector(P)
    assert not d.update(5)
    assert d.update(4)
    d.reset()
    assert not d.update(3)


def test_scan_to_map_and_rear_clear():
    ranges = np.full(450, np.inf)
    ranges[0] = 0.30                       # angle -180 deg: straight behind the laser
    pts = watch.scan_to_map(ranges, -math.pi, 2 * math.pi / 450, (1.075, 1.0, 0.0), P)
    assert pts[0] == pytest.approx([0.775, 1.0], abs=1e-6)
    assert not watch.rear_clear(pts, (1.0, 1.0, 0.0), P)
    assert watch.rear_clear(pts + [0.0, 0.5], (1.0, 1.0, 0.0), P)


def test_scan_beams_on_a_10cm_block_at_1m():
    hit = math.degrees(math.atan(0.10 / 1.0)) / (360 / 450)
    assert hit > P.watch_min_points


# camera

def depth_scene(dist=None, w=640, h=480, fx=589.0):
    """Level camera 0.113 m up: floor everywhere below the horizon, optional wall at dist."""
    cx, cy = w / 2, h / 2
    z = np.zeros((h, w), dtype=np.float32)
    v = np.arange(h)[:, None] + 0 * np.arange(w)[None, :]
    below = v > cy + 1
    z[below] = (0.113 * fx / (v[below] - cy))
    if dist is not None:
        z = np.where((z == 0) | (z > dist), dist, z)
    return z.astype(np.float32), fx, fx, cx, cy


def test_camera_floor_only_is_clear():
    a = camera.analyse(*depth_scene(), P)
    assert a['n_close'] == 0 and a['n_near'] == 0


def test_camera_wall_at_20cm_stops_and_marks():
    a = camera.analyse(*depth_scene(0.20), P)
    assert a['n_close'] >= P.cam_min_pixels
    assert a['nearest_m'] == pytest.approx(0.20, abs=0.01)
    assert len(a['points']) > 0 and np.all(a['points'][:, 0] < 0.21)


def test_camera_low_block_under_lidar_is_seen():
    z, fx, fy, cx, cy = depth_scene()
    # a 5 cm tall box face 0.22 m ahead, 10 cm wide
    for v in range(z.shape[0]):
        for u in range(int(cx - 0.05 * fx / 0.22), int(cx + 0.05 * fx / 0.22)):
            Y = (v - cy) * 0.22 / fy
            if 0.113 - 0.05 <= Y <= 0.113:
                z[v, u] = 0.22
    a = camera.analyse(z, fx, fy, cx, cy, P)
    assert a['n_close'] >= P.cam_min_pixels


def test_guard_hysteresis_and_no_depth_is_not_clear():
    g = camera.Guard(P)
    blocked = {'n_close': 5000, 'n_near': 5000, 'valid_frac': 0.9}
    far = {'n_close': 0, 'n_near': 0, 'valid_frac': 0.9}
    empty = {'n_close': 0, 'n_near': 0, 'valid_frac': 0.0}
    assert g.update(blocked, 0.0)
    assert g.update(far, 0.1) and g.update(far, 0.6)
    assert not g.update(far, 1.2)
    assert g.update(blocked, 1.3)
    assert g.update(empty, 2.0) and g.update(empty, 4.0)     # black or glossy: stays stopped
    assert g.no_image(10.0, 9.0)


# arbiter

ALIVE = dict(watch_ok=True, state_ok=True, pose_ok=True)     # LiDAR watch, planner and pose all fresh


def test_arbiter_priorities():
    ok = dict(now=1.0, p=P, cmd=(0.15, 0.1), cmd_t=0.95, state='DRIVING', **ALIVE)
    assert arbiter.arbitrate(**ok) == (0.15, 0.1, 'follow')
    assert arbiter.arbitrate(**ok, estop=True)[2] == 'estop'
    assert arbiter.arbitrate(**ok, cam_stop=True)[2] == 'camera'
    assert arbiter.arbitrate(**{**ok, 'state': 'REPLANNING'})[2] == 'state'
    assert arbiter.arbitrate(**{**ok, 'cmd_t': 0.1})[2] == 'timeout'
    back = dict(now=1.0, p=P, cmd=(-0.15, 0.0), cmd_t=0.95, state='BACKING_UP', **ALIVE)
    assert arbiter.arbitrate(**back, cam_stop=True)[2] == 'follow'     # camera only blocks forward
    assert arbiter.arbitrate(**back, rear_ok=False)[2] == 'rear'


def test_arbiter_needs_lidar_watch_planner_and_pose():
    fwd = dict(now=1.0, p=P, cmd=(0.15, 0.1), cmd_t=0.95, state='DRIVING')
    back = dict(now=1.0, p=P, cmd=(-0.15, 0.0), cmd_t=0.95, state='BACKING_UP')
    for base in (fwd, back):
        # left out = stop: nobody drives by forgetting to pass one
        assert arbiter.arbitrate(**base)[:2] == (0.0, 0.0)
        assert arbiter.arbitrate(**base, **ALIVE)[2] == 'follow'
        for name, why in (('state_ok', 'planner'), ('watch_ok', 'lidar'), ('pose_ok', 'pose')):
            assert arbiter.arbitrate(**base, **{**ALIVE, name: False}) == (0.0, 0.0, why)
    # standing still on purpose keeps its old reason, so the idle log line stays "state"
    assert arbiter.arbitrate(now=1.0, p=P, state='WAIT')[2] == 'state'
    assert arbiter.arbitrate(**{**fwd, 'state': 'REPLANNING'}, state_ok=False)[2] == 'state'


# whole loop in the made-up lab

@pytest.mark.parametrize('name', ['A_clear', 'B_tall_block', 'C_low_block'])
def test_sim_reaches_goal_without_touching(name):
    r = sim_nav.run(name, **sim_nav.SCENARIOS[name])
    assert r['state'] == mission.ARRIVED
    assert r['goal_err_m'] < 0.20 and r['touch_steps'] == 0 and r['time_s'] < 180
    if name != 'A_clear':
        assert r['replans'] >= 1


def test_sim_door_shut_gives_no_path_and_no_touch():
    r = sim_nav.run('D_door_shut', **sim_nav.SCENARIOS['D_door_shut'])
    assert r['state'] == mission.NO_PATH and r['touch_steps'] == 0


def test_sim_with_localisation_noise():
    r = sim_nav.run('A_noise', pose_noise=0.02, seed=1)
    assert r['state'] == mission.ARRIVED and r['touch_steps'] == 0


def test_steer_trim_shifts_straight_command():
    from vectornav_m4.params import Params
    import math
    p = Params()
    p.steer_trim_deg = 0.9
    v, wz = curvature_to_cmd(0.15, 0.0, p)
    assert abs(math.degrees(math.atan(wz * p.wheelbase_cmd_m / v)) - 0.9) < 1e-6


def test_steer_table_matches_circle_tests():
    import math
    from vectornav_m4.params import Params
    p = Params()
    for deg, radius in ((10.0, 1.05), (20.0, 0.65), (28.0, 0.40)):
        v, wz = curvature_to_cmd(0.15, 1.0 / radius, p)
        assert abs(math.degrees(math.atan(wz * p.wheelbase_cmd_m / v)) - deg) < 1e-6
        assert abs(1.0 / cmd_to_real_curvature(v, wz, p) - radius) < 1e-6
    # tighter than the robot can do: clamped to max_steer_deg
    v, wz = curvature_to_cmd(0.15, 1.0 / 0.25, p)
    assert abs(math.degrees(math.atan(wz * p.wheelbase_cmd_m / v)) - p.max_steer_deg) < 1e-6
    # straight stays straight (tiny nonzero wz for Hiwonder's servo)
    assert curvature_to_cmd(0.15, 0.0, p)[1] == 1e-6


def test_guard_real_lab_view_and_dropouts():
    # 2 Nov lab: a normal view has only 0.23 valid pixels; a 0.5 s camera gap must not hold the stop
    g = camera.Guard(P)
    lab = {'n_close': 0, 'n_near': 0, 'valid_frac': 0.23}
    box = {'n_close': 5000, 'n_near': 5000, 'valid_frac': 0.5}
    assert g.no_image(0.0, None)                       # before the first frame: stopped
    assert g.reason == 'no_image'
    assert g.update(lab, 0.1) and not g.update(lab, 1.2)   # clears after cam_release_s
    assert not g.no_image(1.7, 1.2)                    # a 0.5 s gap is tolerated now
    assert g.no_image(2.3, 1.2) and g.reason == 'no_image'
    assert g.update(box, 2.4) and g.reason == 'close'  # a box during a hold becomes a new close stop
    assert g.no_image(9.0, 2.4) and g.reason == 'close'
    assert g.update(lab, 10.0)                        # clear view starts the 1 s release timer
    assert not g.update(lab, 11.1)
    assert g.reason is None
