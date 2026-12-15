"""v3 driving: the low stop in the arbiter, cruise speed with its slow down, and the LiDAR near flag.

Rules under test (shared brief, 18 Nov):
- low_mode stop or full: forward is 0 while /vn/low_stop is true, older than low_stale_s or never came. Reverse may
  pass. low_mode off ignores the low flags.
- cruise_mps only on a nearly straight path far from the goal. The arbiter cuts forward speed above speed_mps back
  to speed_mps while any near flag is true, old or never came, and keeps the curvature.
"""
import math
import os

import numpy as np
import pytest

from fake_world import DT, P, World, fake_ros, sim_nav
from vectornav_m4 import arbiter, arbiter_node, follower, gridmap, lidar_watch_node, mission, watch
from vectornav_m4.geometry import cmd_to_real_curvature, curvature_to_cmd
from vectornav_m4.params import Params

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

ALIVE = dict(watch_ok=True, state_ok=True, pose_ok=True)
GO_T = P.goal_hold_s + 0.5


def cruise(**kw):
    p = Params(cruise_mps=0.25)
    for k, v in kw.items():
        setattr(p, k, v)
    return p


# arbiter rules (pure function)

@pytest.mark.parametrize('mode', ['stop', 'full'])
def test_low_flag_stops_forward_and_lets_reverse_pass(mode):
    p = Params(low_mode=mode)
    fwd = dict(now=1.0, p=p, cmd=(0.15, 0.1), cmd_t=0.95, state='DRIVING', **ALIVE)
    back = dict(now=1.0, p=p, cmd=(-0.15, 0.0), cmd_t=0.95, state='BACKING_UP', **ALIVE)
    assert arbiter.arbitrate(**fwd, low_stop=True) == (0.0, 0.0, 'low')
    assert arbiter.arbitrate(**fwd, low_stop=False) == (0.15, 0.1, 'follow')
    assert arbiter.arbitrate(**fwd) == (0.0, 0.0, 'low')            # left out = stop
    assert arbiter.arbitrate(**back, low_stop=True) == (-0.15, 0.0, 'follow')
    assert arbiter.arbitrate(**{**fwd, 'cmd_t': 0.1}, low_stop=True)[2] == 'low'    # no fresh command: stop too


def test_low_mode_off_ignores_the_flag():
    for off in ('off', 'OFF', ' Off ', False, 'false'):     # an unquoted off in a ROS yaml arrives as false
        p = Params(low_mode=off)
        assert not arbiter.low_on(p)
        assert arbiter.arbitrate(1.0, p, state='DRIVING', cmd=(0.15, 0.1), cmd_t=0.95, low_stop=True,
                                 **ALIVE) == (0.15, 0.1, 'follow')
    for on in ('stop', 'full', 'Full', 'stpo'):              # a typo counts as on: it stops, it never drives blind
        assert arbiter.low_on(Params(low_mode=on))
    assert Params().low_mode == 'off'                        # a robot yaml without the line: off


def test_low_stop_sits_after_the_camera_and_before_the_rest():
    p = Params(low_mode='stop')
    ok = dict(now=1.0, p=p, cmd=(0.15, 0.1), cmd_t=0.95, state='DRIVING', low_stop=True, **ALIVE)
    assert arbiter.arbitrate(**ok, estop=True)[2] == 'estop'
    assert arbiter.arbitrate(**ok, twin=True)[2] == 'twin'
    assert arbiter.arbitrate(**ok, cam_stop=True)[2] == 'camera'
    assert arbiter.arbitrate(**{**ok, 'state': 'WAIT'})[2] == 'low'     # a dead cable shows while standing too
    assert arbiter.arbitrate(**{**ok, 'watch_ok': False})[2] == 'low'


# arbiter node: staleness, log, reason text

def arbiter_alone(tmp_path, **overrides):
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = dict({'log_dir': str(tmp_path), 'drive': True}, **overrides)
    fake_ros.Tf.frames = {'base_footprint': (2.0, 2.0, 0.0)}
    arb = arbiter_node.ArbiterNode()
    fake_ros.Clock.t = arbiter_node.START_HOLD_S    # past the first seconds, where a fresh arbiter never drives
    out = []
    fake_ros.Bus.subs.setdefault('/controller/cmd_vel', []).append(lambda m: out.append((m.linear.x, m.angular.z)))
    return arb, out


def feed(arb, seconds, v=0.15, wz=0.1, state='DRIVING', low=None, near=None):
    """Everything alive and clear, plus the low flag and the near flags given (None = not sent)."""
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = v, wz
    for _ in range(int(round(seconds / DT))):
        fake_ros.Clock.t += DT
        fake_ros.Bus.publish('/vn/state', String(data=state))
        fake_ros.Bus.publish('/vn/cmd_follow', cmd)
        fake_ros.Bus.publish('/vn/camera_stop', Bool(data=False))
        fake_ros.Bus.publish('/vn/watch_ok', Bool(data=True))
        fake_ros.Bus.publish('/vn/rear_clear', Bool(data=True))
        if low is not None:
            fake_ros.Bus.publish('/vn/low_stop', Bool(data=low))
        for name, flag in (near or {}).items():
            if flag is not None:
                fake_ros.Bus.publish('/vn/%s_near' % name, Bool(data=flag))
        arb.run_timers()


def log_rows(tmp_path):
    f = [f for f in os.listdir(tmp_path) if f.endswith('_arbiter.csv')][0]
    lines = open(os.path.join(tmp_path, f)).read().splitlines()
    head = lines[0].split(',')
    return head, [dict(zip(head, ln.split(','))) for ln in lines[1:]]


@pytest.mark.parametrize('mode', ['stop', 'full'])
def test_low_flag_true_silent_and_never_sent_stop(tmp_path, mode):
    arb, out = arbiter_alone(tmp_path, low_mode=mode)
    feed(arb, 1.0)                                   # never sent: stop
    assert set(out) == {(0.0, 0.0)} and arb.last_reason == 'low'
    feed(arb, 0.5, low=False)                        # fresh "clear": drives
    assert out[-1] == (0.15, 0.1) and arb.last_reason == 'follow'
    feed(arb, 0.5, low=True)                         # flag up: stop
    assert out[-1] == (0.0, 0.0) and arb.last_reason == 'low'
    feed(arb, 0.5, low=False)
    assert out[-1][0] == 0.15
    n = len(out)
    feed(arb, 1.0)                                   # the low node goes quiet: stop once low_stale_s has passed
    moving = [v for v, _ in out[n:]]
    assert moving[int(P.low_stale_s / DT) - 2] == 0.15 and moving[int(P.low_stale_s / DT) + 1] == 0.0
    assert arb.last_reason == 'low'
    n = len(out)
    feed(arb, 0.5, v=-0.15, wz=0.0, state='BACKING_UP')      # silent flag, reverse: passes
    assert set(out[n:]) == {(-0.15, 0.0)} and arb.last_reason == 'follow'
    arb.on_stop()
    lines = [ln[1] for ln in arb.logger.lines]
    assert 'drive: low (the low sensors went quiet, a dead cable is a stop too)' in lines
    assert 'drive: low (a low obstacle close in front)' in lines
    head, rows = log_rows(tmp_path)
    assert head[-3:] == ['low_stop', 'low_ok', 'slow'] and head[9] == 'why'
    # never sent, flag up, and quiet after a "clear": the log tells the three apart
    assert {(r['low_stop'], r['low_ok']) for r in rows if r['why'] == 'low'} == {('1', '0'), ('1', '1'), ('0', '0')}
    assert {r['low_ok'] for r in rows if r['why'] == 'follow' and float(r['v_out']) > 0} == {'1'}


def test_low_mode_off_with_a_silent_flag_drives(tmp_path):
    arb, out = arbiter_alone(tmp_path)               # the defaults: low_mode off
    feed(arb, 1.0)
    assert out[-1] == (0.15, 0.1) and arb.last_reason == 'follow'
    feed(arb, 0.5, low=True)                         # even a "stop" is ignored in mode off
    assert out[-1] == (0.15, 0.1)
    arb.on_stop()


# slow clamp

def test_clamp_keeps_curvature_and_only_lowers():
    p = cruise()
    for kappa in (0.0, 0.5, -0.8, 1.95, -3.0):
        v, wz = curvature_to_cmd(0.25, kappa, p)
        v2, wz2, clamped = arbiter.slow_clamp(v, wz, True, p)
        assert clamped and v2 == pytest.approx(p.speed_mps)
        # the same steering angle (1e-5 rad: a straight command keeps its tiny wz floor, see below)
        assert math.atan(wz2 * p.wheelbase_cmd_m / v2) == pytest.approx(math.atan(wz * p.wheelbase_cmd_m / v),
                                                                        rel=1e-9, abs=1e-5)
        assert cmd_to_real_curvature(v2, wz2, p) == pytest.approx(cmd_to_real_curvature(v, wz, p), rel=1e-9, abs=1e-5)
        assert abs(wz2) >= 1e-6                      # Hiwonder skips the servo on an exact 0
    rng = np.random.default_rng(4)
    for _ in range(500):
        v, wz, last = rng.uniform(-0.3, 0.4), rng.uniform(-1, 1), rng.uniform(0, 0.4)
        v2, wz2, _ = arbiter.slow_clamp(v, wz, bool(rng.integers(2)), p, last, rng.uniform(0, 0.2))
        assert abs(v2) <= abs(v) + 1e-12 and (v2 >= 0) == (v >= 0)
        assert abs(wz2) <= max(abs(wz), 1e-6) + 1e-12 and (wz2 >= 0) == (wz >= 0)
    assert arbiter.slow_clamp(0.15, 0.3, True, p) == (0.15, 0.3, False)       # speed_mps passes
    assert arbiter.slow_clamp(-0.15, 0.0, True, p) == (-0.15, 0.0, False)     # backing up passes
    assert arbiter.slow_clamp(0.25, 0.1, False, p) == (0.25, 0.1, False)      # nothing near, no history
    v, wz, c = arbiter.slow_clamp(0.25, 0.1, False, p, 0.15, 0.05)           # after a slow down: it climbs
    assert c and v == pytest.approx(0.15 + p.accel_mps2 * 0.05)


@pytest.mark.parametrize('flag', ['camera', 'watch', 'low'])
def test_each_near_flag_true_or_stale_slows_cruise(tmp_path, flag):
    mode = 'stop' if flag == 'low' else 'off'
    arb, out = arbiter_alone(tmp_path, cruise_mps=0.25, low_mode=mode)
    low = False if flag == 'low' else None
    clear = {'camera': False, 'watch': False, 'low': False if flag == 'low' else None}
    feed(arb, 1.0, v=0.25, wz=0.2, low=low, near=clear)
    assert out[-1] == pytest.approx((0.25, 0.2))                 # all clear and fresh: cruise passes
    feed(arb, 0.2, v=0.25, wz=0.2, low=low, near=dict(clear, **{flag: True}))
    assert out[-1] == pytest.approx((0.15, 0.12)) and arb.last_reason == 'follow'
    feed(arb, 1.0, v=0.25, wz=0.2, low=low, near=clear)
    assert out[-1] == pytest.approx((0.25, 0.2))                 # clear again (after the climb)
    n = len(out)
    feed(arb, 1.5, v=0.25, wz=0.2, low=low, near=dict(clear, **{flag: None}))     # this flag goes quiet
    after = [v for v, _ in out[n:]]
    k = int(round(P.near_timeout_s / DT))
    assert after[k - 2] == pytest.approx(0.25) and after[k + 1:] == pytest.approx([0.15] * len(after[k + 1:]))
    arb.on_stop()
    head, rows = log_rows(tmp_path)
    assert {r['slow'] for r in rows if float(r['v_out']) > 0.25 - 1e-6} == {'0'}     # full cruise: nothing held
    assert {r['slow'] for r in rows if float(r['v_in'] or 0) > 0.2 and float(r['v_out']) == 0.15} == {'1'}


def test_never_received_near_flags_hold_cruise_back(tmp_path):
    arb, out = arbiter_alone(tmp_path, cruise_mps=0.25)
    feed(arb, 2.0, v=0.25, wz=0.2)                   # nobody sends camera_near or watch_near
    assert set(round(v, 6) for v, _ in out) == {0.15}
    arb.on_stop()


def test_low_near_only_counts_when_low_mode_is_on(tmp_path):
    arb, out = arbiter_alone(tmp_path, cruise_mps=0.25)            # mode off: low_near never sent, still cruises
    feed(arb, 1.0, v=0.25, wz=0.0, near={'camera': False, 'watch': False})
    assert out[-1][0] == pytest.approx(0.25)
    arb.on_stop()
    arb, out = arbiter_alone(tmp_path, cruise_mps=0.25, low_mode='full')
    feed(arb, 1.0, v=0.25, wz=0.0, low=False, near={'camera': False, 'watch': False})
    assert set(round(v, 6) for v, _ in out) == {0.15}           # mode full: a low_near never sent = slow
    feed(arb, 1.0, v=0.25, wz=0.0, low=False, near={'camera': False, 'watch': False, 'low': False})
    assert out[-1][0] == pytest.approx(0.25)
    arb.on_stop()


def test_speed_climbs_back_slowly_after_a_slow_down(tmp_path):
    arb, out = arbiter_alone(tmp_path, cruise_mps=0.25)
    clear = {'camera': False, 'watch': False}
    feed(arb, 0.5, v=0.25, wz=0.0, near={'camera': True, 'watch': False})
    n = len(out)
    feed(arb, 1.0, v=0.25, wz=0.0, near=clear)
    vs = [out[n - 1][0]] + [v for v, _ in out[n:]]
    steps = [b - a for a, b in zip(vs, vs[1:])]
    assert max(steps) <= P.accel_mps2 * DT + 1e-9 and vs[-1] == pytest.approx(0.25)
    feed(arb, 0.05, v=0.25, wz=0.0, near={'camera': True, 'watch': False})
    assert out[-1][0] == pytest.approx(0.15)                    # and drops at once
    arb.on_stop()


def test_defaults_keep_the_old_arbiter_output(tmp_path):
    arb, out = arbiter_alone(tmp_path)               # no near flags, no low flags, the old follower speed
    feed(arb, 1.0, v=0.15, wz=0.449)
    assert out[-1] == (0.15, 0.449)
    arb.on_stop()


# follower: cruise

def straight(n=120, step=0.05, y=0.0):
    return [(step * i, y, 0.0, 0.0) for i in range(n)]


def arc_path(points, kappas, ds=0.05):
    """A path made of pieces (length, curvature), sampled every ds like the planner."""
    x, y, yaw = 0.0, 0.0, 0.0
    out = [(x, y, yaw, 0.0)]
    for length, k in zip(points, kappas):
        for _ in range(int(round(length / ds))):
            if k == 0.0:
                x, y = x + ds * math.cos(yaw), y + ds * math.sin(yaw)
            else:
                y2 = yaw + k * ds
                x += (math.sin(y2) - math.sin(yaw)) / k
                y -= (math.cos(y2) - math.cos(yaw)) / k
                yaw = y2
            out.append((x, y, yaw, k))
    return out


def drive(pp, pose=(0.0, 0.0, 0.0), seconds=10.0, t0=100.0):
    """Runs the follower on a perfect robot. Returns [(t, v, status, x)]."""
    x, y, yaw = pose
    t = t0
    rows = []
    for _ in range(int(round(seconds / DT))):
        v, wz, st, _ = pp.step((x, y, yaw), t)
        rows.append((t, v, st, x))
        if st != follower.DRIVING:
            break
        k = cmd_to_real_curvature(v, wz, pp.p)
        x, y, yaw = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT, yaw + v * k * DT
        t += DT
    return rows


def test_cruise_on_a_straight_path_far_from_the_goal():
    pp = follower.PurePursuit(cruise())
    pp.set_path(straight(120))                       # 6 m straight
    rows = drive(pp, seconds=40.0)
    assert rows[-1][2] == follower.ARRIVED
    vs = [v for _, v, st, _ in rows if st == follower.DRIVING]
    assert vs[0] == pytest.approx(0.15) and max(vs) == pytest.approx(0.25)
    gx = 0.05 * 119
    # every step closer than cruise_goal_m to the goal is at speed_mps
    assert all(v == pytest.approx(0.15) for _, v, st, x in rows if st == follower.DRIVING and gx - x <= 0.8 - 1e-9)
    assert any(v == pytest.approx(0.25) for _, v, st, x in rows if gx - x > 1.0)


def test_no_cruise_on_a_curve_and_it_drops_at_once_before_one():
    p = cruise()
    pp = follower.PurePursuit(p)
    pp.set_path(arc_path([3.0], [0.5 / p.plan_radius_m]))     # a long half turn: curvature 1.11
    assert {round(v, 6) for _, v, st, _ in drive(pp, seconds=10.0) if st == follower.DRIVING} == {0.15}
    pp = follower.PurePursuit(p)
    pp.set_path(arc_path([2.0, 2.0], [0.0, 0.5 / p.plan_radius_m]))   # straight, then the half turn
    rows = drive(pp, seconds=20.0)
    last = max(k for k, r in enumerate(rows) if r[1] > 0.15 + 1e-9)
    assert rows[last][3] < 2.0 - 0.8                # slow before the curve is 0.8 m ahead
    assert rows[last][1] == pytest.approx(0.25) and rows[last + 1][1] == pytest.approx(0.15)   # in one step


def test_one_planner_move_is_no_spike():
    p = cruise()
    half = 0.5 / p.plan_radius_m                     # 1.11 1/m for one 0.15 m move: a 9.5 deg nudge
    path = arc_path([1.0, p.step_m, 2.0], [0.0, half, 0.0])
    raw = max(abs(b[2] - a[2]) / math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
    pp = follower.PurePursuit(p)
    pp.set_path(path)
    assert raw > p.cruise_kappa_max                  # point by point it looks like a curve
    assert pp.path_kappa(10) == pytest.approx(half / 2, abs=0.01) and half / 2 < p.cruise_kappa_max
    full = arc_path([1.0, p.step_m, 2.0], [0.0, 1.0 / p.plan_radius_m, 0.0])    # one full turn move: 19 deg
    pp.set_path(full)
    assert pp.path_kappa(10) > p.cruise_kappa_max
    pp.set_path(arc_path([1.0, 0.6, 2.0], [0.0, half, 0.0]))                     # a real half turn
    assert pp.path_kappa(10) == pytest.approx(half, abs=0.02)
    # a half turn is seen from about 0.88 m before it starts (cruise_straight_m plus part of a window)
    assert pp.path_kappa(3) > p.cruise_kappa_max > pp.path_kappa(0)      # 0.85 m ahead: seen. 1.0 m: not yet


def test_accel_ramp_and_instant_slow_down():
    p = cruise()
    pp = follower.PurePursuit(p)
    pp.set_path(straight(200))
    rows = drive(pp, seconds=2.0)
    vs = [v for _, v, _, _ in rows]
    assert max(b - a for a, b in zip(vs, vs[1:])) <= p.accel_mps2 * DT + 1e-9
    t_top = next(t for t, v, _, _ in rows if v >= 0.25 - 1e-9) - rows[0][0]
    assert t_top == pytest.approx((0.25 - 0.15) / p.accel_mps2, abs=DT + 1e-9)
    # a pause longer than follow_timeout_s (the arbiter stopped the robot): it starts slow again
    x = rows[-1][3]
    assert pp.step((x, 0.0, 0.0), rows[-1][0] + 2.0)[0] == pytest.approx(0.15)
    # the goal comes within cruise_goal_m: down to 0.15 in one step
    pp = follower.PurePursuit(p)
    pp.set_path(straight(60))                        # goal at 2.95 m
    rows = drive(pp, seconds=20.0)
    i = next(k for k, r in enumerate(rows) if 2.95 - r[3] <= 0.8)
    assert rows[i - 1][1] == pytest.approx(0.25) and rows[i][1] == pytest.approx(0.15)


def test_backing_up_stays_at_speed_mps():
    pp = follower.PurePursuit(cruise())
    pp.set_path(straight(200))
    rows = drive(pp, seconds=2.0)
    t, v, _, x = rows[-1]
    assert v == pytest.approx(0.25)
    v, wz, st = pp.backup_step((x, 0.0, 0.0))
    assert v == pytest.approx(-0.15) and st == follower.DRIVING
    v, wz, st, _ = pp.step((x, 0.0, 0.0), t + DT)     # forward again right after backing: from 0.15
    assert v == pytest.approx(0.15) and st == follower.DRIVING


def test_defaults_reproduce_todays_speed():
    p = Params()
    assert p.cruise_mps == p.speed_mps == 0.15
    rng = np.random.default_rng(7)
    path = arc_path([1.0, 1.0, 1.0], [0.0, 1.0 / p.plan_radius_m, 0.0])
    for now in (None, 5.0):
        pp = follower.PurePursuit(p)
        pp.set_path(path)
        for i in range(60):
            q = path[min(len(path) - 1, i)]
            pose = (q[0] + rng.uniform(-0.05, 0.05), q[1] + rng.uniform(-0.05, 0.05), q[2] + rng.uniform(-0.2, 0.2))
            v, wz, st, info = pp.step(pose, None if now is None else now + i * DT)
            if st == follower.DRIVING:
                assert (v, wz) == curvature_to_cmd(0.15, info['kappa'], p)      # exactly the v2 command


def test_no_time_no_cruise():
    pp = follower.PurePursuit(cruise())
    pp.set_path(straight(200))
    assert {round(pp.step((0.05 * i, 0.0, 0.0))[0], 6) for i in range(40)} == {0.15}


def test_steering_angle_does_not_depend_on_speed():
    p = Params(steer_trim_deg=0.9)
    for kappa in (0.0, 0.3, 0.8, -1.5, 2.5):
        a = [math.atan(curvature_to_cmd(v, kappa, p)[1] * p.wheelbase_cmd_m / v) for v in (0.15, 0.25)]
        assert a[0] == pytest.approx(a[1], abs=1e-12)


def lagged_follow(v, lag_s, ld=0.35):
    """Pure pursuit on a straight path, starting 0.10 m off and 10 deg turned, with the command applied lag_s late.
    Returns the overshoot past the line in m."""
    p = Params(speed_mps=v, lookahead_m=ld)
    pp = follower.PurePursuit(p)
    pp.set_path(straight(200))
    x, y, yaw = 0.0, 0.10, math.radians(10)
    q = [(0.0, 1e-6)] * int(round(lag_s / DT))
    low = 0.0
    for _ in range(1000):
        vc, wz, st, _ = pp.step((x, y, yaw))
        if st != follower.DRIVING:
            break
        q.append((vc, wz))
        vc, wz = q.pop(0)
        k = cmd_to_real_curvature(vc, wz, p) if vc else 0.0
        vr = vc * sim_nav.REAL_SPEED
        x, y, yaw = x + vr * math.cos(yaw) * DT, y + vr * math.sin(yaw) * DT, yaw + vr * k * DT
        low = min(low, y)
    return -low


def test_lookahead_035_is_fine_at_cruise():
    # Why the look ahead does not grow with speed: with up to 0.3 s of steering and pose delay the overshoot at
    # 0.25 m/s is no larger than at 0.15 m/s (pure pursuit steers by distance, not time)
    for lag in (0.0, 0.2, 0.3):
        assert lagged_follow(0.25, lag) <= lagged_follow(0.15, lag) + 0.002 < 0.01


# LiDAR watch: near flag

def lab_gm(p=P):
    g = np.zeros((60, 80), dtype=bool)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = True
    return gridmap.GridMap(80, 60, 0.05, 0.0, 0.0, np.where(g, 100, 0).ravel(), p)


def test_near_points_use_the_stop_filter_and_watch_slow_m():
    gm = lab_gm()
    path = [(0.5 + 0.05 * i, 1.5, 0.0, 0.0) for i in range(60)]
    box = lambda x: np.array([[x, 1.48], [x, 1.50], [x, 1.52], [x + 0.02, 1.50]])   # noqa: E731
    assert watch.is_near(box(1.2), gm, path, 0, P)                  # 0.7 m along the path
    assert not watch.is_near(box(1.6), gm, path, 0, P)              # 1.1 m: the stop test sees it, not near
    assert len(watch.blocking_points(box(1.6), gm, path, 0, P)) == 4
    assert not watch.is_near(box(1.2)[:3], gm, path, 0, P)          # fewer than watch_min_points
    assert not watch.is_near(box(1.2) + [0.0, 0.5], gm, path, 0, P)          # beside the strip
    g = np.zeros((60, 80), dtype=bool)
    g[28:33, 24] = True                                             # a saved wall piece where the box is
    walled = gridmap.GridMap(80, 60, 0.05, 0.0, 0.0, np.where(g, 100, 0).ravel(), P)
    assert not watch.is_near(box(1.2), walled, path, 0, P)
    gm.add_marks([(1.2, 1.5)], 0.0)
    assert not watch.is_near(box(1.2), gm, path, 0, P)              # already marked, like the stop test


def a_scan(r=1.0):
    scan = LaserScan(ranges=[r] * 450, angle_min=-3.14159, angle_increment=2 * 3.14159 / 450)
    scan.header.frame_id = 'laser_frame'
    return scan


def test_watch_node_says_near_when_unsure(tmp_path):
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path)}
    node = lidar_watch_node.LidarWatchNode()
    near = []
    fake_ros.Bus.subs.setdefault('/vn/watch_near', []).append(lambda m: near.append(m.data))
    fake_ros.Clock.t = 0.1
    fake_ros.Bus.publish('/scan_raw', a_scan())                     # no map: near
    assert near == [True]
    w = World(tmp_path)
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path)}
    node = lidar_watch_node.LidarWatchNode()
    near = []
    fake_ros.Bus.subs.setdefault('/vn/watch_near', []).append(lambda m: near.append(m.data))
    fake_ros.Bus.publish('/map', w.grid)
    fake_ros.Bus.publish('/scan_raw', a_scan())                     # no pose: near
    assert near[-1] is True
    fake_ros.Tf.frames = {'laser_frame': (3.075, 3.0, 0.0), 'base_footprint': (3.085, 3.0, 0.0)}
    fake_ros.Bus.publish('/scan_raw', a_scan(3.0))                  # pose but no path and no state: near
    assert near[-1] is True
    path = Path()
    for i in range(80):
        ps = PoseStamped()
        ps.pose.position.x, ps.pose.position.y = 3.0 + 0.05 * i, 3.0
        path.poses.append(ps)
    fake_ros.Bus.publish('/vn/path', path)
    fake_ros.Bus.publish('/vn/state', String(data='DRIVING'))
    fake_ros.Bus.publish('/scan_raw', a_scan(3.0))                  # a clear room all round: not near
    assert near[-1] is False
    scan = a_scan(3.0)
    scan.ranges[223:228] = [0.6] * 5                                # a post 0.6 m ahead of the laser, on the path
    fake_ros.Bus.publish('/scan_raw', scan)
    assert near[-1] is True
    fake_ros.Bus.publish('/scan_raw', a_scan(float('inf')))         # a blind LiDAR: near
    assert near[-1] is True
    fake_ros.Bus.publish('/scan_raw', a_scan(3.0))
    assert near[-1] is False
    fake_ros.Clock.t += P.watch_timeout_s + 0.3                     # scans stop: the watchdog says near
    node.run_timers()
    assert near[-1] is True
    fake_ros.Bus.publish('/vn/state', String(data=mission.BACKING_UP))
    fake_ros.Bus.publish('/scan_raw', a_scan(3.0))                  # not driving the path: near
    assert near[-1] is True
    node.on_stop()


# the whole robot in the fake world at cruise 0.25

BRAKE = (0.137 ** 2) / (2 * 0.05)    # 2 Nov: about 0.05 m of roll from 0.15 m/s (0.137 real), all of it braking


class RollWorld(World):
    """The fake world with a robot that cannot stop at once: it brakes at BRAKE, so it rolls 0.05 m from 0.15 and
    0.14 m from 0.25 (the worst case: roll grows with speed squared). The camera near flag comes from the real
    camera guard (cam_slow_m 0.60 from the lens); camera_near=False silences it."""

    def __init__(self, tmp_path, camera_near=True, **kw):
        self.v_real, self.ratio = 0.0, 0.0
        self.camera_near = camera_near
        super().__init__(tmp_path, **kw)
        if not camera_near:
            self.camera.near_pub.publish = lambda m: None
        hid = np.zeros((sim_nav.H, sim_nav.W), dtype=bool)
        for r in self.hidden:
            sim_nav._block(hid, *r)
        self.hid_dist = gridmap.distance_transform(hid) * 0.05 - 0.025 if hid.any() else None
        self.min_hidden = float('inf')          # closest the body came to a hidden block
        self.fast_when_near = 0                 # steps where a near flag was up and more than speed_mps was sent
        self.phase, self.min_first, self.v_first = 0, float('inf'), None    # up to the end of the first stop

    def _on_cmd(self, m):
        if abs(m.linear.x) > 1e-9:
            self.ratio = m.angular.z / m.linear.x
        want = m.linear.x * sim_nav.REAL_SPEED
        self.v_real += max(-BRAKE * DT, min(BRAKE * DT, want - self.v_real))
        v = self.v_real / sim_nav.REAL_SPEED
        self.cmd['v'], self.cmd['wz'] = v, v * self.ratio       # rolls on with the last steering angle
        self.sent.append((self.t, m.linear.x))

    def step(self):
        super().step()
        if self.arbiter.is_near(self.t) and self.sent and self.sent[-1][1] > P.speed_mps + 1e-9:
            self.fast_when_near += 1
        if self.hid_dist is not None:
            self.min_hidden = min(self.min_hidden, min(
                self.hid_dist[min(sim_nav.H - 1, int(by / 0.05)), min(sim_nav.W - 1, int(bx / 0.05))]
                for bx, by in sim_nav.body_points(self.pose, P)))
        # the first stop for the block: from the go until the robot drives its new path
        s = self.state()
        if self.phase == 0 and s not in (None, 'WAIT', 'DRIVING'):
            self.phase, self.v_first = 1, self.v_real
        elif self.phase == 1 and s == 'DRIVING':
            self.phase = 2
        if self.phase < 2:
            self.min_first = min(self.min_first, self.min_hidden)


def roll_run(tmp_path, cruise_mps, scenario, camera_near=True):
    w = RollWorld(tmp_path, camera_near=camera_near, cruise_mps=cruise_mps, **sim_nav.SCENARIOS[scenario])
    w.run_to(GO_T)
    w.go()
    w.run(250.0, until=lambda: w.state() in ('ARRIVED', 'NO_PATH'))
    w.close()
    w.t_end = w.t            # the clock is shared by every world
    return w


@pytest.mark.parametrize('scenario', ['B_tall_block'])
def test_fake_world_at_cruise_reaches_the_goal_with_the_old_clearance(tmp_path, scenario):
    old = roll_run(tmp_path / 'old', 0.15, scenario)
    new = roll_run(tmp_path / 'new', 0.25, scenario)
    for w in (old, new):
        assert w.state() == 'ARRIVED' and w.goal_error() < 0.20 and w.touches == 0
    assert max(v for _, v in old.sent) == pytest.approx(0.15)
    assert max(v for _, v in new.sent) == pytest.approx(0.25)
    # it comes to the block at the old speed, so it stops as close as before (0.155 m in C, by the 0.05 m grid)
    assert new.min_first >= old.min_first - 0.01, (new.min_first, old.min_first)
    if old.v_first is not None:
        assert new.v_first <= 0.15 * sim_nav.REAL_SPEED + 1e-9
    # the new path round it may differ, but keeps the planner's margin like the old one
    assert min(old.min_hidden, new.min_hidden) >= P.margin_m, (new.min_hidden, old.min_hidden)
    assert new.t_end < old.t_end                                # and it is quicker
    assert new.fast_when_near == 0                              # near flag up: 0.15 at most
    head, rows = log_rows(tmp_path / 'new')
    assert any(float(r['v_out']) > 0.24 and r['slow'] == '0' for r in rows)
    reasons = {r['why'] for r in rows}
    assert reasons <= {'camera', 'state', 'timeout', 'follow', 'start'}, reasons


def test_fake_world_at_cruise_stops_for_a_low_block_as_close_as_before(tmp_path):
    # 16 Nov audit (d): the camera only stops and sends no marks, so a block only the camera sees ends in NO_PATH
    # after cam_retry_max back ups (the low sensor marks come in v3.2). Cruise must not make that stop worse.
    old = roll_run(tmp_path / 'old', 0.15, 'C_low_block')
    new = roll_run(tmp_path / 'new', 0.25, 'C_low_block')
    for w in (old, new):
        assert w.state() == 'NO_PATH' and w.planner.ms.why.startswith('camera stop held') and w.touches == 0
    assert max(v for _, v in old.sent) == pytest.approx(0.15)
    assert max(v for _, v in new.sent) == pytest.approx(0.25)
    # it comes to the block at the old speed, so it stops as close as before
    head, rows = log_rows(tmp_path / 'new')
    moved = next(i for i, r in enumerate(rows) if float(r['v_out']) > 0.0)
    first = next(i for i in range(moved, len(rows)) if rows[i]['why'] == 'camera')
    assert 0.0 < float(rows[first - 1]['v_out']) <= P.speed_mps + 1e-9
    assert new.min_hidden >= old.min_hidden - 0.01, (new.min_hidden, old.min_hidden)
    assert new.fast_when_near == 0


def test_fake_world_without_a_camera_near_flag_never_cruises(tmp_path):
    w = roll_run(tmp_path, 0.25, 'A_clear', camera_near=False)
    assert w.state() == 'ARRIVED' and w.touches == 0
    assert max(v for _, v in w.sent) == pytest.approx(0.15)     # camera_near never came: stale = slow


@pytest.mark.parametrize('name', ['A_clear', 'B_tall_block', 'C_low_block'])
def test_sim_at_cruise_reaches_the_goal_without_touching(name):
    old = sim_nav.run(name, **sim_nav.SCENARIOS[name])
    r = sim_nav.run(name, p=cruise(), **sim_nav.SCENARIOS[name])
    assert r['state'] == mission.ARRIVED and r['touch_steps'] == 0 and r['goal_err_m'] < 0.20
    assert r['min_clear_m'] >= old['min_clear_m'] - 1e-9 and r['time_s'] < old['time_s']
