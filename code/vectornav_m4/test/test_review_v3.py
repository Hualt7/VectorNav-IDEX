"""Fixes after the 18 Nov review of v3 (safety, spec and runtime reviewers). One or more tests per finding.

Each test of a code fix failed on the integrated v3 before the fix (the trial sheet test: the tool did not exist).
A few are coverage tests for breakages the review's tests did not catch (spec should 5, spec minor 9), or guards
that the new rules do not go too far (false echoes far apart, a stop that must still end)."""
import csv
import os
import subprocess
import sys
import zipfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, 'tools'))

from fake_world import DT, P, World, fake_ros  # noqa: E402
from test_drive_v3 import arbiter_alone, feed  # noqa: E402
from test_low_v3 import CLEAR, LINE_S, FakePort, Wire, flags, make_node, play, ready, step, stops_after  # noqa: E402
from test_scripts_v3 import PARAMS, PKG_YAML, Env  # noqa: E402
from test_tools_v3 import make_summary_run  # noqa: E402

import trial_sheet  # noqa: E402
from vectornav_m4 import arbiter, arbiter_node, camera, low, low_node  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402

from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

ALIVE = dict(watch_ok=True, state_ok=True, pose_ok=True, low_stop=False)
NAN, INF = float('nan'), float('inf')
GO_T = P.goal_hold_s + 0.5


def warned(node, text):
    return any(level == 'warn' and text in line for level, line in node.logger.lines)


# safety 2: a NaN or inf command is no command (a NaN went through the camera and low stops as 0.15 m/s)

def test_a_nan_or_inf_command_never_drives():
    p = Params(low_mode='stop', cruise_mps=0.25)
    for cmd in ((NAN, 0.1), (0.15, NAN), (INF, 0.0), (-INF, 0.0), (0.1, INF)):
        base = dict(now=1.0, p=p, cmd=cmd, cmd_t=0.95, state='DRIVING', **ALIVE)
        assert arbiter.arbitrate(**dict(base, cam_stop=True)) == (0.0, 0.0, 'camera'), cmd
        assert arbiter.arbitrate(**dict(base, low_stop=True)) == (0.0, 0.0, 'low'), cmd
        assert arbiter.arbitrate(**base) == (0.0, 0.0, 'timeout'), cmd
        v, wz, why = arbiter.arbitrate(**dict(base, cam_stop=True))
        assert arbiter.slow_clamp(v, wz, True, p, 0.0, DT)[:2] == (0.0, 0.0)
    assert arbiter.arbitrate(1.0, p, state='DRIVING', cmd=(0.15, 0.1), cmd_t=0.95, **ALIVE) == (0.15, 0.1, 'follow')


def test_the_arbiter_node_sends_zero_for_a_nan_command(tmp_path):
    arb, out = arbiter_alone(tmp_path)
    feed(arb, 0.5)
    assert out[-1] == (0.15, 0.1)
    n = len(out)
    feed(arb, 0.5, v=NAN)
    assert set(out[n:]) == {(0.0, 0.0)} and arb.last_reason == 'timeout'
    arb.on_stop()


# safety 3: after an image gap the hold does not end on frames with no depth at all

BLIND = {'n_close': 0, 'n_near': 0, 'valid_frac': 0.0, 'nearest_m': INF}
OPEN = {'n_close': 0, 'n_near': 0, 'valid_frac': 0.05, 'nearest_m': 4.0}     # the audit's open stretch


@pytest.mark.parametrize('last_image', [None, 8.0])        # at the start, and after a gap in a run
def test_image_gap_hold_stays_on_blind_frames_and_ends_on_an_open_view(last_image):
    g = camera.Guard(P)
    g.no_image(10.0, last_image)
    t = 10.0
    for _ in range(30):                     # 3 s of frames with no valid depth (driver hiccup, covered lens)
        t += 0.1
        assert g.update(BLIND, t) and g.near(BLIND)
    for _ in range(int(P.cam_release_s / 0.1) + 2):     # an open stretch still ends the hold (audit a)
        t += 0.1
        stop = g.update(OPEN, t)
    assert not stop and g.reason is None
    assert camera.BLIND_FRAC < OPEN['valid_frac']


# safety 4: a lost reading between two close ones does not hide the obstacle

@pytest.mark.parametrize('lost', ['0', '-1', '5'])            # no echo, no reading, under low_min_m
@pytest.mark.parametrize('every', [2, 3, 5])                   # 1 of 2, 1 of 3, 1 of 5 readings arrive
def test_lost_readings_between_close_ones_still_stop(lost, every):
    w = ready()
    t0 = w.t
    for _ in range(4):
        w.send('1000,200,1000').send('1000,%s,1000' % lost, every - 1)
    f, tr = play(w)
    hit = stops_after(tr, t0)
    assert hit and hit[0][3] == 'close centre 0.20 m'
    assert hit[0][0] <= t0 + (every + 1) * LINE_S + 0.05 + 1e-6      # at the second close reading
    assert all(row[3] == 'close centre 0.20 m' for row in hit)          # never a 'close centre inf m'


def test_two_false_echoes_further_apart_than_low_stale_s_do_not_stop():
    w = ready()
    t0 = w.t
    w.send('1000,200,1000').send('1000,0,1000', 6).send('1000,200,1000').send(CLEAR, 5)     # 0.63 s apart
    f, tr = play(w)
    assert not stops_after(tr, t0)
    f, tr = play(ready().send('1000,200,1000').send(CLEAR).send('1000,200,1000').send(CLEAR, 5))
    assert not stops_after(tr, t0)                                          # a real far reading ends the row


def test_a_stop_ends_when_the_obstacle_leaves_into_no_echo():
    w = ready().send('1000,200,1000', 2)
    first = w.t + LINE_S
    w.send('1000,0,1000', 25)
    f, tr = play(w)
    held = [row for row in tr if w.t - 25 * LINE_S < row[0] < first + P.low_release_s - 1e-6]
    assert held and all(row[1] and row[3] == 'close centre 0.20 m' for row in held)
    free = [row for row in tr if not row[1] and row[0] > first]
    assert free and free[0][0] <= first + P.low_release_s + 0.05 + 1e-6


# runtime should 1: an HC-SR04 that holds ECHO high long after no echo sends 0, -1, -1: the stop must end

def test_busy_echo_after_no_echo_does_not_hold_the_stop_for_ever():
    w = ready().send('1000,1000,200', 2)
    first = w.t + LINE_S
    for _ in range(10):                                     # 2.7 s: no echo, then ECHO still high twice
        w.send('1000,1000,0').send('1000,1000,-1', 2)
    f, tr = play(w)
    free = [row for row in tr if not row[1] and row[0] > first]
    assert free and free[0][0] <= first + P.low_release_s + 0.05 + 1e-6
    assert not stops_after(tr, free[0][0]) and f.status(w.t) == 'ok'
    # a real fault (-1 for low_stale_s) still starts the clear time again: see test_dead_wire_is_a_fault...


# runtime should 2: a clock set back (NTP) must not make old data look fresh

def test_a_clock_set_back_makes_old_data_stale_in_the_arbiter(tmp_path):
    arb, out = arbiter_alone(tmp_path, low_mode='stop', cruise_mps=0.25)
    fake_ros.Clock.t = 100.0
    near = {'camera': False, 'watch': False, 'low': False}
    feed(arb, 2.0, v=0.25, wz=0.0, low=False, near=near)
    assert out[-1] == pytest.approx((0.25, 0.0))
    fake_ros.Clock.t = 70.0                     # set back 32 s, and every sender went quiet at that moment
    arb.tick()
    assert out[-1] == (0.0, 0.0) and arb.last_reason == 'camera'
    for topic, msg, why in (('/vn/camera_stop', Bool(data=False), 'low'), ('/vn/low_stop', Bool(data=False), 'planner'),
                            ('/vn/state', String(data='DRIVING'), 'lidar'), ('/vn/watch_ok', Bool(data=True), 'timeout')):
        fake_ros.Bus.publish(topic, msg)        # each fresh word lets the next check speak
        arb.tick()
        assert out[-1] == (0.0, 0.0) and arb.last_reason == why, why
    cmd = Twist()
    cmd.linear.x = 0.25
    fake_ros.Bus.publish('/vn/cmd_follow', cmd)
    arb.tick()
    assert arb.last_reason == 'follow' and out[-1][0] == pytest.approx(0.15)     # near flags from before: slow
    arb.on_stop()


def test_a_clock_set_back_is_no_data_in_the_low_filter_and_node(tmp_path, monkeypatch):
    f = low.LowFilter(P)
    for k in range(20):
        f.update(100.0 + LINE_S * k, (800, 900, 1000))
    assert not f.tick(101.8)
    assert f.tick(80.0) and f.why == 'no data' and f.near(80.0)        # set back 20 s, the Arduino quiet
    t = 80.0
    for _ in range(int(P.low_release_s / LINE_S) + 2):                  # lines again: 1 s clear from the new time
        t += LINE_S
        f.update(t, (800, 900, 1000))
    assert not f.tick(t)
    node = make_node(tmp_path, monkeypatch)
    node.state, node.state_t = 'PASSAGE', 100.0
    assert node.mission_state(100.5) == 'PASSAGE' and node.mission_state(70.0) == ''
    node.on_stop()


# spec should 2: lost data while cruising slows the robot well before the 1.0 s stop (REQ-04)

GOOD = {'/vn/watch_ok': True, '/vn/watch_near': False, '/vn/camera_stop': False, '/vn/camera_near': False,
        '/vn/low_stop': False, '/vn/low_near': False, '/vn/rear_clear': True}


@pytest.mark.parametrize('lost,stop_s', [('watch', 1.0), ('camera', 1.0), ('low', 0.5)])
def test_lost_data_while_cruising_slows_within_0_35_s_then_stops(tmp_path, lost, stop_s):
    arb, out = arbiter_alone(tmp_path, cruise_mps=0.25, low_mode='stop')
    cmd = Twist()
    cmd.linear.x = 0.25
    cut, after = None, []
    for k in range(int(round(4.0 / DT))):
        fake_ros.Clock.t += DT
        fake_ros.Bus.publish('/vn/state', String(data='DRIVING'))
        fake_ros.Bus.publish('/vn/cmd_follow', cmd)
        quiet = k * DT >= 2.0
        for topic, val in GOOD.items():
            if not (quiet and topic.startswith('/vn/' + lost)):
                fake_ros.Bus.publish(topic, Bool(data=val))
        if not quiet:
            cut = fake_ros.Clock.t
        arb.run_timers()
        if quiet:
            after.append((fake_ros.Clock.t - cut, out[-1][0]))
        elif k * DT >= 1.9:
            assert out[-1][0] == pytest.approx(0.25)            # cruising when the data stops
    first_slow = next(t for t, v in after if v < 0.25 - 1e-9)
    first_stop = next(t for t, v in after if v == 0.0)
    assert first_slow <= 0.35 + 1e-6 and first_stop >= stop_s - 1e-6
    assert all(v <= 0.15 + 1e-9 for t, v in after if t >= first_slow)
    went = sum(v for t, v in after if t < first_stop) * DT + 0.25 * DT
    assert went <= 0.3 * 0.25 + (stop_s - 0.3) * 0.15 + 0.02          # 0.18 m for a 1.0 s stop (was 0.25 m)
    arb.on_stop()


# spec should 3: no goal during the low sensor self test, so the robot never starts by itself after it

def test_no_goal_during_the_low_self_test_and_no_start_by_itself_after_it(tmp_path, monkeypatch):
    monkeypatch.setattr(low_node, 'pick_port', lambda want, *a: (None, 'no port in the tests'))
    w = World(tmp_path, low_mode='stop')
    lw = low_node.LowSensorNode()
    wire = Wire().send('0,900,900', 100)                 # 9 s: the left sensor sees nothing, self test waits
    wire.send('500,900,900', 3).send(CLEAR, 400)         # then a box in front of it: the self test passes
    lw.port = FakePort(wire)
    w.nodes.append(lw)
    w.run_to(GO_T)
    w.go()
    assert warned(w.planner, 'goal FINISH DROPPED: the low sensors are not ready (self test: waiting for left)')
    w.run(10.0)
    assert lw.filter.status(w.t) == 'ok'
    assert w.state() == 'WAIT' and w.planner.ms.goal is None and all(v == 0.0 for _, v in w.sent)
    w.go()                                               # sent again once the sensors are ready: now it drives
    assert w.run(20.0, until=w.moving)
    w.close()
    lw.on_stop()


def test_no_goal_while_the_low_node_is_quiet_or_faulty_in_an_on_mode(tmp_path):
    w = World(tmp_path, low_mode='full')                 # no low sensor node at all
    w.run_to(GO_T)
    w.go()
    assert warned(w.planner, 'goal FINISH DROPPED: the low sensors say nothing (low_mode full')
    for status in ('no data', 'fault centre', 'self test: waiting for right'):
        fake_ros.Bus.publish('/vn/low_status', String(data=status))
        w.go()
        assert warned(w.planner, 'goal FINISH DROPPED: the low sensors are not ready (%s)' % status)
    assert w.planner.ms.goal is None
    fake_ros.Bus.publish('/vn/low_status', String(data='close left 0.20 m'))      # an obstacle stop is no reason
    w.go()
    assert w.planner.ms.goal is not None
    w.close()
    assert low.goal_block('ok') == '' and low.goal_block('ok, fault right ignored in PASSAGE') == ''


# spec should 5: the node sends /vn/low_near (true with no data, true near something, false when clear)

def test_node_sends_the_near_flag(tmp_path, monkeypatch):
    w = ready()
    t0 = w.t
    w.send('1000,550,1000').send(CLEAR, 20)
    node = make_node(tmp_path, monkeypatch, w)
    step(node, w.t + 0.1)
    near = flags(node, '/vn/low_near')
    assert near[0][1] is True                                               # no data yet: near
    clear = [v for t, v in near if t0 - 0.3 < t < t0 + LINE_S - 0.01]
    assert clear and not any(clear)                                         # all clear: not near
    assert all(v for t, v in near if t0 + LINE_S + 0.01 < t < t0 + LINE_S + P.low_release_s - 0.06)
    assert not near[-1][1]
    node.on_stop()


# runtime minor: the low log reaches the disk while the node runs (a killed container keeps the evidence)

def test_low_log_is_flushed_while_running(tmp_path, monkeypatch):
    w = ready(30)
    node = make_node(tmp_path, monkeypatch, w)
    step(node, w.t + 0.1)
    assert len(open(node.log.path).read().splitlines()) >= 21
    node.on_stop()


# spec minor 9: the port is opened read only (a read and write open was not caught)

def test_the_low_port_is_opened_read_only(monkeypatch):
    seen = []

    def fake_open(path, flags, *a):
        seen.append(flags)
        raise OSError('stop here')
    monkeypatch.setattr(low_node.os, 'open', fake_open)
    with pytest.raises(OSError):
        low_node.open_port('/dev/ttyACM9')
    assert seen and seen[0] & os.O_ACCMODE == os.O_RDONLY and seen[0] & os.O_NOCTTY


def test_planner_counts_a_quiet_camera_guard_as_a_stop(tmp_path):
    w = World(tmp_path)
    w.planner.on_cam(Bool(data=False))
    assert not w.planner.camera_stopped()
    fake_ros.Clock.t += 1.05
    assert w.planner.camera_stopped()
    w.close()


# safety minor 8: a second low sensor node (it would share the port) holds the robot like a second TAB 3

def test_two_low_sensor_nodes_hold_the_robot_in_an_on_mode(tmp_path):
    for mode, held in (('stop', True), ('off', False)):
        arb, out = arbiter_alone(tmp_path, low_mode=mode)
        for _ in range(2):
            fake_ros.Node('vn_low_sensors').create_publisher(Bool, '/vn/low_stop', 10)
        arb.look_for_twins()
        assert (arb.twin == '2 low sensor nodes') == held and bool(arb.twin) == held
        assert any('Two low sensor nodes' in ln for _, ln in arb.logger.lines) == held
        arb.on_stop()


# safety must 1 and spec should 4: every way the arbiter ends sends zero first, also an exception in tick

EXC_RUNNER = r'''
import os, sys
here, log_dir = sys.argv[1], sys.argv[2]
sys.path.insert(0, here)
sys.path.insert(0, os.path.join(here, '..'))
import fake_ros
fake_ros.install()
import rclpy
from vectornav_m4 import arbiter, arbiter_node, ros_io
fake_ros.Bus.reset()
fake_ros.Bus.overrides = {'log_dir': log_dir, 'drive': True}
arbiter.arbitrate = lambda *a, **k: (0.15, 0.0, 'follow')      # the robot is on its way
sent = []
fake_ros.Bus.subs.setdefault('/controller/cmd_vel', []).append(lambda m: sent.append(m.linear.x))
tick, n = arbiter_node.ArbiterNode.tick, [0]


def bad_tick(self):
    n[0] += 1
    if n[0] > 100:
        raise ZeroDivisionError('a made up fault in tick')
    tick(self)


def spin(node):
    while True:
        fake_ros.Clock.t += 0.05
        node.run_timers()


arbiter_node.ArbiterNode.tick = bad_tick
rclpy.spin = spin
try:
    ros_io.run(arbiter_node.ArbiterNode)
except ZeroDivisionError:
    print('RAISED')
print(' '.join('%.2f' % v for v in sent))
'''


def test_an_exception_in_tick_sends_zero_before_the_process_ends(tmp_path):
    r = subprocess.run([sys.executable, '-c', EXC_RUNNER, HERE, str(tmp_path)], capture_output=True, text=True,
                       timeout=60)
    lines = r.stdout.splitlines()
    assert lines[0] == 'RAISED', r.stdout + r.stderr
    sent = [float(v) for v in lines[1].split()]
    assert sent[-6] == 0.15 and sent[-5:] == [0.0] * 5           # driving when the fault came, then 5 zeros


# spec must 1: the install steps must not leave the package copy as the robot's settings

def test_add_settings_refuses_the_package_copy_as_the_robot_file(tmp_path):
    env = Env(tmp_path)
    pkg = env.root / 'pkg.yaml'
    pkg.write_text(PKG_YAML)
    env.params.write_text(PKG_YAML)             # step 1.4 moved the robot's own file away with the old package
    rc, out = env.run('vn_add_settings.sh', pkg)
    assert rc == 1 and 'NOTHING DONE' in out and 'word for word the package file' in out, out
    assert env.params.read_text() == PKG_YAML and not [f for f in os.listdir(str(env.cfg)) if '.bak_' in f]
    old = env.home / 'vectornav_m4_old_18_101500' / 'config'
    old.mkdir(parents=True)
    (old / 'm4_params.yaml').write_text(PARAMS)
    z = env.root / 'vectornav_m4_v3.zip'
    with zipfile.ZipFile(str(z), 'w') as f:
        f.writestr('vectornav_m4/config/m4_params.yaml', PKG_YAML)
    rc, out = env.run('vn_add_settings.sh', z)
    assert rc == 1 and 'cp %s %s' % (old / 'm4_params.yaml', env.params) in out, out
    subprocess.run(['cp', str(old / 'm4_params.yaml'), str(env.params)], check=True)      # what it says to do
    rc, out = env.run('vn_add_settings.sh', z)
    assert rc == 0 and 'DONE    3 added, 1 changed' in out, out
    new = env.params.read_text()
    assert 'rear_axle_x_m: -0.020' in new and 'FINISH:10.12,-5.34,0' in new and 'cam_stop_m: 0.15' in new


# safety should 5 and correction 2: the mount day reminder names the camera stop, not body_front_m

def test_add_settings_reminds_the_camera_stop_and_release_on_mount_day(tmp_path):
    env = Env(tmp_path)
    env.params.write_text(PARAMS + '    cam_release_m: 0.20\n')
    pkg = env.root / 'pkg.yaml'
    pkg.write_text(PKG_YAML)
    rc, out = env.run('vn_add_settings.sh', pkg)
    assert rc == 0, out
    assert 'REMIND  cam_stop_m is 0.15 here: it is measured from the camera lens. The day the mount is fitted ' \
        'raise it by 0.052 m' in out
    assert 'REMIND  cam_release_m is 0.20 here: raise it by the same 0.052 m' in out
    assert 'body_front_m' not in out
    assert 'cam_stop_m: 0.15' in env.params.read_text() and 'cam_release_m: 0.20' in env.params.read_text()


# spec should 6: the REQ-02 trial sheet and one folder for the logs of the 15 trials

def test_trial_sheet_files_a_run_and_keeps_every_result(tmp_path, monkeypatch, capsys):
    logs = tmp_path / 'logs'
    logs.mkdir()
    make_summary_run(logs)
    (logs / 'run_20261118_120000_planner_params.json').write_text('{}')
    (logs / 'run_20261118_115000_low.csv').write_text('t\n')           # the low node started with the session
    (logs / 'run_20261118_125000_low.csv').write_text('t\n')           # a later session: not this run
    trials = tmp_path / 'trials'
    monkeypatch.setenv('VN_TRIALS', str(trials))
    assert trial_sheet.main(['7', '--logs', str(logs)]) == 0
    out = capsys.readouterr().out
    rows = list(csv.DictReader(open(str(trials / 'trial_sheet.csv'))))
    assert [r['set'] for r in rows] == ['LOC-02'] * 5 + ['OBS-01'] * 5 + ['REQ-01'] * 5
    r = rows[6]
    assert (r['trial'], r['date'], r['run'], r['end'], r['time_s'], r['goal_error_m'], r['pass']) == \
        ('7', '2026-11-18', 'run_20261118_120000', 'ARRIVED', '60.0', '0.050', '')
    d = 'T07_OBS-01_run_20261118_120000'
    assert sorted(os.listdir(str(trials / d))) == [
        'run_20261118_115000_low.csv', 'run_20261118_120000_arbiter.csv', 'run_20261118_120000_lidar_watch.csv',
        'run_20261118_120000_planner.csv', 'run_20261118_120000_planner_params.json']
    assert r['settings'] == d + '/run_20261118_120000_planner_params.json'
    assert 'LOOK    2 goals in this run' in out and 'goal error 0.050 m: inside 0.20 m and 180 s' in out
    assert all(not x['run'] for x in rows if x['trial'] != '7')
    # every result is kept: the same trial, the same run again, or a wrong number change nothing
    before = (trials / 'trial_sheet.csv').read_text()
    assert trial_sheet.main(['7', '--logs', str(logs)]) == 1
    assert trial_sheet.main(['8', '--logs', str(logs)]) == 1
    assert trial_sheet.main(['16', '--logs', str(logs)]) == 1
    assert (trials / 'trial_sheet.csv').read_text() == before
    capsys.readouterr()
    assert trial_sheet.main([]) == 0
    assert 'trials with a run: 1 of 15, written pass: 0 (REQ-02 needs 13 of 15)' in capsys.readouterr().out
    p = subprocess.run([sys.executable, os.path.join(PKG, 'tools', 'trial_sheet.py')], capture_output=True,
                       text=True, env=dict(os.environ, VN_TRIALS=str(trials)), timeout=60)
    assert p.returncode == 0 and 'run_20261118_120000' in p.stdout


# 18 Nov correction 2: one fixed sensor x, body_front_m unchanged in the package yaml

def test_correction_2_numbers():
    import yaml
    cfg = yaml.safe_load(open(os.path.join(PKG, 'config', 'm4_params.yaml')))['/**']['ros__parameters']
    assert cfg['low_x_m'] == Params().low_x_m == 0.199 and 'low_ahead_m' not in cfg
    assert cfg['body_front_m'] == Params().body_front_m == 0.195
    assert cfg['near_timeout_s'] == Params().near_timeout_s == 0.3
