"""v3 low obstacle sensors: the Arduino program on a made-up board, the line parser and the stop filter
with a made-up Arduino, the real node on fake ROS (ranges, flags, log, modes, TF, a real tty), the port
picker on a made-up /dev and /sys, and the start script."""
import csv
import math
import os
import select
import shutil
import subprocess
import sys
import termios

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, PKG)

import fake_ros  # noqa: E402
fake_ros.install()

from vectornav_m4 import low, low_node  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402

from std_msgs.msg import String  # noqa: E402

P = Params()
LINE_S = 0.09           # one round of the Arduino: three 30 ms slots
CLEAR = '800,900,1000'
SKETCH = os.path.join(PKG, 'firmware', 'vn_low', 'vn_low.ino')
STUB = os.path.join(HERE, 'arduino_stub')
GXX = shutil.which('g++')


# a made-up Arduino and the filter

class Wire:
    """A made-up Arduino: the lines it sends and when."""

    def __init__(self):
        self.t, self.out = 0.0, []

    def send(self, text, n=1):
        for _ in range(n):
            self.t += LINE_S
            self.out.append((round(self.t, 3), text))
        return self

    def quiet(self, seconds):
        self.t += seconds
        return self


def ready(n=15):
    """Self test done and every sensor clear for over a second: the stop is off."""
    return Wire().send(CLEAR, n)


def play(wire, state='', until=None, explained=low.no_wall):
    """Every line through parse_line into a LowFilter, ticked at 20 Hz. Returns the filter and
    [(t, stop, near, why)] at every tick."""
    f = low.LowFilter(P)
    lines = list(wire.out)
    end = wire.t + 0.05 if until is None else until
    trace, k = [], 0
    while k * 0.01 <= end + 1e-9:
        t = round(k * 0.01, 3)
        while lines and lines[0][0] <= t + 1e-9:
            mm = low.parse_line(lines.pop(0)[1])
            if mm is not None:
                f.update(t, mm, state, explained)
        if k % 5 == 0:
            f.tick(t, state)
            trace.append((t, f.stop, f.near(t), f.why))
        k += 1
    return f, trace


def at(trace, t):
    """The tick at or just before time t."""
    return [row for row in trace if row[0] <= t + 1e-9][-1]


def stops_after(trace, t0):
    return [row for row in trace if row[0] > t0 and row[1]]


def test_parse_good_lines():
    assert low.parse_line('212,0,-1') == (212, 0, -1)
    assert low.parse_line(' 212 , 0 ,  -1 \r\n') == (212, 0, -1)
    assert low.parse_line(b'300,301,302\r\n') == (300, 301, 302)
    assert low.parse_line('0,0,0') == (0, 0, 0)


@pytest.mark.parametrize('line', [
    '# vn_low v3, slot ms 30', '# raw C rise_us 460 high_us 1203 mm 207', '', '  \r\n', '12,0', '1,2,3,4',
    '12,,3', 'a,b,c', '1.5,2,3', '-2,0,0', '99999,0,0', '12,0300,0,0', '212,0,-1212', b'\xff\xfe,1,2',
    chr(0x661) + chr(0x662) + ',0,0', '0x10,0,0', '1e3,0,0', '1' * 300, '212,0,-1212,0,-1'])
def test_parse_rejects_broken_lines(line):
    assert low.parse_line(line) is None


def test_no_echo_is_plus_infinity_never_zero_and_a_dead_wire_is_nan():
    assert low.to_range(0) == math.inf
    assert math.isnan(low.to_range(-1))
    assert low.to_range(250) == pytest.approx(0.25)
    f, tr = play(ready().send('0,0,0', 20))
    assert not tr[-1][1] and not tr[-1][2]          # no echo is far: no stop, not near
    assert f.r == [math.inf] * 3 and f.cls == ['no_echo'] * 3


def test_no_data_from_the_start_and_after_silence():
    f, tr = play(Wire().quiet(2.0))
    assert all(row[1] and row[2] and row[3] == 'no data' for row in tr)
    assert f.status(2.0) == 'no data'
    w = ready()
    last = w.t
    w.quiet(1.0)
    first = w.t + LINE_S
    w.send(CLEAR, 20)
    f, tr = play(w)
    assert not at(tr, last + 0.45)[1]
    assert at(tr, last + 0.55)[1:] == (True, True, 'no data')
    # lines again: held for low_release_s more, then free
    assert at(tr, first + 0.05)[1] and at(tr, first + P.low_release_s - 0.06)[1]
    assert not at(tr, first + P.low_release_s + 0.05)[1]


def test_broken_lines_and_garbage_are_no_data_never_a_range():
    w = ready()
    last = w.t
    for text in ('12,0', 'abc', '99999,0,0', '#raw', '1,2,3,4', '0x50,0,0', '80,,0', '\x00\x00'):
        w.send(text, 2)
    f, tr = play(w)
    assert not at(tr, last + 0.45)[1]
    assert at(tr, last + 0.55)[1] and tr[-1][3] == 'no data'
    assert not any('hard' in row[3] or 'close' in row[3] for row in tr)


def test_two_in_a_row_stop_and_a_single_false_echo_is_ignored():
    w = ready()
    t0 = w.t
    f, tr = play(w.send('1000,200,1000').send(CLEAR, 5).send('1000,1000,180').send(CLEAR, 5))
    assert not stops_after(tr, t0)
    # one reading each from two sensors is not two in a row
    f, tr = play(ready().send('200,900,1000').send('800,200,1000').send(CLEAR, 5))
    assert not stops_after(tr, t0)
    w = ready().send('1000,200,1000', 2)
    f, tr = play(w)
    assert tr[-1][1] and tr[-1][3] == 'close centre 0.20 m'
    assert not at(tr, w.t - LINE_S + 0.01)[1]       # not on the first one
    assert f.status(w.t) == 'close centre 0.20 m'


def test_one_reading_under_low_hard_m_stops_at_once():
    w = ready()
    t0 = w.t
    f, tr = play(w.send('1000,900,100'))
    assert tr[-1][1] and tr[-1][3] == 'hard right 0.10 m'
    assert at(tr, t0 + LINE_S + 0.05)[1]            # at the next 20 Hz tick
    # under low_min_m is not a reading
    f, tr = play(ready().send('10,900,1000'))
    assert not stops_after(tr, t0) and f.cls == ['out', 'clear', 'clear']


def test_release_after_low_release_s_of_clear_readings():
    w = ready().send('1000,200,1000', 2).send('1000,300,1000', 3)      # 0.30: not clear, not a new stop
    first = w.t + LINE_S
    w.send(CLEAR, 20)
    f, tr = play(w)
    held = [row for row in tr if first - 0.25 < row[0] < first + P.low_release_s - 1e-6]
    assert held and all(row[1] for row in held)
    assert all(row[3] == 'close centre 0.20 m' for row in held)
    free = [row for row in tr if not row[1] and row[0] > first]
    assert free and first + P.low_release_s - 1e-6 <= free[0][0] <= first + P.low_release_s + 0.05 + 1e-6
    assert f.status(free[0][0]) == 'ok'
    # one reading under low_release_m starts the second again
    w = ready().send('1000,200,1000', 2).send(CLEAR, 8).send('1000,340,1000')
    again = w.t + LINE_S
    w.send(CLEAR, 20)
    f, tr = play(w)
    assert at(tr, again - LINE_S)[1]                # still held when the 0.34 came
    free = [row for row in tr if not row[1] and row[0] > again - LINE_S]
    assert free[0][0] >= again + P.low_release_s - 1e-6


def test_dead_wire_is_a_fault_after_low_stale_s():
    w = ready()
    first = w.t + LINE_S
    w.send('-1,900,1000', 12)
    f, tr = play(w)
    assert not at(tr, first + P.low_stale_s - 0.06)[1]
    assert at(tr, first + P.low_stale_s + 0.1)[1:] == (True, False, 'fault left')
    assert f.cls == ['fault', 'clear', 'clear'] and math.isnan(f.r[0])
    # a single -1 now and then is no fault
    w = ready()
    t0 = w.t
    for _ in range(6):
        w.send('-1,900,1000').send(CLEAR, 2)
    f, tr = play(w)
    assert not stops_after(tr, t0)
    # back to good readings: free after low_release_s
    w = ready().send('-1,-1,1000', 12)
    back = w.t + LINE_S
    f, tr = play(w.send(CLEAR, 20))
    assert at(tr, back - 0.01)[3] == 'fault left, centre'
    free = [row for row in tr if not row[1] and row[0] > back]
    assert free and free[0][0] >= back + P.low_release_s - 1e-6


def test_self_test_holds_until_each_sensor_gave_a_real_reading():
    w = Wire().send('0,0,0', 20)
    f, tr = play(w)
    assert tr[-1][1:] == (True, False, 'self test: waiting for left, centre, right')
    w.send('0,900,0', 3).send('2500,0,0', 10)         # beyond low_max_m is not a real reading
    f, tr = play(w)
    assert tr[-1][3] == 'self test: waiting for left, right'
    assert f.status(w.t) == 'self test: waiting for left, right'
    w.send('500,0,1200')                              # the box held in front of each sensor that saw nothing
    f, tr = play(w)
    assert tr[-1][1:] == (False, True, '')            # every one was clear for long enough already
    assert f.status(w.t) == 'ok'
    # a dead wire says so, before the self test
    f, tr = play(Wire().send('0,900,-1', 12))
    assert tr[-1][3] == 'fault right'


def test_near_flag():
    w = ready()
    t0 = w.t
    w.send('550,900,1000').send(CLEAR, 20)
    f, tr = play(w)
    assert not at(tr, t0)[2]
    assert at(tr, t0 + LINE_S + 0.01)[2]
    assert at(tr, t0 + LINE_S + P.low_release_s - 0.02)[2]          # held, so the speed does not flicker
    assert not at(tr, t0 + LINE_S + P.low_release_s + 0.06)[2]
    assert not stops_after(tr, t0)                                  # near is not a stop
    assert f.cls == ['clear'] * 3
    f, tr = play(ready().send('1000,590,1000'))
    assert f.cls[1] == 'near' and tr[-1][2]


@pytest.mark.parametrize('state', low.PHASE2_STATES)
def test_phase2_only_the_centre_stops_with_passage_walls(state):
    walls = ['%d,%d,%d' % (110 + 190 * k // 19, 800, 300 - 190 * k // 19) for k in range(20)]
    w = ready()
    t0 = w.t
    for text in walls + walls[::-1]:
        w.send(text)
    f, tr = play(w, state=state)
    assert not stops_after(tr, t0) and tr[-1][3] == ''
    assert f.status(w.t) == 'ok'
    assert tr[-1][2]                                # near: the walls are close, the speed stays low
    # the same walls while driving to the waypoint: the sides count
    f, tr = play(w, state='DRIVING')
    assert stops_after(tr, t0) and 'left' in tr[-1][3]
    # the centre still stops (v3.1: under its own pass_low_stop_m of 0.20 m in these states)
    f, tr = play(ready().send('150,170,150', 2), state=state)
    assert tr[-1][1] and tr[-1][3] == 'close centre 0.17 m'
    f, tr = play(ready().send('150,220,150', 2), state=state)
    assert not tr[-1][1]                            # 0.22 m stops while driving to the waypoint, not here
    # a dead side wire does not stop either, but the status says so
    f, tr = play(ready().send('-1,900,1000', 12), state=state)
    assert not stops_after(tr, t0)
    assert f.status(tr[-1][0]) == 'ok, fault left ignored in %s' % state


def test_v32_wall_hook_only_changes_the_class_for_now():
    f, tr = play(ready().send('1000,200,1000', 2), explained=lambda name, r: name == 'centre')
    assert f.cls == ['clear', 'wall', 'clear']
    assert tr[-1][1]                                # v3: a wall reading still stops
    assert low.no_wall('centre', 0.2) is False


def test_mode_setting():
    assert low.mode_of('off') == ('off', '')
    assert low.mode_of('stop') == ('stop', '')
    assert low.mode_of(' Full ') == ('full', '')
    assert low.mode_of(False) == ('off', '')        # off without quotes in a yaml
    assert low.mode_of('False') == ('off', '')      # ... as param() hands it over
    mode, warn = low.mode_of('ful')
    assert mode == 'stop' and 'ful' in warn


def test_node_and_arbiter_read_low_mode_the_same_way():
    from vectornav_m4 import arbiter
    for text in ('off', ' OFF ', False, 'False', 'stop', 'full', 'Full', 'ful', '', '0', 'no', 'on'):
        assert (low.mode_of(text)[0] != 'off') == arbiter.low_on(Params(low_mode=text)), text


def test_tf_numbers_and_pitch_sign():
    poses = {f: (x, y, z, q) for f, x, y, z, q in low.sensor_poses(P)}
    assert sorted(poses) == ['low_centre', 'low_left', 'low_right']
    assert [poses[f][1] for f in low.FRAMES] == [0.050, 0.0, -0.050]
    for f in low.FRAMES:
        x, y, z, (qx, qy, qz, qw) = poses[f]
        assert x == pytest.approx(0.199) and z == 0.045
        assert qx == 0.0 and qz == 0.0 and qy == pytest.approx(math.sin(math.radians(-1.5)))
        # where the sensor's +X points in base_footprint: up by 3 deg
        fz = 2.0 * (qx * qz - qw * qy)
        fx = 1.0 - 2.0 * (qy * qy + qz * qz)
        assert math.degrees(math.atan2(fz, fx)) == pytest.approx(3.0)


def test_tf_x_is_fixed_whatever_the_rear_axle_of_the_robot_file():
    # 18 Nov correction 2: base_footprint is tied to the LiDAR, so the faces sit at x 0.199 with any rear_axle_x_m
    for axle in (-0.085, -0.020):
        p = Params(rear_axle_x_m=axle)
        assert all(x == pytest.approx(0.199) for _, x, _, _, _ in low.sensor_poses(p))
    assert all(x == pytest.approx(0.25) for _, x, _, _, _ in low.sensor_poses(Params(low_x_m=0.25)))
    assert not hasattr(Params(), 'low_ahead_m')


# the node on fake ROS

class FakePort:
    """Stands in for LowPort: the wire's lines, at their times."""

    def __init__(self, wire):
        self.lines = [(t, text.encode() if isinstance(text, str) else text) for t, text in wire.out]
        self.fd = None

    def poll(self, now):
        out = []
        while self.lines and self.lines[0][0] <= now + 1e-9:
            out.append(self.lines.pop(0)[1])
        return out, False

    def close(self):
        pass


GOT_TOPICS = ('/vn/low/left', '/vn/low/centre', '/vn/low/right', '/vn/low_stop', '/vn/low_near', '/vn/low_status')


def make_node(tmp_path, monkeypatch, wire=None, **overrides):
    monkeypatch.setattr(low_node, 'pick_port', lambda want, *a: (None, 'no port in the tests'))
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path), **overrides}
    node = low_node.LowSensorNode()
    if wire is not None:
        node.port = FakePort(wire)
    node.got = {t: [] for t in GOT_TOPICS}
    for t in GOT_TOPICS:
        fake_ros.Bus.subs.setdefault(t, []).append(lambda m, t=t: node.got[t].append((fake_ros.Clock.t, m)))
    return node


def step(node, seconds, every=None):
    end = fake_ros.Clock.t + seconds
    while fake_ros.Clock.t < end - 1e-9:
        fake_ros.Clock.t = round(fake_ros.Clock.t + 0.01, 3)
        if every:
            every(fake_ros.Clock.t)
        node.run_timers()


def flags(node, topic):
    return [(round(t, 2), m.data) for t, m in node.got[topic]]


def test_node_publishes_ranges_flags_status_and_log(tmp_path, monkeypatch):
    w = ready().send('0,-1,550', 3).send('1000,200,10', 2).send(CLEAR, 15)
    node = make_node(tmp_path, monkeypatch, w)
    step(node, w.t + 0.1)
    left = node.got['/vn/low/left']
    assert len(left) == len(w.out)
    m = left[0][1]
    assert (m.header.frame_id, m.radiation_type, m.field_of_view, m.min_range, m.max_range) == \
        ('low_left', 0, 0.26, 0.02, 2.0)
    assert m.radiation_type == low_node.Range.ULTRASOUND
    assert [mm[1].range for mm in left[15:17]] == [math.inf, math.inf]
    assert math.isnan(node.got['/vn/low/centre'][15][1].range)
    assert node.got['/vn/low/right'][15][1].range == pytest.approx(0.55)
    # 20 Hz flags, stopped at the start, free after the self test, stopped by the two close ones
    stops = flags(node, '/vn/low_stop')
    assert len([s for s in stops if 1.0 < s[0] <= 2.0]) == 20
    assert stops[0][1] is True and any(not s[1] for s in stops) and stops[-1][1] is False
    status = [m.data for _, m in node.got['/vn/low_status']]
    assert status[0] == 'no data' and 'ok' in status and 'close centre 0.20 m' in status
    said = [ln[1] for ln in node.logger.lines]
    assert 'LOW STOP: no data' in said and 'LOW STOP: close centre 0.20 m' in said
    assert any(s.startswith('LOW CLEAR') for s in said)
    node.on_stop()
    rows = list(csv.reader(open(node.log.path)))
    assert ','.join(rows[0]) == ('t,left_mm,centre_mm,right_mm,left_class,centre_class,right_class,stop,near,'
                                 'why,mark_x,mark_y,state')
    body = rows[1:]
    assert ['0', '-1', '550', 'no_echo', 'fault', 'near'] in [r[1:7] for r in body]
    assert ['1000', '200', '10', 'clear', 'near', 'out'] in [r[1:7] for r in body]
    assert any(r[9] == 'close centre 0.20 m' and r[7] == '1' and r[10:12] == ['', ''] for r in body)
    assert any(r[1:4] == ['', '', ''] and r[9] == 'no data' for r in body)      # the change logged by itself
    assert os.path.exists(node.log.path.replace('.csv', '_params.json'))


@pytest.mark.parametrize('mode,said', [('off', 'off'), ('stop', 'stop'), ('full', 'full'), (False, 'off'),
                                       ('Full', 'full'), ('ful', 'stop')])
def test_node_sends_the_true_flags_in_every_mode(tmp_path, monkeypatch, mode, said):
    w = ready().send('1000,200,1000', 2).send(CLEAR, 15)
    node = make_node(tmp_path, monkeypatch, w, low_mode=mode)
    step(node, w.t + 0.1)
    assert node.mode == said
    assert any(ln[1].startswith('LOW MODE: %s (' % said) for ln in node.logger.lines)
    assert any(ln[0] == 'warn' and 'not off, stop or full' in ln[1] for ln in node.logger.lines) == (mode == 'ful')
    stops = [s for _, s in flags(node, '/vn/low_stop')]
    assert stops[0] and not stops[-1] and stops.count(True) > 20
    first_free = stops.index(False)
    assert True in stops[first_free:]                    # the close stop is sent in mode off too
    node.on_stop()


def test_node_phase2_follows_vn_state(tmp_path, monkeypatch):
    w = ready()
    t0 = w.t
    w.send('120,800,150', 30)
    node = make_node(tmp_path, monkeypatch, w)
    state = {'s': 'PASSAGE', 'until': t0 + 1.5}

    def planner(t):
        if t <= state['until'] and round(t * 100) % 20 == 0:
            fake_ros.Bus.publish('/vn/state', String(data=state['s']))
    step(node, w.t + 0.05, every=planner)
    stops = [(t, s) for t, s in flags(node, '/vn/low_stop') if t > t0]
    # free between the passage walls; once the planner is quiet for state_timeout_s, the sides count again
    assert not any(s for t, s in stops if t < state['until'])
    assert any(s for t, s in stops if t > state['until'] + P.state_timeout_s + 0.1)
    node.on_stop()
    rows = list(csv.reader(open(node.log.path)))
    assert any(r[-1] == 'PASSAGE' for r in rows) and rows[-1][-1] == ''


def test_node_sends_the_three_sensor_frames(tmp_path, monkeypatch):
    make_node(tmp_path, monkeypatch, rear_axle_x_m=-0.020, low_x_m=0.199, low_y_m=0.05, low_z_m=0.045,
              low_pitch_deg=3.0)
    st = fake_ros.Tf.static
    assert sorted(st) == ['low_centre', 'low_left', 'low_right']
    for name, y in (('low_left', 0.05), ('low_centre', 0.0), ('low_right', -0.05)):
        t = st[name]
        assert t.header.frame_id == 'base_footprint'
        tr, q = t.transform.translation, t.transform.rotation
        assert tr.x == pytest.approx(0.199) and (tr.y, tr.z) == (y, 0.045)
        assert q.y == pytest.approx(-0.0261769, abs=1e-6) and q.w == pytest.approx(0.9996573, abs=1e-6)


def test_node_reads_a_real_tty_never_writes_and_finds_it_again_after_a_cable_pull(tmp_path, monkeypatch):
    try:
        m1, s1 = os.openpty()
    except OSError:
        pytest.skip('no pty here')
    plugged = [os.ttyname(s1)]
    node = make_node(tmp_path, monkeypatch)
    monkeypatch.setattr(low_node, 'pick_port',
                        lambda want, *a: (plugged[-1], plugged[-1] + ', test') if plugged[-1] else (None, 'unplugged'))
    step(node, 0.05)
    fd = node.port.fd
    assert fd is not None
    a = termios.tcgetattr(fd)
    assert not a[3] & (termios.ECHO | termios.ICANON) and a[4] == a[5] == termios.B115200
    assert a[2] & termios.CSIZE == termios.CS8 and not a[2] & termios.PARENB
    os.write(m1, b'12,0,0\r\n# vn_low v3, slot ms 30\r\n')   # the end of a line already on its way: dropped
    for _ in range(25):
        os.write(m1, b'800,900,1000\r\n')
        step(node, LINE_S)
    assert len(node.got['/vn/low/centre']) == 25
    assert not any('hard' in m.data for _, m in node.got['/vn/low_status'])
    assert flags(node, '/vn/low_stop')[-1][1] is False
    assert any('Arduino: # vn_low v3' in ln[1] for ln in node.logger.lines)
    assert any('opened %s' % plugged[0] in ln[1] for ln in node.logger.lines)
    assert not select.select([m1], [], [], 0)[0]           # nothing came back: no echo, no write
    # cable pulled: no data at once
    plugged.append(None)
    os.close(m1)
    t_pull = fake_ros.Clock.t
    step(node, 0.02)
    assert any('LOW SENSOR PORT LOST' in ln[1] for ln in node.logger.lines)
    assert [s for t, s in flags(node, '/vn/low_stop') if t > t_pull][0] is True
    assert node.port.fd is None
    step(node, 1.5)
    # plugged in again (a new device file): found and opened within REOPEN_S
    m2, s2 = os.openpty()
    plugged.append(os.ttyname(s2))
    step(node, low_node.REOPEN_S + 0.05)
    assert node.port.fd is not None
    for _ in range(25):
        os.write(m2, b'800,900,1000\r\n')
        step(node, LINE_S)
    assert flags(node, '/vn/low_stop')[-1][1] is False
    node.on_stop()
    for left_open in (s1, m2, s2):
        os.close(left_open)


# the port picker on a made-up /dev and /sys

def usb(tmp_path, tty, vid, pid, by_id=None, serial_port=False):
    """A made-up USB serial device: /dev/<tty>, its /sys entry with idVendor, and a by-id name."""
    dev, sysr = tmp_path / 'dev', tmp_path / 'sys'
    (dev / 'serial' / 'by-id').mkdir(parents=True, exist_ok=True)
    (sysr / 'class' / 'tty').mkdir(parents=True, exist_ok=True)
    (dev / tty).write_text('')
    if vid:
        usbdev = sysr / 'devices' / 'usb1' / ('1-%s' % tty)
        iface = usbdev / ('1-%s:1.0' % tty)
        iface.mkdir(parents=True)
        (usbdev / 'idVendor').write_text(vid + '\n')
        (usbdev / 'idProduct').write_text(pid + '\n')
        target = iface / tty if serial_port else iface     # a ttyUSB sits one folder lower
        target.mkdir(exist_ok=True)
        (sysr / 'class' / 'tty' / tty).mkdir()
        os.symlink(str(target), str(sysr / 'class' / 'tty' / tty / 'device'))
    if by_id:
        os.symlink('../../' + tty, str(dev / 'serial' / 'by-id' / by_id))
    return str(dev), str(sysr)


def robot(tmp_path, nano=True):
    """The robot's USB devices: motor controller (also a ttyACM), LiDAR adapter, and the Nano Every."""
    usb(tmp_path, 'ttyACM0', '1a86', '55d4', by_id='usb-1a86_USB_Single_Serial_5434-if00')
    usb(tmp_path, 'ttyUSB0', '1a86', '7523', by_id='usb-1a86_USB_Serial-if00-port0', serial_port=True)
    if nano:
        usb(tmp_path, 'ttyACM1', '2341', '0058', by_id='usb-Arduino_LLC_Arduino_Nano_Every_A1B2C3-if00')
    return str(tmp_path / 'dev'), str(tmp_path / 'sys')


def test_port_picker_finds_the_nano_every_and_nothing_else(tmp_path):
    dev, sysr = robot(tmp_path)
    assert low_node.usb_vendor(os.path.join(dev, 'ttyUSB0'), sysr) == '1a86'
    path, note = low_node.pick_port(os.path.join(dev, 'vn_low'), dev, sysr)
    assert os.path.realpath(path) == os.path.join(dev, 'ttyACM1')
    assert 'Nano_Every' in path and 'vn_low is missing' in note and 'USB vendor 2341' in note
    # our own rule /dev/vn_low on the Nano: used as it is
    os.symlink('ttyACM1', os.path.join(dev, 'vn_low'))
    path, note = low_node.pick_port(os.path.join(dev, 'vn_low'), dev, sysr)
    assert path == os.path.join(dev, 'vn_low') and 'ttyACM1, USB vendor 2341' in note


@pytest.mark.parametrize('tty', ['ttyACM0', 'ttyUSB0'])
def test_port_picker_refuses_the_controller_and_the_lidar_even_when_named(tmp_path, tty):
    dev, sysr = robot(tmp_path)
    os.symlink(tty, os.path.join(dev, 'vn_low'))         # a wrong udev rule
    path, note = low_node.pick_port(os.path.join(dev, 'vn_low'), dev, sysr)
    assert path is None and 'is not an Arduino, USB vendor 1a86: not opened' in note
    path, note = low_node.pick_port(os.path.join(dev, tty), dev, sysr)
    assert path is None


def test_port_picker_without_a_nano_or_with_two(tmp_path):
    dev, sysr = robot(tmp_path, nano=False)
    path, note = low_node.pick_port(os.path.join(dev, 'vn_low'), dev, sysr)
    assert path is None and 'no Arduino Nano Every is plugged in' in note
    usb(tmp_path, 'ttyACM1', '2341', '0058', by_id='usb-Arduino_LLC_Arduino_Nano_Every_A1-if00')
    usb(tmp_path, 'ttyACM2', '2341', '0058')
    path, note = low_node.pick_port(os.path.join(dev, 'vn_low'), dev, sysr)
    assert path is None and '2 Arduinos' in note and 'set low_port' in note


def test_port_picker_when_sys_says_nothing(tmp_path):
    dev, _ = robot(tmp_path)
    empty = str(tmp_path / 'nosys')
    os.mkdir(empty)
    assert low_node.usb_vendor(os.path.join(dev, 'ttyACM1'), empty) is None
    # only the by-id name of a Nano Every is then good enough
    path, note = low_node.pick_port(os.path.join(dev, 'vn_low'), dev, empty)
    assert os.path.realpath(path) == os.path.join(dev, 'ttyACM1') and 'by-id name' in note
    path, note = low_node.pick_port(os.path.join(dev, 'ttyACM0'), dev, empty)
    assert path is None and 'USB vendor not known' in note


def test_port_picker_vendor_wins_over_a_name(tmp_path):
    dev, sysr = usb(tmp_path, 'ttyACM0', '1a86', '55d4', by_id='usb-Arduino_LLC_Arduino_Nano_Every_FAKE-if00')
    path, note = low_node.pick_port(os.path.join(dev, 'vn_low'), dev, sysr)
    assert path is None


def test_low_port_never_opens_a_port_that_is_not_an_arduino(tmp_path, monkeypatch):
    dev, sysr = robot(tmp_path, nano=False)
    opened = []
    monkeypatch.setattr(low_node, 'open_port', lambda path: opened.append(path) or 99)
    logger = fake_ros._Logger('t')
    port = low_node.LowPort(os.path.join(dev, 'vn_low'), logger, dev, sysr)
    for k in range(30):
        assert port.poll(k * 0.1) == ([], False)
    assert opened == [] and port.fd is None
    assert [ln for ln in logger.lines if ln[0] == 'error'] == [
        ('error', 'LOW SENSORS: no port. %s is missing and no Arduino Nano Every is plugged in'
         % os.path.join(dev, 'vn_low'))]


# the Arduino program

def test_sketch_folder_name_pins_and_settings():
    text = open(SKETCH).read()
    assert os.path.basename(os.path.dirname(SKETCH)) + '.ino' == os.path.basename(SKETCH)
    assert 'const unsigned long SLOT_MS = 30;' in text
    assert 'TRIG[3] = {2, 4, 6}' in text and 'ECHO[3] = {3, 5, 7}' in text
    assert 'Serial.begin(115200)' in text and 'high * 10UL / 58' in text
    assert 'Serial.write' not in text


@pytest.mark.skipif(GXX is None, reason='no g++ here')
def test_sketch_compiles_as_cpp_against_the_arduino_stub():
    r = subprocess.run([GXX, '-std=gnu++11', '-fsyntax-only', '-Wall', '-Wextra', '-Werror', '-x', 'c++',
                        '-include', 'Arduino.h', '-I', STUB, SKETCH], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


@pytest.fixture(scope='module')
def sim(tmp_path_factory):
    if GXX is None:
        pytest.skip('no g++ here')
    exe = str(tmp_path_factory.mktemp('sim') / 'sim')
    r = subprocess.run([GXX, '-std=gnu++11', '-Wall', '-Wextra', '-I', STUB, '-o', exe,
                        os.path.join(STUB, 'sim.cpp')], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr

    def run(seconds, left, centre, right, *keys):
        out = subprocess.run([exe, str(seconds), str(left), str(centre), str(right), *keys],
                             capture_output=True, timeout=60).stdout.decode()     # bytes: keep the CR
        return [(int(ln.split('\t')[0]), ln.split('\t', 1)[1]) for ln in out.split('\n') if ln]
    return run


def test_sketch_on_a_made_up_board(sim):
    # left 200 mm, centre no echo (ECHO high 38 ms), right dead wire
    lines = sim(2.0, 1160, 38000, 'dead')
    assert lines[0][1].startswith('# vn_low v3') and lines[0][1].endswith('\r')
    data = [(t, low.parse_line(text)) for t, text in lines[1:]]
    assert all(mm == (200, 0, -1) for _, mm in data)
    times = [t for t, _ in data]
    assert {b - a for a, b in zip(times, times[1:])} <= {89, 90, 91}     # one line per 90 ms round
    assert len([t for t in times if t < 1000]) == 11
    # a sensor still busy from its last ping (no echo time longer than a round) and a stuck ECHO: -1
    lines = sim(1.0, 1160, 100000, 'stuck')
    data = [low.parse_line(text) for _, text in lines[1:]]
    assert {mm[1] for mm in data} == {0, -1} and {mm[2] for mm in data} == {-1}


def test_sketch_raw_mode(sim):
    lines = sim(1.6, 1160, 300000, 'dead', '100:r\\n', '700:# raw mode on\\n', '800: r', '1300:r')
    text = [t for _, t in lines]
    assert '# raw mode on, one line per sensor. r again to stop it\r' in text
    assert '# raw L rise_us 460 high_us 1160 mm 200\r' in text
    assert '# raw C rise_us 460 high_us 250000+ no_echo mm 0\r' in text
    assert '# raw R dead: ECHO never went high mm -1\r' in text
    # an echo of our own lines, or an r inside a line, does not switch it; a typed r (no Enter) does
    assert text.count('# raw mode off\r') == 1
    off = [t for t, x in lines if x == '# raw mode off\r'][0]
    assert off >= 1300 and not [x for t, x in lines if t > off + 300 and x.startswith('# raw ')]
    # the node still gets its lines in raw mode, and skips the raw ones
    assert [low.parse_line(x) for x in text if not x.startswith('#')][0] == (200, 0, -1)
    assert all(low.parse_line(x) is None for x in text if x.startswith('#'))


def test_sketch_with_no_echo_time_longer_than_its_slot(sim):
    data = [low.parse_line(x) for _, x in sim(1.0, 38000, 38000, 38000)[1:]]
    assert data and all(mm == (0, 0, 0) for mm in data)


# settings and the start script

def test_low_settings_have_safe_defaults_and_a_yaml_line():
    assert P.low_mode == 'off' and P.low_port == '/dev/vn_low'
    assert (P.low_stop_m, P.low_confirm_n, P.low_hard_m, P.low_release_m, P.low_release_s, P.low_stale_s) == \
        (0.25, 2, 0.12, 0.35, 1.0, 0.5)
    assert (P.low_x_m, P.low_y_m, P.low_z_m, P.low_pitch_deg, P.low_slow_m, P.low_min_m, P.low_max_m) == \
        (0.199, 0.050, 0.045, 3.0, 0.60, 0.02, 2.0)
    cfg = yaml.safe_load(open(os.path.join(PKG, 'config', 'm4_params.yaml')))['/**']['ros__parameters']
    for name in (f for f in vars(P) if f.startswith('low_')):
        assert cfg[name] == getattr(P, name), name
    assert cfg['low_mode'] == 'off'                     # in quotes: a bare off would be read as false


def test_setup_has_the_program():
    assert "'vn_low_sensors = vectornav_m4.low_node:main'" in open(os.path.join(PKG, 'setup.py')).read()


START = os.path.join(PKG, 'scripts', 'vn_low_start.sh')


def fake_ros2(tmp_path, nodes=''):
    b = tmp_path / 'bin'
    b.mkdir(exist_ok=True)
    (tmp_path / 'nodes.txt').write_text(nodes)
    (b / 'ros2').write_text('#!/usr/bin/env bash\n'
                            'if [ "$1 $2" = "node list" ]; then cat "%s"; exit 0; fi\n'
                            'echo "RAN: ros2 $*"\n' % (tmp_path / 'nodes.txt'))
    (b / 'ros2').chmod(0o755)
    env = dict(os.environ, PATH='%s:%s' % (b, os.environ['PATH']), HOME=str(tmp_path),
               VN_PARAMS=os.path.join(PKG, 'config', 'm4_params.yaml'), VN_LOGS=str(tmp_path / 'logs'))
    return env


def test_start_script_starts_the_node_with_the_robot_settings(tmp_path):
    env = fake_ros2(tmp_path, '/vn_planner\n/amcl\n')
    r = subprocess.run(['bash', START], env=env, capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stdout + r.stderr
    assert 'LOW MODE: off' in r.stdout
    assert ('RAN: ros2 run vectornav_m4 vn_low_sensors --ros-args --params-file %s'
            % env['VN_PARAMS']) in r.stdout
    assert 'low sensors started' in open(tmp_path / 'logs' / 'vn_drill_log.txt').read()


def test_start_script_refuses_a_second_copy(tmp_path):
    env = fake_ros2(tmp_path, '/vn_planner\n/vn_low_sensors\n')
    r = subprocess.run(['bash', START], env=env, capture_output=True, text=True, timeout=30)
    assert r.returncode == 1 and 'NOT STARTED' in r.stdout and 'RAN:' not in r.stdout


def test_no_long_dashes_in_the_new_files():
    for path in (SKETCH, START, os.path.join(PKG, 'vectornav_m4', 'low.py'),
                 os.path.join(PKG, 'vectornav_m4', 'low_node.py'), __file__,
                 os.path.join(STUB, 'Arduino.h'), os.path.join(STUB, 'sim.cpp')):
        text = open(path, encoding='utf-8').read()
        assert chr(0x2014) not in text and chr(0x2013) not in text, path
