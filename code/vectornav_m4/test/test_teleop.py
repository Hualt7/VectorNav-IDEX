"""The keyboard drive tools/vn_teleop.py: its key rules with a made-up clock, and the real script in a
made-up terminal on fake ROS (keys, auto-stop, Ctrl+C, kill, closed terminal)."""
import fcntl
import importlib.util
import os
import pty
import signal
import subprocess
import sys
import termios
import threading
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
TELEOP = os.path.abspath(os.path.join(HERE, '..', 'tools', 'vn_teleop.py'))
RUNNER = os.path.join(HERE, 'teleop_runner.py')

import fake_ros  # noqa: E402
fake_ros.install()

spec = importlib.util.spec_from_file_location('vn_teleop', TELEOP)
tele = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tele)


# key rules, no terminal

def held(drive, key, t0, seconds, first_gap, gap=0.09, dt=0.01):
    """What a Mac sends for a held key: one key, a wait, then repeats. Returns [(t, v)] every dt."""
    presses = [t0] + [t0 + first_gap + i * gap for i in range(int(max(0.0, seconds - first_gap) / gap) + 1)]
    presses = [t for t in presses if t <= t0 + seconds + 1e-9]
    out, t = [], t0
    while t <= t0 + seconds + 1e-9:
        while presses and presses[0] <= t + 1e-9:
            drive.key(key, presses.pop(0))
        drive.tick(t)
        out.append((t, drive.v))
        t += dt
    return out


def test_keys_do_what_they_did_before():
    d = tele.Drive()
    assert (d.v, d.speed, d.steer) == (0.0, 0.15, 0.0)
    for k, steer in (('a', 20.0), ('d', -20.0), ('A', 28.0), ('D', -28.0), ('c', 0.0)):
        d.key(k, 0.0)
        assert d.steer == steer and d.v == 0.0          # steering alone never starts a move
    d.key('w', 0.0)
    assert d.v == 0.15
    d.key('3', 0.1)
    assert d.v == 0.20 and d.speed == 0.20              # a speed key changes a move that is under way
    d.key('s', 0.2)
    assert d.v == -0.20
    d.key('1', 0.3)
    assert d.v == -0.10
    d.key('x', 0.4)
    assert d.v == 0.0
    d.key('2', 0.5)
    assert d.v == 0.0 and d.speed == 0.15               # a speed key at rest only sets the step
    d.key('w', 0.6)
    d.key(' ', 0.7)
    assert d.v == 0.0 and not d.quit
    d.key('q', 0.8)
    assert d.quit
    # the steering command is the same sum as before, and never exactly 0
    assert tele.wz_for(0.15, 20.0) == pytest.approx(0.15 * 0.36397 / 0.145, rel=1e-4)
    assert tele.wz_for(0.15, 0.0) == tele.TINY and tele.wz_for(0.0, 28.0) == tele.TINY


def test_caps_lock_keys_work():
    d = tele.Drive()
    d.key('W', 0.0)
    assert d.v == 0.15 and d.caps
    d.key('X', 0.1)
    assert d.v == 0.0                                   # the stop key works with Caps Lock on
    d.key('S', 0.2)
    assert d.v == -0.15
    d.key('C', 0.3)
    assert d.steer == 0.0
    d.key('A', 0.4)
    assert d.steer == 28.0                              # A and D keep their own meaning: full steer
    assert 'CAPS' not in d.note()                       # while moving the line says how to stop
    d.key(' ', 0.5)
    assert 'CAPS' in d.note()
    d.key('Q', 0.6)
    assert d.quit
    d2 = tele.Drive()
    d2.key('W', 0.0)
    d2.key('w', 0.1)
    assert not d2.caps


def test_tap_is_one_short_move():
    d = tele.Drive()
    d.key('w', 10.0)
    d.tick(10.59)
    assert d.v == 0.15
    d.tick(10.60)
    assert d.v == 0.0 and d.auto and d.note() == 'no key = stop'
    assert d.sending(10.7) and d.sending(11.59) and not d.sending(11.61)    # 1 s of zeros, then quiet


@pytest.mark.parametrize('first_gap', [0.225, 0.375, 0.525])       # the Mac's three shortest "delay until repeat"
def test_held_key_does_not_stutter_and_stops_after_let_go(first_gap):
    d = tele.Drive()
    track = held(d, 'w', 5.0, 3.0, first_gap)
    assert all(v == 0.15 for _, v in track)             # no stop while the key is held
    last_key = d.key_t
    t = 8.0
    while d.v != 0.0:
        t += 0.01
        d.tick(t)
    assert t - last_key == pytest.approx(tele.HOLD_S, abs=0.011)
    assert t - 8.0 <= tele.HOLD_S + 0.011               # let go, or the link died: stopped within 0.6 s


def test_slow_mac_setting_stutters_but_the_stop_time_holds():
    d = tele.Drive()
    track = held(d, 'w', 0.0, 3.0, first_gap=1.02)
    stopped = [t for t, v in track if v == 0.0]
    assert stopped and min(stopped) == pytest.approx(0.6, abs=0.011) and max(stopped) < 1.03
    assert all(v == 0.15 for t, v in track if t > 1.03)


def test_steering_keys_keep_it_moving_but_other_keys_do_not():
    d = tele.Drive()
    d.key('w', 0.0)
    for i, k in enumerate(['a', 'a', 'a', 'd', 'c', '1', 'A', 'D']):    # w let go, a steering key held in its place
        t = 0.4 + 0.4 * i
        d.tick(t)
        assert d.v != 0.0
        d.key(k, t)
    assert d.steer == -28.0 and d.v == 0.10
    d.key('w', 4.0)
    for i, k in enumerate(['k', '\r', '\t', '5', 'Z', '\x13']):         # not drive keys
        d.key(k, 4.1 + 0.1 * i)
    d.tick(4.6)
    assert d.v == 0.0                                    # stopped 0.6 s after the w


def test_arrow_keys_are_dropped_and_esc_does_not_eat_the_stop_key():
    f = tele.KeyFilter()
    assert f.feed(b'\x1b[A\x1b[D\x1bOP\x1b[1;5C', 0.0) == []        # up, left, F1, ctrl+right
    assert f.feed(b'w\x1b[Aa', 0.1) == ['w', 'a']
    assert f.feed(b'\x1b', 1.0) == [] and f.feed(b' ', 1.01) == [' ']   # ESC then SPACE at once: SPACE counts
    assert f.feed(b'\x1b', 2.0) == [] and f.feed(b'[', 2.01) == [] and f.feed(b'x', 5.0) == ['x']
    d = tele.Drive()
    for k in f.feed(b'\x1b[A\x1b[D', 6.0):
        d.key(k, 6.0)
    assert d.steer == 0.0                                # was: up arrow = full left, left arrow = full right


def test_hold_option_is_kept_in_range():
    assert tele.hold_from([]) == 0.6
    assert tele.hold_from(['--hold', '0.8']) == 0.8
    assert tele.hold_from(['--hold', '30']) == 1.0 and tele.hold_from(['--hold', '0']) == 0.3
    assert tele.hold_from(['--hold']) == 0.6 and tele.hold_from(['--hold', 'long']) == 0.6


def test_status_line_fits_an_80_column_terminal():
    d = tele.Drive()
    d.key('3', 0.0)
    d.key('D', 0.0)
    d.key('s', 0.0)
    for note_state in (lambda: None, lambda: d.tick(1.0), lambda: d.key('X', 2.0)):
        note_state()
        line = tele.status(d, 12).replace('\r', '').replace('\x1b[K', '')
        assert 'robot listening: 12' in line and len(line) <= 79, line
    assert 'NO DRIVERS' in tele.status(d, 0)


# the boxes of the run sheet that are pasted while the keyboard drive may still be open in that tab
PASTED = ['bash ~/vn_scripts/vn_pose.sh\n', 'bash ~/vn_scripts/vn_save_map.sh\n', 'python3 ~/vn_check.py finish\n',
          'ros2 topic pub --once /vn/go std_msgs/msg/String "{data: FINISH}"\n',
          'ros2 topic echo --once /vn/watch_ok\n', 'ros2 launch vectornav_m4 m4.launch.py drive:=false\n',
          'ros2 launch vectornav_m4 m4.launch.py drive:=true\n', 'ros2 node list\n',
          'pkill -INT -f "lib/vectornav_m4/vn_"\n']


@pytest.mark.parametrize('text', PASTED)
def test_a_pasted_line_never_moves_the_robot(text):
    # before, every w s a d c 1 2 3 in the pasted text was a drive key: the robot hopped 8 to 11 cm, mostly backward
    for cut in (None, 20, 7):                           # one read, or the paste comes in two pieces
        pieces = [text] if cut is None else [text[:cut], text[cut:]]
        for was_moving in (False, True):
            d = tele.Drive()
            if was_moving:
                d.key('w', 0.0)
            before = (d.speed, d.steer)
            for piece in pieces:
                d.keys(list(piece), 1.0)
            assert d.v == 0.0 and not d.quit, (text, cut, was_moving)
            assert (d.speed, d.steer) == before        # no speed step and no steering was left behind
            assert d.note() == 'PASTE IGNORED'
            d.key('w', 2.0)                             # the next real key works as always
            assert d.v == d.speed and d.note() == 'let go = stop'


def test_a_held_key_that_arrives_in_a_lump_still_drives():
    d = tele.Drive()
    d.keys(['w'], 0.0)                                  # the first key of a hold comes alone
    assert d.v == 0.15
    d.keys(list('wwwwwwwwww'), 0.3)                     # the link was slow for a moment: ten repeats at once
    assert d.v == 0.15 and d.key_t == 0.3
    d.keys(['w', 'a'], 0.4)                             # the finger moves to a
    assert d.v == 0.15 and d.steer == 20.0
    d.keys(list('aaaaa'), 0.5)
    assert d.v == 0.15


def test_old_keys_kept_by_a_frozen_link_do_not_start_a_move():
    # w was held, the Wi-Fi froze, the auto-stop came. When the link is back all the kept keys arrive at once.
    # Before, that gave one more move of 0.6 s after the key was long let go.
    d = tele.Drive()
    d.keys(['w'], 0.0)
    d.tick(0.7)
    assert d.v == 0.0 and d.auto
    d.keys(list('w' * 60), 5.0)
    assert d.v == 0.0 and d.note() == 'PASTE IGNORED'
    d.keys(list('ss'), 5.1)                             # two keys while standing are a person: taps count
    assert d.v == -0.15
    d.keys([' '], 5.2)
    d.keys(list('   '), 5.3)                            # a stop is a stop, however many
    assert d.v == 0.0


def test_status_line_says_when_tab_3_runs():
    d = tele.Drive()
    assert 'TAB 3' not in tele.status(d, 1) and 'TAB 3 RUNS: stop it' in tele.status(d, 1, True)
    line = tele.status(d, 1, True).replace('\r', '').replace('\x1b[K', '')
    assert len(line) <= 99, line                        # fits the wide window the run sheet asks for

    class Graph:
        def __init__(self, names):
            self.names = names

        def get_node_names(self):
            return self.names
    assert tele.mission_runs(Graph(['slam_toolbox', 'vn_arbiter'])) is True
    assert tele.mission_runs(Graph(['slam_toolbox', 'vn_teleop'])) is False
    assert tele.mission_runs(None) is False             # the node list cannot be read: no warning, no crash


def test_the_two_copies_are_the_same_file():
    top = os.path.abspath(os.path.join(HERE, '..', '..', 'vn_teleop.py'))
    if not os.path.isfile(top):
        pytest.skip('no vn_teleop.py next to the package here')
    assert open(top).read() == open(TELEOP).read()


def test_the_helper_copies_in_the_package_are_the_same_files():
    """One download holds everything: the package copies must equal the files next to the package."""
    pkg = os.path.abspath(os.path.join(HERE, '..'))
    top = os.path.abspath(os.path.join(pkg, '..'))
    if not os.path.isdir(os.path.join(top, 'scripts')):
        pytest.skip('no scripts folder next to the package here')
    names = sorted(n for n in os.listdir(os.path.join(top, 'scripts')) if n.endswith('.sh'))
    assert len(names) == 12                              # v3: + vn_low_start, vn_teach_goal, vn_copy_logs, vn_add_settings
    assert sorted(n for n in os.listdir(os.path.join(pkg, 'scripts')) if n.endswith('.sh')) == names
    for n in names:
        assert open(os.path.join(top, 'scripts', n)).read() == open(os.path.join(pkg, 'scripts', n)).read(), n
    assert open(os.path.join(top, 'vn_check.py')).read() == open(os.path.join(pkg, 'tools', 'vn_check.py')).read()


def test_the_helpers_never_send_a_drive_command():
    """vn_check.py and the helper scripts only read. No publisher, no drive topic, no goal."""
    pkg = os.path.abspath(os.path.join(HERE, '..'))
    check = open(os.path.join(pkg, 'tools', 'vn_check.py')).read()
    for word in ('create_publisher', 'cmd_vel', 'Twist'):
        assert word not in check
    for n in os.listdir(os.path.join(pkg, 'scripts')):
        text = open(os.path.join(pkg, 'scripts', n)).read()
        for word in ('cmd_vel', 'topic pub', '/vn/go', 'goal_pose', 'drive:=true'):
            assert word not in text, (n, word)


# the real script in a made-up terminal

class Term:
    def __init__(self, tmp_path, *args):
        self.log_path = str(tmp_path / 'cmds.txt')
        self.master, slave = pty.openpty()

        def own_terminal():
            os.setsid()
            fcntl.ioctl(0, termios.TIOCSCTTY, 0)        # so Ctrl+C and a closed terminal reach it like on the robot
        self.proc = subprocess.Popen([sys.executable, RUNNER, TELEOP, self.log_path, *args], stdin=slave,
                                     stdout=slave, stderr=subprocess.PIPE, preexec_fn=own_terminal)
        os.close(slave)
        self.screen = bytearray()
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        self.wait(lambda: b'\r speed' in self.screen, 10.0, 'no status line')

    def _read(self):
        while True:
            try:
                data = os.read(self.master, 4096)
            except OSError:
                return
            if not data:
                return
            self.screen.extend(data)

    def wait(self, cond, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if cond():
                return
            time.sleep(0.01)
        raise AssertionError('%s\n%s\n%s' % (what, open(self.log_path).read() if os.path.exists(self.log_path) else '',
                                             bytes(self.screen)[-300:]))

    def keys(self, data):
        os.write(self.master, data)
        return time.monotonic()

    def log(self):
        """[(t, word, v, wz)] of everything the script did on ROS so far."""
        rows = []
        for line in open(self.log_path).read().splitlines():
            p = line.split()
            rows.append((float(p[0]), p[1], float(p[2]) if len(p) > 2 else None, float(p[3]) if len(p) > 3 else None))
        return rows

    def cmds(self):
        return [(t, v, wz) for t, word, v, wz in self.log() if word == 'cmd']

    def moving(self):
        c = self.cmds()
        return bool(c) and c[-1][1] != 0.0

    def wait_exit(self, seconds=5.0):
        try:
            self.proc.wait(seconds)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            raise AssertionError('the keyboard drive did not quit\n%s' % open(self.log_path).read())
        return self.proc.stderr.read().decode()

    def close(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self.proc.stderr.close()
        try:
            os.close(self.master)
        except OSError:
            pass


@pytest.fixture
def term(tmp_path):
    made = []

    def make(*args):
        made.append(Term(tmp_path, *args))
        return made[-1]
    yield make
    for t in made:
        t.close()


def stopped_cleanly(t, after):
    """The last commands are zeros, sent after time `after`, before ROS was shut down, and none failed."""
    rows = t.log()
    words = [r[1] for r in rows]
    assert 'publish_after_shutdown' not in words, rows
    assert words[-2:] == ['shutdown', 'exit'], rows
    zeros = [r for r in rows if r[1] == 'cmd' and r[2] == 0.0 and r[0] >= after - 0.001]
    assert len(zeros) >= 5 and rows[-3][1] == 'cmd' and rows[-3][2] == 0.0, rows


def test_script_tap_moves_then_stops_by_itself_then_goes_quiet(term):
    t = term()
    time.sleep(0.5)
    assert t.cmds() == []                                # nothing is sent before the first key
    pressed = t.keys(b'w')
    t.wait(t.moving, 2.0, 'w did not start a move')
    t.wait(lambda: not t.moving(), 2.0, 'no auto-stop')
    c = t.cmds()
    first_zero = min(tm for tm, v, _ in c if v == 0.0)
    assert 0.45 <= first_zero - pressed <= 0.6 + 0.3     # the auto-stop comes 0.6 s after the last key
    assert all(v == 0.15 for tm, v, _ in c if tm < first_zero)
    time.sleep(1.6)
    c2 = t.cmds()
    assert c2[-1][1] == 0.0 and c2[-1][0] - first_zero <= 1.0 + 0.3      # about 1 s of zeros
    time.sleep(0.5)
    assert len(t.cmds()) == len(c2)                      # then quiet: an idle keyboard drive sends nothing
    t.keys(b'q')
    t.wait_exit()
    stopped_cleanly(t, pressed)


def test_script_held_key_drives_without_a_gap_and_steers(term):
    t = term()
    t.keys(b'w')
    time.sleep(0.40)                                     # a Mac's wait before a held key repeats
    for _ in range(8):
        t.keys(b'w')
        time.sleep(0.09)
    t.keys(b'a')                                         # the finger moves to a: it must keep rolling, now steering left
    time.sleep(0.40)
    for _ in range(6):
        last = t.keys(b'a')
        time.sleep(0.09)
    assert t.moving()
    c = t.cmds()
    assert all(v == 0.15 for _, v, _ in c), c            # not one stop in between
    assert c[-1][2] == pytest.approx(tele.wz_for(0.15, 20.0)) and c[0][2] == tele.TINY
    gaps = [b[0] - a[0] for a, b in zip(c, c[1:])]
    assert max(gaps) < 0.25                              # commands keep coming at about 10 Hz
    t.wait(lambda: not t.moving(), 2.0, 'no stop after the keys ended')
    first_zero = min(tm for tm, v, _ in t.cmds() if v == 0.0)
    assert first_zero - last <= 0.6 + 0.3                # let go (or the link died): stopped within about 0.6 s
    t.keys(b'q')
    t.wait_exit()


def test_script_caps_lock_stop_and_quit(term):
    t = term()
    t.keys(b'W')
    t.wait(t.moving, 2.0, 'W did not start a move')
    pressed = t.keys(b'X')
    t.wait(lambda: not t.moving(), 0.4, 'X did not stop at once')
    t.keys(b'w')
    t.wait(t.moving, 2.0, 'w did not start a move')
    t.keys(b' ')
    t.wait(lambda: not t.moving(), 0.4, 'SPACE did not stop at once')
    t.keys(b'Q')
    t.wait_exit()
    stopped_cleanly(t, pressed)


def test_script_ctrl_s_cannot_freeze_it(term):
    t = term()
    t.keys(b'\x13')                                      # Ctrl+S: on a plain terminal this stops all output
    pressed = t.keys(b'w')
    t.wait(t.moving, 2.0, 'w did not start a move')
    t.wait(lambda: not t.moving(), 2.0, 'frozen: the auto-stop never went out')
    t.keys(b'q')
    t.wait_exit()
    stopped_cleanly(t, pressed)


def test_script_ctrl_c_key_sends_the_stop_before_ros_shuts_down(term):
    t = term()
    t.keys(b'w')
    t.wait(t.moving, 2.0, 'w did not start a move')
    pressed = t.keys(b'\x03')                            # the Ctrl+C key itself, through the terminal
    assert 'Traceback' not in t.wait_exit()
    stopped_cleanly(t, pressed)
    assert b'stopped' in t.screen


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT, signal.SIGTSTP])
def test_script_signal_while_driving_stops_the_robot(term, sig):
    t = term()
    for _ in range(3):
        t.keys(b'w')
        time.sleep(0.05)
    t.wait(t.moving, 2.0, 'w did not start a move')
    sent = time.monotonic()
    os.kill(t.proc.pid, sig)
    assert 'Traceback' not in t.wait_exit()
    stopped_cleanly(t, sent)
    first_zero = min(tm for tm, v, _ in t.cmds() if v == 0.0)
    assert first_zero - sent < 0.45                      # sooner than the 0.6 s auto-stop: the signal did it


def test_script_closed_terminal_stops_the_robot(term):
    t = term()
    t.keys(b'w')
    t.wait(t.moving, 2.0, 'w did not start a move')
    closed = time.monotonic()
    os.close(t.master)                                   # the tab is closed or ssh dies: the terminal hangs up
    t.wait_exit()
    stopped_cleanly(t, closed)


def test_script_paste_into_the_open_keyboard_drive_sends_no_move(term):
    t = term()
    for text in PASTED[:4]:
        t.keys(text.encode())
        time.sleep(0.25)
    assert all(v == 0.0 for _, v, _ in t.cmds()), t.cmds()
    assert b'PASTE IGNORED' in t.screen
    pressed = t.keys(b'w')                               # the keys still work after it
    t.wait(t.moving, 2.0, 'w did not start a move after a paste')
    t.keys(b'q')
    t.wait_exit()
    stopped_cleanly(t, pressed)


def test_script_two_signals_in_a_row_still_send_the_stop(term):
    t = term()
    t.keys(b'w')
    t.wait(t.moving, 2.0, 'w did not start a move')
    sent = time.monotonic()
    os.kill(t.proc.pid, signal.SIGHUP)
    os.kill(t.proc.pid, signal.SIGTERM)
    time.sleep(0.03)
    os.kill(t.proc.pid, signal.SIGINT)
    t.wait_exit()
    stopped_cleanly(t, sent)


def test_script_without_a_terminal_quits_and_sends_zero(tmp_path):
    log = str(tmp_path / 'cmds.txt')
    p = subprocess.run([sys.executable, RUNNER, TELEOP, log], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, timeout=10)
    assert p.returncode == 0
    words = [ln.split()[1] for ln in open(log).read().splitlines()]
    assert words[-2:] == ['shutdown', 'exit'] and words.count('cmd') == 5
