"""v3.2 test tools, all offline.

vn_cut.sh (REQ-04) runs for real against a fake ros2 and a fake pgrep on PATH and a made-up /sys. The fake
pgrep answers from a small table, and the process ids in that table are real stand-in processes (sleep), so
the test sees which one really got the signal. vn_syslog.sh runs against made-up /proc files.
sys_summary.py and loop_time.py (REQ-03) and run_summary.py with a low sensor log (LOW-03) read small
made-up logs, and once the logs of our real nodes on fake ROS.
"""
import csv
import os
import re
import shutil
import signal
import subprocess
import sys
import time
import zipfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
SCRIPTS = os.path.join(PKG, 'scripts')
NEW_SCRIPTS = os.path.join(PKG, 'scripts_v32')       # vn_cut.sh and vn_syslog.sh: scripts stays the 12 of v3.1
TOOLS = os.path.join(PKG, 'tools')
sys.path.insert(0, HERE)
sys.path.insert(0, PKG)
sys.path.insert(0, TOOLS)

import cut_delay  # noqa: E402
import loop_time  # noqa: E402
import run_logs  # noqa: E402
import run_summary  # noqa: E402
import sys_summary  # noqa: E402

CUT = os.path.join(NEW_SCRIPTS, 'vn_cut.sh')
SYSLOG = os.path.join(NEW_SCRIPTS, 'vn_syslog.sh')
NEW_FILES = [CUT, SYSLOG, os.path.join(SCRIPTS, 'vn_copy_logs.sh'), os.path.join(TOOLS, 'sys_summary.py'),
             os.path.join(TOOLS, 'loop_time.py'), os.path.join(TOOLS, 'cut_delay.py'),
             os.path.join(TOOLS, 'run_summary.py'), os.path.join(TOOLS, 'run_logs.py'), __file__]

# prints the lines of the table $FAKE/procs ("pid command line") whose command line fits the last word
FAKE_PGREP = r'''#!/usr/bin/env bash
printf '%s\n' "$*" >>"$FAKE/pgrep_calls.txt"
pat="${*: -1}"
rc=1
while read -r pid rest; do
  if printf '%s' "$rest" | grep -q -E -- "$pat"; then echo "$pid $rest"; rc=0; fi
done <"$FAKE/procs"
exit $rc
'''

# answers "ros2 topic info -v TOPIC" with the file info_<topic> (/ turned into _)
FAKE_ROS2 = r'''#!/usr/bin/env bash
printf '%s\n' "$*" >>"$FAKE/ros_calls.txt"
if [ "$1 $2" = "topic info" ]; then
  t=""; for a in "$@"; do case "$a" in /*) t="$a" ;; esac; done
  f="$FAKE/info$(printf '%s' "$t" | tr '/' '_')"
  [ -f "$f" ] && cat "$f"
fi
exit 0
'''

INFO = '''Type: sensor_msgs/msg/LaserScan

Publisher count: 1

Node name: %s
Node namespace: /
Topic type: sensor_msgs/msg/LaserScan
Endpoint type: PUBLISHER
GID: 01.0f.aa.bb.cc.dd.00.00.01.00.00.00.00.00.11.03.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE

Subscription count: 1

Node name: vn_lidar_watch
Node namespace: /
Topic type: sensor_msgs/msg/LaserScan
Endpoint type: SUBSCRIPTION
GID: 01.0f.aa.bb.cc.dd.00.00.02.00.00.00.00.00.12.04.00.00.00.00.00.00.00.00
'''

# command lines as ros2 launch and ros2 run make them (the driver names are made up: the real ones are not known)
LIDAR = '/home/ubuntu/ros2_ws/install/ldlidar/lib/ldlidar/ldlidar_node --ros-args -r __node:=LD19 ' \
        '--params-file /tmp/launch_params_ab12'
CAMERA = '/home/ubuntu/ros2_ws/install/ascamera/lib/ascamera/ascamera_node --ros-args -r __node:=camera_publisher ' \
         '-r __ns:=/ascamera'
OURS = '/usr/bin/python3 /home/ubuntu/ros2_ws/install/vectornav_m4/lib/vectornav_m4/%s --ros-args -r __node:=%s'
ROBOT = {
    'arbiter': OURS % ('vn_arbiter', 'vn_arbiter'),
    'planner': OURS % ('vn_planner', 'vn_planner'),
    'follower': OURS % ('vn_follower', 'vn_follower'),
    'watch': OURS % ('vn_lidar_watch', 'vn_lidar_watch'),
    'motor': '/usr/bin/python3 /home/ubuntu/ros2_ws/install/ros_robot_controller/lib/ros_robot_controller/'
             'ros_robot_controller --ros-args',
    'odom': '/home/ubuntu/ros2_ws/install/controller/lib/controller/odom_publisher --ros-args',
    'board': '/usr/bin/python3 /home/ubuntu/software/rrc_bridge.py',
    'launch': '/usr/bin/python3 /opt/ros/humble/bin/ros2 launch peripherals lidar.launch.py',
    'low_run': '/usr/bin/python3 /opt/ros/humble/bin/ros2 run vectornav_m4 vn_low_sensors --ros-args',
    'low': '/usr/bin/python3 /home/ubuntu/ros2_ws/install/vectornav_m4/lib/vectornav_m4/vn_low_sensors --ros-args',
}


def _plain_sigint():
    signal.signal(signal.SIGINT, signal.SIG_DFL)        # a test runner in the background may ignore Ctrl+C


class Robot:
    """A made-up robot for vn_cut.sh: stand-in processes, the fake commands, a made-up /sys."""

    def __init__(self, tmp_path):
        self.root = tmp_path
        self.home, self.bin, self.fake = tmp_path / 'home', tmp_path / 'bin', tmp_path / 'fake'
        self.logs, self.sys = self.home / 'm4_logs', tmp_path / 'sys'
        for d in (self.home, self.bin, self.fake):
            d.mkdir()
        for name, text in (('pgrep', FAKE_PGREP), ('ros2', FAKE_ROS2)):
            (self.bin / name).write_text(text)
            (self.bin / name).chmod(0o755)
        (self.fake / 'procs').write_text('')
        self.procs = {}
        env = {k: v for k, v in os.environ.items() if not k.startswith('VN_')}
        self.env = dict(env, HOME=str(self.home), PATH='%s:%s' % (self.bin, os.environ['PATH']),
                        FAKE=str(self.fake), VN_LOGS=str(self.logs), VN_PARAMS=str(tmp_path / 'no_params.yaml'),
                        VN_SYS=str(self.sys), VN_CUT_CHECK_S='0.1', VN_CUT_WAIT_S='3')

    def start(self, name, line, argv=('sleep', '600')):
        p = subprocess.Popen(list(argv), preexec_fn=_plain_sigint, stdout=subprocess.PIPE, text=True)
        self.procs[name] = p
        self.list(p.pid, line)
        return p

    def list(self, pid, line):
        with open(str(self.fake / 'procs'), 'a') as f:
            f.write('%d %s\n' % (pid, line))

    def whole_robot(self):
        for name, line in ROBOT.items():
            self.start(name, line)
        self.start('lidar', LIDAR)
        self.start('camera', CAMERA)
        (self.fake / 'info_scan_raw').write_text(INFO % 'LD19')
        (self.fake / 'info_ascamera_camera_publisher_depth0_image_raw').write_text(INFO % 'camera_publisher')
        return self

    def run(self, *args, stdin='\n', **env):
        e = dict(self.env, **{k: str(v) for k, v in env.items()})
        p = subprocess.run(['bash', CUT] + list(args), env=e, input=stdin, capture_output=True, text=True,
                           timeout=60, cwd=str(self.root))
        return p.returncode, p.stdout + p.stderr

    def popen(self, *args, **env):
        """The script as a running program: the test reads what it says and presses Enter when it wants."""
        e = dict(self.env, **{k: str(v) for k, v in env.items()})
        return subprocess.Popen(['bash', CUT] + list(args), env=e, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, cwd=str(self.root))

    def alive(self, name):
        return self.procs[name].poll() is None

    def gone(self):
        return sorted(n for n in self.procs if not self.alive(n))

    def cuts(self):
        f = self.logs / 'cuts.csv'
        if not f.exists():
            return []
        with open(str(f), newline='') as fh:
            return list(csv.DictReader(fh))

    def calls(self, what='ros'):
        f = self.fake / (what + '_calls.txt')
        return f.read_text().splitlines() if f.exists() else []

    def close(self):
        for p in self.procs.values():
            if p.poll() is None:
                p.kill()
            p.wait()
            p.stdout.close()


@pytest.fixture
def robot(tmp_path):
    r = Robot(tmp_path)
    yield r
    r.close()


# every new script: bash -n and shellcheck, and the rules for all new files

@pytest.mark.parametrize('path', [CUT, SYSLOG, os.path.join(SCRIPTS, 'vn_copy_logs.sh')], ids=os.path.basename)
def test_script_syntax_and_shellcheck(path):
    assert subprocess.run(['bash', '-n', path], capture_output=True).returncode == 0
    sc = shutil.which('shellcheck') or os.path.join(os.path.dirname(sys.executable), 'shellcheck')
    if not os.path.isfile(sc):
        pytest.skip('no shellcheck here')
    p = subprocess.run([sc, '-S', 'warning', path], capture_output=True, text=True)
    assert p.returncode == 0, p.stdout


def test_no_long_dashes_in_the_new_files():
    for path in NEW_FILES:
        text = open(path, encoding='utf-8').read()
        assert chr(0x2014) not in text and chr(0x2013) not in text, path


def test_cut_script_can_only_signal_one_process_id():
    """Read the script itself: no killall, no pkill, no kill -9, no process group, and no drive topic.
    The only two kill lines are the 'is it alive' question and the one signal to the one process id."""
    code = [ln.split('#')[0] if ln.lstrip().startswith('#') else ln for ln in open(CUT).read().splitlines()]
    code = '\n'.join(code)
    for word in ('killall', 'pkill', 'kill -9', 'kill -KILL', 'kill -- -', 'setsid', 'cmd_vel', 'topic pub',
                 '/vn/go', 'drive:=true'):
        assert word not in code, word
    assert re.findall(r'\bkill [^\n;|&]*', code) == ['kill -0 "$1" 2>/dev/null ', 'kill -s "$SIG" "$PID" 2>/dev/null']
    assert "PROTECT='arbiter|controller|rrc|planner|follower|ros2 launch|[.]launch[.](py|xml|yaml)'" in code
    # the process id is checked before the signal: digits only, never 0, 1, this script or its parent
    assert '[[ "$PID" =~ ^[0-9]+$ ]] || [ "$PID" -le 1 ] || [ "$PID" = "$$" ] || [ "$PID" = "$PPID" ]' in code


# vn_cut.sh lidar, camera, low

def test_cut_lidar_finds_the_sender_and_stops_only_it(robot):
    robot.whole_robot()
    t_before = time.time()
    rc, out = robot.run('lidar')
    t_after = time.time()
    assert rc == 0, out
    assert robot.gone() == ['lidar']                              # every other process still runs
    assert robot.calls() == ['topic info -v /scan_raw']
    pid = robot.procs['lidar'].pid
    assert 'pattern (__node:=|/)LD19( |$)   (node LD19 sends /scan_raw)' in out
    assert 'found   process %d: %s' % (pid, LIDAR) in out
    assert 'Press Enter to cut NOW' in out
    assert 'OK      the arbiter and the motor controller driver still run.' in out
    assert 'To get it back: stop TAB 3 (Ctrl+C), then start the drivers tab again' in out
    # the log line: the moment in both clocks, what was stopped and how
    rows = robot.cuts()
    assert len(rows) == 1
    r = rows[0]
    assert list(r) == ['wall', 't', 'source', 'how', 'target', 'gone_s', 'result', 'what']
    assert (r['source'], r['how'], r['target'], r['result'], r['what']) == ('lidar', 'INT', 'pid %d' % pid, 'stopped', LIDAR)
    t = float(r['t'])
    assert t_before - 0.002 <= t <= t_after and re.match(r'^\d{10}\.\d{3}$', r['t'])      # run log clock, ms
    ms = int(r['t'].split('.')[1])
    assert r['wall'] == time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(int(t))) + '.%03d' % ms
    assert 0.0 <= float(r['gone_s']) < 3.0
    assert 'CUT     lidar at %s, t = %s (INT to process %d)' % (r['wall'], r['t'], pid) in out
    assert 'after t = %s where why is not follow' % r['t'] in out
    assert 'cut lidar: INT, pid %d, stopped' % pid in (robot.logs / 'vn_drill_log.txt').read_text()


def test_cut_dry_shows_the_program_and_stops_nothing(robot):
    robot.whole_robot()
    for what, name in (('lidar', 'lidar'), ('camera', 'camera'), ('low', 'low')):
        rc, out = robot.run(what, '--dry', stdin='')
        assert rc == 0, out
        assert 'DRY RUN. Would send INT to process %d and to nothing else.' % robot.procs[name].pid in out
        assert 'Nothing was stopped, nothing was logged.' in out and 'CUT ' not in out
    assert robot.gone() == [] and robot.cuts() == [] and not robot.logs.exists()


def test_cut_now_needs_no_enter_and_no_enter_means_no_cut(robot):
    robot.whole_robot()
    rc, out = robot.run('lidar', stdin='')                        # the input is closed: nobody pressed Enter
    assert rc == 1 and 'NOT CUT. No Enter came.' in out
    assert robot.gone() == [] and robot.cuts() == []
    rc, out = robot.run('lidar', '--now', stdin='')
    assert rc == 0 and 'Press Enter' not in out, out
    assert robot.gone() == ['lidar'] and len(robot.cuts()) == 1


def test_cut_refuses_when_no_program_fits(robot):
    for name in ('arbiter', 'motor', 'camera'):
        robot.start(name, ROBOT.get(name, CAMERA))
    (robot.fake / 'info_scan_raw').write_text(INFO % 'LD19')       # the node is seen, its program is not
    robot.start('laser', '/opt/drivers/laser_scan_driver --port /dev/ttyUSB0')
    rc, out = robot.run('lidar', '--now')
    assert rc == 1 and 'NOT CUT. No running program fits this pattern. Nothing was stopped.' in out, out
    # it says how to give a pattern, and shows what looks like a LiDAR driver (never a protected program)
    assert "VN_CUT_LIDAR='part of the program name' bash ~/vn_scripts/vn_cut.sh lidar --dry" in out
    assert '%d /opt/drivers/laser_scan_driver' % robot.procs['laser'].pid in out
    assert 'vn_arbiter' not in out
    assert robot.gone() == [] and robot.cuts() == []
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='laser_scan_driver')       # the pattern from the hint
    assert rc == 0 and robot.gone() == ['laser'], out


def test_cut_refuses_when_nobody_sends_the_topic(robot):
    robot.start('lidar', LIDAR)                                   # no info file: ros2 knows no sender
    rc, out = robot.run('lidar', '--now')
    assert rc == 1 and 'NOT CUT. Nobody sends /scan_raw.' in out, out
    assert robot.gone() == [] and robot.cuts() == []
    (robot.fake / 'info_scan_raw').write_text(INFO % '_NODE_NAME_UNKNOWN_')
    rc, out = robot.run('lidar', '--now')
    assert rc == 1 and 'has no name I can use (_NODE_NAME_UNKNOWN_)' in out and robot.gone() == []


def test_cut_refuses_when_more_than_one_program_fits(robot):
    robot.whole_robot()
    robot.start('lidar2', LIDAR.replace('ab12', 'cd34'))            # an old driver that was never stopped
    rc, out = robot.run('lidar', '--now')
    assert rc == 1 and 'NOT CUT. 2 programs fit this pattern, it must be exactly one.' in out, out
    assert '%d ' % robot.procs['lidar'].pid in out and '%d ' % robot.procs['lidar2'].pid in out
    assert robot.gone() == [] and robot.cuts() == []
    rc, out = robot.run('camera', '--now', VN_CUT_CAMERA='install')                # far too wide
    assert rc == 1 and 'NOT CUT' in out and robot.gone() == []


def test_cut_does_not_count_itself(robot):
    """A pattern like lidar is also in the command line of this script (vn_cut.sh lidar): it is left out."""
    for name in ('arbiter', 'motor'):
        robot.start(name, ROBOT[name])
    robot.start('lidar', LIDAR)
    robot.start('me', 'bash /home/ubuntu/vn_scripts/vn_cut.sh lidar --now')
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='lidar')
    assert rc == 0 and robot.gone() == ['lidar'], out
    assert 'found   process %d: %s' % (robot.procs['lidar'].pid, LIDAR) in out


@pytest.mark.parametrize('pattern,said', [
    ('vn_arbiter', 'This pattern names a protected program'),
    ('ros_robot_controller', 'This pattern names a protected program'),
    ('RRC', 'This pattern names a protected program'),
    ('lidar.launch.py', 'This pattern names a protected program'),
    ('vn_arb', 'The pattern fits a protected program'),             # the arbiter, by half its name
    ('ros_robot', 'The pattern fits a protected program'),          # the motor controller driver
    ('odom_pub', 'The pattern fits a protected program'),           # a program of the controller package
    ('bridge', 'The pattern fits a protected program'),             # rrc in its file name
    ('vn_plan', 'The pattern fits a protected program'),
    ('vn_foll', 'The pattern fits a protected program'),
    ('peripherals', 'The pattern fits a protected program'),        # a whole launch
    ('python3', 'The pattern fits a protected program'),            # many programs, protected ones among them
    ('ld|vn_arb', 'The pattern fits a protected program'),          # the driver and the arbiter together
])
@pytest.mark.parametrize('what', ['lidar', 'camera', 'low'])
def test_cut_refuses_every_protected_program(robot, what, pattern, said):
    robot.whole_robot()
    rc, out = robot.run(what, '--now', **{'VN_CUT_' + what.upper(): pattern})
    assert rc == 1 and 'NOT CUT. ' + said in out, out
    assert 'never stops' in out and 'the arbiter, the motor controller driver' in out
    assert robot.gone() == [] and robot.cuts() == []
    rc, out = robot.run(what, '--dry', **{'VN_CUT_' + what.upper(): pattern})      # the dry run refuses the same way
    assert rc == 1 and 'NOT CUT. ' + said in out and 'DRY RUN' not in out


def test_cut_refuses_a_sender_with_a_protected_name_and_our_own_nodes(robot):
    robot.whole_robot()
    (robot.fake / 'info_scan_raw').write_text(INFO % 'odom_controller')
    rc, out = robot.run('lidar', '--now')
    assert rc == 1 and 'NOT CUT. This pattern names a protected program.' in out, out
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='vn_lidar_w')             # our LiDAR watch is not the driver
    assert rc == 1 and 'NOT CUT. The pattern fits one of our own nodes, not a driver.' in out, out
    rc, out = robot.run('low', '--now', VN_CUT_LOW='ldlidar')                    # low may only stop the low node
    assert rc == 1 and 'NOT CUT. The pattern fits a program that is not vn_low_sensors.' in out, out
    assert robot.gone() == [] and robot.cuts() == []


def test_cut_camera_takes_the_topic_from_the_settings_or_a_pattern_from_outside(robot):
    robot.whole_robot()
    params = robot.root / 'm4_params.yaml'
    params.write_text('/**:\n  ros__parameters:\n    scan_topic: /scan_raw\n    depth_topic: /cam/depth   # ours\n')
    (robot.fake / 'info_cam_depth').write_text(INFO % 'camera_publisher')
    rc, out = robot.run('camera', '--dry', VN_PARAMS=params)
    assert rc == 0 and robot.calls() == ['topic info -v /cam/depth'], out
    assert '(node camera_publisher sends /cam/depth)' in out
    rc, out = robot.run('camera', VN_CUT_CAMERA='ascamera_node')
    assert rc == 0 and robot.gone() == ['camera'], out
    assert robot.calls() == ['topic info -v /cam/depth']             # with a pattern from outside ros2 is not asked
    assert 'pattern ascamera_node   (from VN_CUT_CAMERA)' in out
    assert [r['source'] for r in robot.cuts()] == ['camera'] and robot.cuts()[0]['what'] == CAMERA


def test_cut_low_stops_our_low_node_and_not_its_ros2_run(robot):
    robot.whole_robot()
    rc, out = robot.run('low')
    assert rc == 0, out
    assert robot.gone() == ['low'] and robot.calls() == []           # found by its file name, ros2 is not asked
    assert 'pattern lib/vectornav_m4/vn_low_sensors   (our node, by its file name)' in out
    assert 'To get it back: in the low sensor tab:  bash ~/vn_scripts/vn_low_start.sh' in out
    r = robot.cuts()[0]
    assert (r['source'], r['target'], r['what']) == ('low', 'pid %d' % robot.procs['low'].pid, ROBOT['low'])


def test_cut_low_refuses_two_low_nodes_and_none(robot):
    robot.start('arbiter', ROBOT['arbiter'])
    rc, out = robot.run('low', '--now')
    assert rc == 1 and 'NOT CUT. No running program fits' in out and 'Is the low sensor tab running' in out
    robot.start('low', ROBOT['low'])
    robot.start('low2', ROBOT['low'])
    rc, out = robot.run('low', '--now')
    assert rc == 1 and 'NOT CUT. 2 programs fit' in out and 'Two low sensor nodes?' in out
    assert robot.gone() == [] and robot.cuts() == []


def test_cut_says_so_when_the_program_does_not_end(robot):
    robot.whole_robot()
    deaf = ('import signal, sys, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\n'
            'print("ready", flush=True)\ntime.sleep(600)\n')
    p = robot.start('deaf', '/opt/drivers/deaf_lidar_node', argv=(sys.executable, '-c', deaf))
    assert p.stdout.readline().strip() == 'ready'
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='deaf_lidar', VN_CUT_WAIT_S='0.3')
    assert rc == 1 and 'LOOK    process %d still runs 0.3 s after INT' % p.pid in out, out
    assert 'This cut does not count.' in out and 'VN_CUT_SIGNAL=TERM bash ~/vn_scripts/vn_cut.sh lidar' in out
    assert robot.gone() == []
    assert [(r['how'], r['result'], r['gone_s']) for r in robot.cuts()] == [('INT', 'still running', '')]
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='deaf_lidar', VN_CUT_SIGNAL='term')
    assert rc == 0 and robot.gone() == ['deaf'], out
    assert [(r['how'], r['result']) for r in robot.cuts()] == [('INT', 'still running'), ('TERM', 'stopped')]


def test_cut_warns_loudly_when_the_motor_driver_ends_with_the_source(robot):
    """A drivers launch that takes everything down when one driver ends: the wheels would keep their last command."""
    robot.start('arbiter', ROBOT['arbiter'])
    both = ('import signal, subprocess\nsignal.signal(signal.SIGINT, signal.SIG_DFL)\n'
            'p = subprocess.Popen(["sleep", "600"])\nprint(p.pid, flush=True)\np.wait()\n')
    motor = robot.start('motor', ROBOT['motor'], argv=(sys.executable, '-c', both))       # ends when its child ends
    lidar_pid = int(motor.stdout.readline())
    robot.list(lidar_pid, LIDAR)
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='ldlidar_node', VN_CUT_CHECK_S='1.0')
    assert rc == 1, out
    assert 'CUT     lidar at ' in out and len(robot.cuts()) == 1
    assert 'DANGER  the arbiter or the motor controller driver ended too (process %d).' % motor.pid in out
    assert 'LIFT THE ROBOT or switch it off NOW' in out and 'still run.' not in out
    assert 'DANGER' in (robot.logs / 'vn_drill_log.txt').read_text()
    assert robot.alive('arbiter')


@pytest.mark.parametrize('args,env,said', [
    ([], {}, 'Give ONE source'),
    (['lidar', 'camera'], {}, 'Give ONE source'),
    (['lidar', '--force'], {}, 'Give ONE source'),
    (['wheels'], {}, 'Give ONE source'),
    (['lidar'], {'VN_CUT_SIGNAL': 'STOP'}, 'VN_CUT_SIGNAL must be INT, TERM or KILL'),
    (['lidar'], {'VN_CUT_SIGNAL': '9'}, 'VN_CUT_SIGNAL must be INT, TERM or KILL'),
])
def test_cut_refuses_wrong_words(robot, args, env, said):
    robot.whole_robot()
    rc, out = robot.run(*args, **env)
    assert rc == 1 and 'NOT CUT. ' + said in out, out
    assert robot.gone() == [] and robot.cuts() == []


def test_cut_without_ros2_says_where_to_run_it(robot):
    robot.whole_robot()
    (robot.bin / 'ros2').unlink()
    rc, out = robot.run('lidar', '--now', PATH='%s:/usr/bin:/bin' % robot.bin)
    assert rc == 1 and 'NOT CUT. ros2 was not found. Run this in a ROBOT TAB' in out and robot.gone() == []


# vn_cut.sh: the two programs that must keep running are looked for one by one

def test_cut_shows_the_arbiter_and_the_motor_driver_with_their_command_lines(robot):
    """The dry run of every session: are the arbiter and the motor controller driver in the list?"""
    robot.whole_robot()
    for args in (('lidar', '--dry'), ('lidar',)):
        rc, out = robot.run(*args)
        assert rc == 0, out
        shown = out.split('Press Enter')[0] if len(args) == 1 else out      # before the Enter question
        assert 'watch   arbiter: process %d %s' % (robot.procs['arbiter'].pid, ROBOT['arbiter']) in shown
        for name in ('motor', 'odom', 'board'):
            assert 'watch   motor controller driver: process %d %s' % (robot.procs[name].pid, ROBOT[name]) in shown
        watched = [ln for ln in out.splitlines() if ln.startswith('watch   ')]
        assert len(watched) == 4                                 # not the planner, the follower or the launch
        assert 'LOOK' not in out
    assert 'OK      the arbiter and the motor controller driver still run.' in out


@pytest.mark.parametrize('there,ok,not_seen', [
    (['arbiter'], 'OK      the arbiter still runs.', ['motor controller driver']),
    (['motor'], 'OK      the motor controller driver still runs.', ['arbiter']),
    (['odom', 'board'], 'OK      the motor controller driver still runs.', ['arbiter']),
    (['planner', 'follower', 'launch'], None, ['arbiter', 'motor controller driver']),
    ([], None, ['arbiter', 'motor controller driver']),
])
def test_cut_gives_no_ok_for_a_program_it_did_not_see(robot, there, ok, not_seen):
    """The motor controller has no time out, so the OK after a cut is the one safety answer the person gets.
    It must not be printed for a program that was never in the list."""
    for name in there:
        robot.start(name, ROBOT[name])
    robot.start('lidar', LIDAR)
    rc, dry = robot.run('lidar', '--dry', VN_CUT_LIDAR='ldlidar_node')
    rc2, out = robot.run('lidar', '--now', VN_CUT_LIDAR='ldlidar_node')
    assert rc == 0 and rc2 == 0, dry + out
    assert robot.gone() == ['lidar'] and len(robot.cuts()) == 1
    for text in (dry, out):
        if 'arbiter' in not_seen:
            assert 'LOOK    no arbiter in the process list (lib/vectornav_m4/vn_arbiter). I cannot watch it.' in text
        if 'motor controller driver' in not_seen:
            assert 'LOOK    no motor controller driver found (pattern controller|rrc). I cannot watch it.' in text
            assert "VN_CUT_MOTOR='part of its name' bash ~/vn_scripts/vn_cut.sh lidar --dry" in text
    assert 'the arbiter and the motor controller driver still run' not in out
    oks = [ln for ln in out.splitlines() if ln.startswith('OK ')]
    assert oks == ([ok] if ok else [])
    for part in not_seen:
        assert 'LOOK    the %s was not found before the cut, so it was NOT checked.' % part in out
    assert not [ln for ln in dry.splitlines() if ln.startswith('OK ')]


def test_cut_watches_a_motor_driver_with_another_name_when_it_is_told(robot):
    robot.start('arbiter', ROBOT['arbiter'])
    robot.start('wheels', '/opt/hiwonder/bin/wheel_board_node --port /dev/ttyACM0')
    robot.start('lidar', LIDAR)
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='ldlidar_node', VN_CUT_MOTOR='wheel_board')
    assert rc == 0, out
    assert 'watch   motor controller driver: process %d /opt/hiwonder/bin/wheel_board_node' % robot.procs['wheels'].pid in out
    assert 'OK      the arbiter and the motor controller driver still run.' in out and 'LOOK' not in out


def test_cut_warns_loudly_when_the_arbiter_ends_with_the_source(robot):
    robot.start('motor', ROBOT['motor'])
    both = ('import signal, subprocess\nsignal.signal(signal.SIGINT, signal.SIG_DFL)\n'
            'p = subprocess.Popen(["sleep", "600"])\nprint(p.pid, flush=True)\np.wait()\n')
    arbiter = robot.start('arbiter', ROBOT['arbiter'], argv=(sys.executable, '-c', both))
    lidar_pid = int(arbiter.stdout.readline())
    robot.list(lidar_pid, LIDAR)
    rc, out = robot.run('lidar', '--now', VN_CUT_LIDAR='ldlidar_node', VN_CUT_CHECK_S='1.0')
    assert rc == 1, out
    assert 'DANGER  the arbiter or the motor controller driver ended too (process %d).' % arbiter.pid in out
    assert not [ln for ln in out.splitlines() if ln.startswith('OK ')] and robot.alive('motor')


# vn_cut.sh: when ros2 is slow or fails it says so, and does not send the person to the drivers tab

def test_cut_says_so_when_ros2_gives_no_answer_in_time(robot):
    robot.whole_robot()
    (robot.bin / 'ros2').write_text('#!/usr/bin/env bash\nexec sleep 20\n')
    t0 = time.time()
    rc, out = robot.run('lidar', '--now', VN_CUT_ROS_S='0.5')
    assert rc == 1 and time.time() - t0 < 10.0, out
    assert 'NOT CUT. ros2 gave no answer in 0.5 s (ros2 topic info -v /scan_raw). Nothing was stopped. Try again.' in out
    assert 'Nobody sends' not in out and 'TAB 1' not in out
    assert robot.gone() == [] and robot.cuts() == []
    assert 'ROS_S="${VN_CUT_ROS_S:-10}"' in open(CUT).read()       # on the robot ros2 gets 10 s


def test_cut_shows_what_ros2_said_when_it_failed(robot):
    robot.whole_robot()
    (robot.bin / 'ros2').write_text('#!/usr/bin/env bash\necho >&2\necho "RuntimeError: the daemon is not there" >&2\n'
                                    'echo "more lines" >&2\nexit 2\n')
    rc, out = robot.run('lidar', '--now')
    assert rc == 1, out
    assert 'NOT CUT. ros2 topic info -v /scan_raw did not work (exit 2). Nothing was stopped. ros2 said:\n' \
           '  RuntimeError: the daemon is not there\n' in out
    assert 'Nobody sends' not in out and 'more lines' not in out
    assert robot.gone() == [] and robot.cuts() == []
    # a topic that ros2 does not know has no sender: that is still the plain answer
    (robot.bin / 'ros2').write_text('#!/usr/bin/env bash\necho "Unknown topic \'/scan_raw\'" >&2\nexit 1\n')
    rc, out = robot.run('lidar', '--now')
    assert rc == 1 and 'NOT CUT. Nobody sends /scan_raw. Is the drivers tab (TAB 1) running?' in out, out
    assert robot.gone() == [] and robot.cuts() == []


# vn_cut.sh: the logged moment is the moment of the cut (REQ-04 reads the stop delay from it)

def read_until(p, word):
    """What the running script said, up to the line with word."""
    out = ''
    while True:
        line = p.stdout.readline()
        out += line
        if word in line:
            return out
        assert line, 'the script ended before it said %r:\n%s' % (word, out)


SLOW = ('import signal, sys, time\n'
        'def on(sig, frame):\n'
        '    open(sys.argv[1], "w").write(repr(time.time()))\n'
        '    time.sleep(1.0)\n'
        '    sys.exit(0)\n'
        'signal.signal(signal.SIGINT, on)\n'
        'print("ready", flush=True)\n'
        'while True:\n'
        '    time.sleep(0.005)\n')


def test_cut_logs_the_moment_of_the_signal_not_the_end_of_the_program(robot):
    """The stand-in driver writes down when the signal reached it and then takes 1 s to end. The logged t
    must be the moment of the signal: not before Enter, and not when the program was gone."""
    robot.whole_robot()
    note = robot.root / 'signal_time.txt'
    p = robot.start('slow', '/opt/drivers/slow_lidar_node', argv=(sys.executable, '-c', SLOW, str(note)))
    assert p.stdout.readline().strip() == 'ready'
    cut = robot.popen('lidar', VN_CUT_LIDAR='slow_lidar')
    head = read_until(cut, 'Press Enter to cut NOW')
    time.sleep(0.5)                                             # the person waits for the right moment
    t_enter = time.time()
    out, _ = cut.communicate('\n', timeout=30)
    assert cut.returncode == 0, head + out
    r = robot.cuts()[0]
    t, t_signal = float(r['t']), float(note.read_text())
    assert t >= t_enter - 0.002
    assert 0.0 <= t_signal - t <= 0.10
    assert 0.9 <= float(r['gone_s']) <= 2.5 and r['result'] == 'stopped'
    assert 'gone    the program ended within %s s' % r['gone_s'] in out


def test_cut_lowport_logs_the_moment_the_port_goes_off(robot):
    devs = usb_robot(robot)
    f = devs['nano'] / 'authorized'
    cut = robot.popen('lowport')
    head = read_until(cut, 'Press Enter to cut NOW')
    time.sleep(0.5)
    t_enter = time.time()
    out, _ = cut.communicate('\n', timeout=30)
    assert cut.returncode == 0 and f.read_text().strip() == '0', head + out
    t = float(robot.cuts()[0]['t'])
    assert t >= t_enter - 0.002
    assert -0.02 <= os.stat(str(f)).st_mtime - t <= 0.10        # the file clock of the system is a few ms coarse


def test_cut_lowport_by_hand_logs_the_moment_of_enter(robot):
    devs = usb_robot(robot)
    blocked(devs, 'missing')
    cut = robot.popen('lowport')
    head = read_until(cut, 'Pull it and press Enter at the same moment.')
    time.sleep(0.5)
    t_enter = time.time()
    out, _ = cut.communicate('\n', timeout=30)
    assert cut.returncode == 0, head + out
    assert -0.002 <= float(robot.cuts()[0]['t']) - t_enter <= 0.15


def test_cut_refuses_when_the_program_ended_while_it_waited_for_enter(robot):
    robot.whole_robot()
    cut = robot.popen('lidar')
    head = read_until(cut, 'Press Enter to cut NOW')
    lidar = robot.procs['lidar']
    lidar.kill()                                                # the driver died by itself before the Enter
    lidar.wait()
    out, _ = cut.communicate('\n', timeout=30)
    assert cut.returncode == 1, head + out
    assert 'NOT CUT. Process %d changed while I waited. Nothing was stopped. Run this again.' % lidar.pid in out
    assert 'CUT     ' not in out and robot.cuts() == [] and robot.gone() == ['lidar']


def test_cut_refuses_when_the_process_id_belongs_to_another_program_after_the_wait(robot):
    """The same process id with another command line (the system gave the number to a new program)."""
    robot.whole_robot()
    turn = 'trap "exec sleep 600" USR1; echo ready; while :; do sleep 0.05; done'
    p = robot.start('turn', '/opt/drivers/turning_lidar_node', argv=('bash', '-c', turn))
    assert p.stdout.readline().strip() == 'ready'
    cut = robot.popen('lidar', VN_CUT_LIDAR='turning_lidar')
    head = read_until(cut, 'Press Enter to cut NOW')
    p.send_signal(signal.SIGUSR1)
    for _ in range(100):
        if open('/proc/%d/cmdline' % p.pid).read().startswith('sleep'):
            break
        time.sleep(0.05)
    assert open('/proc/%d/cmdline' % p.pid).read().startswith('sleep')
    out, _ = cut.communicate('\n', timeout=30)
    assert cut.returncode == 1, head + out
    assert 'NOT CUT. Process %d changed while I waited. Nothing was stopped.' % p.pid in out
    assert robot.gone() == [] and robot.cuts() == []            # the other program was not signalled


# vn_cut.sh lowport on a made-up /sys

def usb(robot, name, vid, pid, product=None, authorized='1', cls='00'):
    d = robot.sys / 'bus' / 'usb' / 'devices' / name
    d.mkdir(parents=True)
    (d / 'idVendor').write_text(vid + '\n')
    (d / 'idProduct').write_text(pid + '\n')
    (d / 'bDeviceClass').write_text(cls + '\n')
    if authorized is not None:
        (d / 'authorized').write_text(authorized + '\n')
    if product:
        (d / 'product').write_text(product + '\n')
    return d


def usb_robot(robot, nano=True):
    """The USB devices of our robot: a hub, the motor controller, the LiDAR adapter and the Arduino."""
    devs = {'hub': usb(robot, 'usb1', '1d6b', '0002', 'xHCI Host Controller', cls='09'),
            'motor': usb(robot, '1-2.1', '1a86', '55d4', 'USB Single Serial'),
            'lidar': usb(robot, '1-2.2', '1a86', '7523', 'USB Serial')}
    if nano:
        devs['nano'] = usb(robot, '1-2.3', '2341', '0058', 'Nano Every')
    (robot.sys / 'bus' / 'usb' / 'devices' / '1-2.3:1.0').mkdir(exist_ok=True)        # an interface: no id files
    return devs


def auth(devs):
    return {k: (d / 'authorized').read_text().strip() for k, d in devs.items() if (d / 'authorized').is_file()}


def test_cut_lowport_switches_off_the_arduino_port_only(robot):
    robot.whole_robot()
    devs = usb_robot(robot)
    back = 'echo 1 > %s' % (devs['nano'] / 'authorized')
    rc, out = robot.run('lowport', '--dry', stdin='')
    assert rc == 0 and 'DRY RUN. Would write 0 to %s and to nothing else.' % (devs['nano'] / 'authorized') in out, out
    assert 'back    ' + back in out and 'Nothing was changed, nothing was logged.' in out
    assert auth(devs) == {'hub': '1', 'motor': '1', 'lidar': '1', 'nano': '1'} and robot.cuts() == []
    t_before = time.time()
    rc, out = robot.run('lowport')
    assert rc == 0, out
    assert auth(devs) == {'hub': '1', 'motor': '1', 'lidar': '1', 'nano': '0'}
    assert robot.gone() == []                                     # the low sensor node keeps running
    assert 'found   USB device 1-2.3 (Nano Every): %s' % devs['nano'] in out
    assert 'To get the port back, this one line:\n  %s\n' % back in out
    r = robot.cuts()[0]
    assert (r['source'], r['how'], r['target'], r['result'], r['what']) == \
        ('lowport', 'usb off', 'usb 1-2.3', 'port off', '2341:0058 Nano Every')
    assert t_before - 0.002 <= float(r['t']) <= time.time()
    assert 'CUT     lowport at %s, t = %s (usb off, USB device 1-2.3)' % (r['wall'], r['t']) in out
    # a second time: it is off already, and the line to bring it back is shown again
    rc, out = robot.run('lowport', '--now')
    assert rc == 1 and 'NOT CUT. This port is already switched off.' in out and back in out
    assert len(robot.cuts()) == 1


def blocked(devs, how):
    """Make the Arduino's authorized file one that cannot be written, in a way that also holds for root."""
    f = devs['nano'] / 'authorized'
    f.unlink()
    if how == 'missing':
        return
    if how == 'folder':
        f.mkdir()                                   # found before the cut: not a file
    else:
        os.symlink('/proc/version', str(f))         # a file the system does not let anyone write: found at the cut


@pytest.mark.parametrize('how', ['missing', 'folder', 'proc'])
def test_cut_lowport_by_hand_when_the_file_cannot_be_written(robot, how):
    if how == 'proc' and not os.path.isfile('/proc/version'):
        pytest.skip('no /proc/version here')
    devs = usb_robot(robot)
    blocked(devs, how)
    rc, out = robot.run('lowport', '--dry', stdin='')
    assert rc == 0 and 'Nothing was changed, nothing was logged.' in out, out
    t_before = time.time()
    rc, out = robot.run('lowport', stdin='\n\n')
    assert rc == 0, out
    assert 'Pull it and press Enter at the same moment.' in out and 'Micro-USB plug of the Arduino' in out
    r = robot.cuts()[0]
    assert (r['source'], r['how'], r['target'], r['result']) == ('lowport', 'plug by hand', 'usb 1-2.3', 'by hand')
    assert t_before - 0.002 <= float(r['t']) <= time.time()
    assert 'To get the port back: push the plug in again.' in out
    assert auth({k: d for k, d in devs.items() if k != 'nano'}) == {'hub': '1', 'motor': '1', 'lidar': '1'}
    rc, out = robot.run('lowport', stdin='')                      # nobody pressed Enter: no time is logged
    assert rc == 1 and 'NOT CUT. No Enter came.' in out and len(robot.cuts()) == 1


def test_cut_lowport_refuses_other_devices(robot):
    devs = usb_robot(robot, nano=False)
    rc, out = robot.run('lowport', '--now')
    assert rc == 1 and 'NOT CUT. No USB device 2341:0058' in out, out
    for usb_id in ('1a86:55d4', '1A86:55D4', '1a86:7523'):          # the motor controller and the LiDAR adapter
        rc, out = robot.run('lowport', '--now', VN_CUT_USB_ID=usb_id)
        assert rc == 1 and 'is the motor controller or the LiDAR adapter, not the Arduino' in out, out
    rc, out = robot.run('lowport', '--now', VN_CUT_USB_ID='1d6b:0002')              # a hub takes others with it
    assert rc == 1 and 'is a USB hub' in out, out
    rc, out = robot.run('lowport', '--now', VN_CUT_USB_ID='arduino')
    assert rc == 1 and 'VN_CUT_USB_ID must look like 2341:0058' in out
    usb(robot, '1-2.3', '2341', '0058', 'Nano Every')
    usb(robot, '1-2.4', '2341', '0058', 'Nano Every')
    devs = dict(devs, a=robot.sys / 'bus/usb/devices/1-2.3', b=robot.sys / 'bus/usb/devices/1-2.4')
    rc, out = robot.run('lowport', '--now')
    assert rc == 1 and 'NOT CUT. 2 USB devices have the id 2341:0058' in out, out
    assert set(auth(devs).values()) == {'1'} and robot.cuts() == []


# vn_syslog.sh on made-up /proc files

STAT = 'cpu  %d 0 %d %d %d 0 0 0 0 0\ncpu0 1 2 3 4 5 6 7 8 9 10\nintr 12345\n'
MEMINFO = 'MemTotal:        7800000 kB\nMemFree:          100000 kB\nMemAvailable:    %d kB\nBuffers:  5 kB\n'
# a fake sleep: every call is "one second later" and puts the next made-up /proc files in place
FAKE_SLEEP = r'''#!/usr/bin/env bash
n="$(cat "$FAKE/n" 2>/dev/null || echo 0)"; n=$((n + 1)); echo "$n" >"$FAKE/n"
[ -f "$FAKE/stat.$n" ] && cp "$FAKE/stat.$n" "$FAKE/root/proc/stat"
[ -f "$FAKE/meminfo.$n" ] && cp "$FAKE/meminfo.$n" "$FAKE/root/proc/meminfo"
exit 0
'''


def jetson(tmp_path):
    """A made-up Jetson: /proc files that change at every (fake) sleep. Returns the environment."""
    fake, out, b = tmp_path / 'fake', tmp_path / 'home' / 'vn_shared', tmp_path / 'bin'
    for d in (fake / 'root' / 'proc', out, b):
        d.mkdir(parents=True)
    (b / 'sleep').write_text(FAKE_SLEEP)
    (b / 'sleep').chmod(0o755)
    # user, system, idle, waiting for the disk (clock ticks) and the memory still free to use (kB)
    steps = [(1000, 200, 8000, 800, 4000000),       # the start
             (1040, 210, 8040, 810, 3806848),       # 100 ticks later, 50 of them idle or waiting: 50.0 %
             (1100, 230, 8050, 820, 2000000),       # 20 of 100 idle: 80.0 %
             (1100, 230, 8140, 830, 1613414)]       # all 100 idle: 0.0 %
    for n, (user, system, idle, wait, avail) in enumerate(steps):
        (fake / ('stat.%d' % n)).write_text(STAT % (user, system, idle, wait))
        (fake / ('meminfo.%d' % n)).write_text(MEMINFO % avail)
    shutil.copy(str(fake / 'stat.0'), str(fake / 'root' / 'proc' / 'stat'))
    shutil.copy(str(fake / 'meminfo.0'), str(fake / 'root' / 'proc' / 'meminfo'))
    env = {k: v for k, v in os.environ.items() if not k.startswith('VN_')}
    return dict(env, HOME=str(tmp_path / 'home'), PATH='%s:%s' % (b, os.environ['PATH']), FAKE=str(fake),
                VN_SYSLOG_ROOT=str(fake / 'root')), out


def syslog_rows(folder):
    files = sorted(f for f in os.listdir(str(folder)) if f.startswith('syslog_'))
    assert len(files) == 1 and re.match(r'^syslog_\d{8}_\d{6}\.csv$', files[0])
    with open(str(folder / files[0]), newline='') as f:
        return str(folder / files[0]), list(csv.DictReader(f))


def test_syslog_writes_cpu_and_memory_from_proc(tmp_path):
    env, out = jetson(tmp_path)
    t_before = time.time()
    p = subprocess.run(['bash', SYSLOG, '3'], env=env, capture_output=True, text=True, timeout=30)
    assert p.returncode == 0, p.stdout + p.stderr
    path, rows = syslog_rows(out)
    assert list(rows[0]) == ['time', 't', 'cpu_pct', 'mem_used_gb']
    assert [r['cpu_pct'] for r in rows] == ['50.0', '80.0', '0.0']
    # MemTotal minus MemAvailable, 1 GB = 1024 x 1024 kB: (7800000 - 3806848) / 1048576 = 3.808
    assert [r['mem_used_gb'] for r in rows] == ['3.808', '5.531', '5.900']
    for r in rows:
        t = float(r['t'])
        assert t_before - 1.0 <= t <= time.time() and re.match(r'^\d{10}\.\d{3}$', r['t'])
        assert r['time'] == time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(int(t)))
    assert 'saved   3 lines: %s' % path in p.stdout and 'sys_summary.py' in p.stdout
    # the summary tool reads what the logger wrote: mean of 50, 80 and 0, and the largest memory
    s = sys_summary.summarise(sys_summary.read(path))
    assert s['lines'] == 3 and s['cpu_mean'] == pytest.approx(130.0 / 3) and s['mem_max'] == pytest.approx(5.9)
    assert s['ok'] is True


def test_syslog_on_the_real_proc_until_ctrl_c(tmp_path):
    out = tmp_path / 'vn_shared'
    out.mkdir()
    env = dict(os.environ, HOME=str(tmp_path), VN_SYSLOG_PERIOD_S='0.2')
    env.pop('VN_SYSLOG_ROOT', None)
    env.pop('VN_SYSLOG_DIR', None)
    p = subprocess.Popen(['bash', SYSLOG], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                         preexec_fn=_plain_sigint)
    try:
        end = time.time() + 20.0
        while time.time() < end and not [f for f in os.listdir(str(out)) if f.startswith('syslog_')]:
            time.sleep(0.05)
        path = str(out / [f for f in os.listdir(str(out)) if f.startswith('syslog_')][0])
        while time.time() < end and len(open(path).read().splitlines()) < 4:
            time.sleep(0.05)
        p.send_signal(signal.SIGINT)                # Ctrl+C
        text = p.communicate(timeout=20)[0]
    finally:
        if p.poll() is None:
            p.kill()
    assert p.returncode == 0 and 'saved   ' in text, text
    path, rows = syslog_rows(out)
    assert len(rows) >= 3
    for r in rows:
        assert 0.0 <= float(r['cpu_pct']) <= 100.0 and 0.0 < float(r['mem_used_gb']) < 4096.0


def test_syslog_refuses_the_container_and_wrong_words(tmp_path):
    (tmp_path / 'shared').mkdir()                   # a robot tab has ~/shared, not ~/vn_shared
    env = {k: v for k, v in os.environ.items() if not k.startswith('VN_')}
    env['HOME'] = str(tmp_path)
    p = subprocess.run(['bash', SYSLOG], env=env, capture_output=True, text=True, timeout=30)
    assert p.returncode == 1 and 'NOT STARTED. The folder %s was not found.' % (tmp_path / 'vn_shared') in p.stdout
    assert 'JETSON TAB' in p.stdout
    (tmp_path / 'vn_shared').mkdir()
    for args in (['x'], ['3', '4'], ['-1']):
        p = subprocess.run(['bash', SYSLOG] + args, env=env, capture_output=True, text=True, timeout=30)
        assert p.returncode == 1 and 'NOT STARTED' in p.stdout
    p = subprocess.run(['bash', SYSLOG], env=dict(env, VN_SYSLOG_ROOT=str(tmp_path / 'nothing')),
                       capture_output=True, text=True, timeout=30)
    assert p.returncode == 1 and 'NOT STARTED. Cannot read' in p.stdout
    assert os.listdir(str(tmp_path / 'vn_shared')) == []


def test_syslog_needs_nothing_but_bash_and_awk():
    """It runs on the Jetson itself, where our package and ROS are not: no python, no ros2 in the code lines."""
    code = '\n'.join(ln for ln in open(SYSLOG).read().splitlines() if not ln.lstrip().startswith('#'))
    code = '\n'.join(ln for ln in code.splitlines() if not ln.lstrip().startswith('echo '))
    for word in ('python', 'ros2', 'tegrastats', 'gawk'):
        assert word not in code, word


# sys_summary.py

def write_syslog(path, rows, head=('time', 't', 'cpu_pct', 'mem_used_gb')):
    with open(str(path), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    return str(path)


def sys_rows(cpu, mem, t0=1795600000.0, clock0=10 * 3600):
    out = []
    for i, (c, m) in enumerate(zip(cpu, mem)):
        s = clock0 + i
        out.append(['2026-11-25 %02d:%02d:%02d' % (s // 3600, s // 60 % 60, s % 60), '%.3f' % (t0 + i), c, m])
    return out


def test_sys_summary_mean_cpu_and_largest_memory(tmp_path, capsys):
    path = write_syslog(tmp_path / 'syslog_20261125_100000.csv',
                        sys_rows(['40.0', '60.0', '', '95.0', '45.0'], ['3.100', '3.200', '3.900', '', '3.300']))
    s = sys_summary.main([path])
    assert s['lines'] == 5 and s['ok'] is True
    assert s['cpu_mean'] == pytest.approx(60.0) and s['cpu_max'] == 95.0        # the empty one is left out
    assert s['mem_max'] == 3.9 and s['mem_mean'] == pytest.approx(3.375)
    out = capsys.readouterr().out
    assert 'time      5 lines, 2026-11-25 10:00:00 to 2026-11-25 10:00:04 (4 s), the whole file' in out
    assert 'cpu       mean 60.00 %, largest 95.0 %' in out and 'memory    largest 3.900 GB, mean 3.375 GB' in out
    assert ('RESULT    PASS: mean CPU 60.00 % (ok, limit 80 %), memory 3.900 GB at most (ok, limit 5.9 GB)') in out


@pytest.mark.parametrize('cpu,mem,ok,said', [
    (['80.0', '80.0'], ['5.900', '5.100'], True, 'RESULT    PASS'),                       # both just on the limit
    (['80.0', '80.2'], ['5.900', '5.100'], False, 'mean CPU 80.10 % (TOO HIGH, limit 80 %)'),
    (['80.0', '80.0'], ['5.901', '5.100'], False, 'memory 5.901 GB at most (TOO HIGH, limit 5.9 GB)'),
    (['99.0', '99.0'], ['7.000', '7.100'], False, 'RESULT    FAIL'),
    (['100.0', '60.0', '80.0'], ['1.000'] * 3, True, 'RESULT    PASS'),                   # one busy second is allowed
])
def test_sys_summary_pass_and_fail_edges(tmp_path, capsys, cpu, mem, ok, said):
    path = write_syslog(tmp_path / 'syslog_20261125_100000.csv', sys_rows(cpu, mem))
    s = sys_summary.main([path])
    out = capsys.readouterr().out
    assert s['ok'] is ok and said in out, out
    p = subprocess.run([sys.executable, os.path.join(TOOLS, 'sys_summary.py'), path], capture_output=True, text=True)
    assert p.returncode == (0 if ok else 1) and said in p.stdout       # the exit code says it too


def test_sys_summary_limits_can_be_given(tmp_path):
    path = write_syslog(tmp_path / 'syslog_20261125_100000.csv', sys_rows(['70.0', '70.0'], ['4.000', '4.500']))
    assert sys_summary.main([path])['ok'] is True
    assert sys_summary.main([path, '--cpu-max', '60'])['ok'] is False
    assert sys_summary.main([path, '--mem-max', '4.4'])['ok'] is False


def test_sys_summary_start_and_end_times(tmp_path, capsys):
    # 100 lines from 10:00:00: quiet, busy from line 30 to 59 (10:00:30 to 10:00:59), quiet again
    cpu = ['20.0'] * 30 + ['90.0'] * 30 + ['20.0'] * 40
    mem = ['3.000'] * 30 + ['6.200'] * 30 + ['3.000'] * 40
    path = write_syslog(tmp_path / 'syslog_20261125_100000.csv', sys_rows(cpu, mem))
    assert sys_summary.main([path])['ok'] is False                      # 6.2 GB in the busy part
    s = sys_summary.main([path, '--from', '10:00:30', '--to', '10:00:59'])
    assert s['lines'] == 30 and s['cpu_mean'] == pytest.approx(90.0) and s['ok'] is False
    s = sys_summary.main([path, '--to', '10:00:29'])
    assert s['lines'] == 30 and s['cpu_mean'] == pytest.approx(20.0) and s['ok'] is True
    s = sys_summary.main([path, '--from', '10:01'])                     # HH:MM works too
    assert s['lines'] == 40 and s['first']['time'].endswith('10:01:00') and s['ok'] is True
    s = sys_summary.main([path, '--from', '1795600060', '--to', '1795600069.5'])       # the t of the run logs
    assert s['lines'] == 10 and s['ok'] is True
    capsys.readouterr()
    s = sys_summary.main([path, '--from', '11:00'])
    assert s['lines'] == 0 and s['ok'] is None
    assert 'RESULT    no line of this file in that time' in capsys.readouterr().out
    with pytest.raises(SystemExit):
        sys_summary.main([path, '--from', 'noon'])


def test_sys_summary_takes_the_time_of_a_run(tmp_path, capsys):
    logs = tmp_path / 'logs'
    logs.mkdir()
    cpu = ['20.0'] * 30 + ['90.0'] * 30 + ['20.0'] * 40
    path = write_syslog(tmp_path / 'syslog_20261125_100000.csv', sys_rows(cpu, ['3.000'] * 100))
    write_log(logs / 'run_20261125_100040_planner.csv', PLAN_HEAD, [[1795600040.0, 'goal', 'G1', 1.0, 1.0, 0.0, 180.0]])
    write_log(logs / 'run_20261125_100040_arbiter.csv', ARB_HEAD,
              [arb_row(1795600040.0 + 0.05 * i) for i in range(301)])       # 15 s: lines 40 to 55
    s = sys_summary.main([path, '--run', '--logs', str(logs)])
    assert s['lines'] == 16 and s['cpu_mean'] == pytest.approx(90.0) and s['ok'] is False
    assert 'the time of run_20261125_100040_arbiter.csv' in capsys.readouterr().out
    s = sys_summary.main([path, '--run', 'run_20261125_1000', '--logs', str(logs), '--cpu-max', '95'])
    assert s['lines'] == 16 and s['ok'] is True
    with pytest.raises(SystemExit):
        sys_summary.main([path, '--run', '--logs', str(logs), '--from', '10:00'])


def test_sys_summary_reads_by_column_name_and_finds_the_newest_file(tmp_path, monkeypatch, capsys):
    rows = [[c, 'x', m, t, tm] for tm, t, c, m in sys_rows(['10.0', '30.0'], ['2.000', '2.500'])]
    old = write_syslog(tmp_path / 'syslog_20261124_090000.csv', sys_rows(['99.0'], ['7.000']))
    os.utime(old, (1e9, 1e9))
    write_syslog(tmp_path / 'syslog_20261125_100000.csv', rows, head=('cpu_pct', 'new', 'mem_used_gb', 't', 'time'))
    write_syslog(tmp_path / 'other.csv', sys_rows(['99.0'], ['7.000']))
    monkeypatch.setenv('VN_SYSLOG_DIR', str(tmp_path))
    s = sys_summary.main([])
    assert s['cpu_mean'] == pytest.approx(20.0) and s['mem_max'] == 2.5 and s['ok'] is True
    assert 'file      syslog_20261125_100000.csv (2 lines)' in capsys.readouterr().out
    monkeypatch.setenv('VN_SYSLOG_DIR', str(tmp_path / 'nothing'))
    with pytest.raises(SystemExit):
        sys_summary.main([])


def test_sys_summary_says_when_the_logger_was_held_up(tmp_path, capsys):
    rows = sys_rows(['50.0'] * 4, ['3.000'] * 4)
    rows[3][1] = '%.3f' % (float(rows[2][1]) + 4.5)
    sys_summary.main([write_syslog(tmp_path / 'syslog_20261125_100000.csv', rows)])
    assert 'LOOK      the largest gap between two lines is 4.5 s' in capsys.readouterr().out


def test_sys_summary_a_mean_just_above_the_limit_is_never_shown_as_the_limit(tmp_path, capsys):
    """A FAIL line must not say "mean CPU 80.00 % (TOO HIGH, limit 80 %)": above the limit the number is
    rounded up. Under the limit it is rounded as before."""
    path = write_syslog(tmp_path / 'syslog_20261125_100000.csv', sys_rows(['80.0', '80.004'], ['5.9004', '5.100']))
    s = sys_summary.main([path])
    out = capsys.readouterr().out
    assert s['ok'] is False and s['cpu_mean'] == pytest.approx(80.002)
    assert 'RESULT    FAIL: mean CPU 80.01 % (TOO HIGH, limit 80 %), memory 5.901 GB at most (TOO HIGH, limit 5.9 GB)' in out
    assert 'cpu       mean 80.01 %' in out and 'memory    largest 5.901 GB' in out
    assert '80.00 % (TOO HIGH' not in out and '5.900 GB at most (TOO HIGH' not in out
    path = write_syslog(tmp_path / 'syslog_20261125_110000.csv', sys_rows(['79.996', '79.998'], ['5.8996', '5.1']))
    s = sys_summary.main([path])
    assert s['ok'] is True
    assert 'RESULT    PASS: mean CPU 80.00 % (ok, limit 80 %), memory 5.900 GB at most (ok, limit 5.9 GB)' \
        in capsys.readouterr().out


def run_of(logs, start_i, seconds):
    """The logs of a run that starts start_i seconds after the syslog file of sys_rows and lasts seconds."""
    t0 = 1795600000.0 + start_i
    write_log(logs / 'run_20261125_100040_planner.csv', PLAN_HEAD, [[t0, 'goal', 'G1', 1.0, 1.0, 0.0, 180.0]])
    write_log(logs / 'run_20261125_100040_arbiter.csv', ARB_HEAD,
              [arb_row(t0 + 0.05 * i) for i in range(int(seconds * 20) + 1)])


@pytest.mark.parametrize('start_i,seconds,lines,said,ok', [
    (10, 60, 61, 'run       60 s long, the lines cover 60 s of it (100 %)', True),
    (90, 100, 10, 'run       100 s long, the lines cover 11 s of it (11 %)', None),         # the logger stopped early
    (-90, 100, 11, 'run       100 s long, the lines cover 12 s of it (12 %)', None),        # the logger started late
    (11, 98, 89, 'run       98 s long, the lines cover 90 s of it (91 %)', True),
    (12, 98, 88, 'run       98 s long, the lines cover 89 s of it (90 %)', True),           # 90.8 %: just enough
    (13, 98, 87, 'run       98 s long, the lines cover 88 s of it (89 %)', None),           # 89.8 %: not enough
])
def test_sys_summary_run_is_not_judged_when_the_logger_covered_too_little_of_it(tmp_path, capsys, start_i, seconds,
                                                                              lines, said, ok):
    """With --run a logger that was started late or stopped early must not give a PASS for the run."""
    logs = tmp_path / 'logs'
    logs.mkdir()
    path = write_syslog(tmp_path / 'syslog_20261125_100000.csv', sys_rows(['20.0'] * 100, ['3.000'] * 100))
    run_of(logs, start_i, seconds)
    s = sys_summary.main([path, '--run', '--logs', str(logs)])
    out = capsys.readouterr().out
    assert s['lines'] == lines and said in out and s['ok'] is ok, out
    if ok is None:
        assert 'LOOK      the lines cover only' in out and '(90 % needed). Start vn_syslog.sh before the goal' in out
        assert 'RESULT    NOT JUDGED: the lines cover only' in out and 'PASS' not in out and 'FAIL' not in out
        assert 'cpu       mean 20.00 %' in out                  # the numbers are still shown
    else:
        assert 'RESULT    PASS' in out and 'LOOK' not in out
    p = subprocess.run([sys.executable, os.path.join(TOOLS, 'sys_summary.py'), path, '--run', '--logs', str(logs)],
                       capture_output=True, text=True)
    assert p.returncode == (0 if ok else 1), p.stdout + p.stderr


def test_sys_summary_nothing_to_judge_is_not_a_pass(tmp_path, capsys):
    """As a program: a file with only the header, one single line, and lines without numbers all end with 1."""
    tool = os.path.join(TOOLS, 'sys_summary.py')
    empty = write_syslog(tmp_path / 'syslog_20261125_100000.csv', [])
    p = subprocess.run([sys.executable, tool, empty], capture_output=True, text=True)
    assert p.returncode == 1 and 'RESULT    no line of this file in that time' in p.stdout, p.stdout + p.stderr
    one = write_syslog(tmp_path / 'syslog_20261125_110000.csv', sys_rows(['20.0'], ['3.000']))
    p = subprocess.run([sys.executable, tool, one], capture_output=True, text=True)
    assert p.returncode == 1 and 'RESULT    NOT JUDGED: only 1 line (2 needed)' in p.stdout, p.stdout + p.stderr
    assert 'PASS' not in p.stdout
    assert sys_summary.main([one])['ok'] is None
    blank = write_syslog(tmp_path / 'syslog_20261125_120000.csv', sys_rows(['', ''], ['3.000', '3.000']))
    p = subprocess.run([sys.executable, tool, blank], capture_output=True, text=True)
    assert p.returncode == 1 and 'RESULT    no CPU or no memory numbers in these lines' in p.stdout


# loop_time.py

ARB_HEAD = ['t', 'x', 'y', 'yaw', 'state', 'v_in', 'wz_in', 'v_out', 'wz_out', 'why',
            'cam_stop', 'rear_ok', 'watch_ok', 'state_ok', 'pose_age_s', 'low_stop', 'low_ok', 'slow']
PLAN_HEAD = ['t', 'kind', 'a', 'b', 'c', 'd', 'e']
LOW_HEAD = ['t', 'left_mm', 'centre_mm', 'right_mm', 'left_class', 'centre_class', 'right_class',
            'stop', 'near', 'why', 'mark_x', 'mark_y', 'state']


def write_log(path, head, rows):
    with open(str(path), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    return str(path)


def arb_row(t, state='DRIVING', why='follow', x=1.0, y=2.0, yaw=0.0):
    v = 0.15 if why == 'follow' else 0.0
    return ['%.3f' % t, x, y, yaw, state, 0.15, 0.0, v, 0.0, why, 0, 1, 1, 1, 0.05, 0, 1, 0]


def arb_log(path, steps, wait_steps=()):
    """An arbiter log from step lengths: first the WAIT rows (wait_steps), then the mission rows (steps)."""
    t, rows = 1795600000.0, []
    rows.append(arb_row(t, 'WAIT', 'state'))
    for d in wait_steps:
        t += d
        rows.append(arb_row(t, 'WAIT', 'state'))
    for i, d in enumerate(steps):
        t += d
        rows.append(arb_row(t, 'PLANNING' if i < 3 else 'DRIVING', 'state' if i < 3 else 'follow'))
    return write_log(path, ARB_HEAD, rows)


def test_loop_time_counts_the_mission_and_shows_the_pauses_before_it(tmp_path, capsys):
    # TAB 3 starts: WAIT rows with two long pauses (1.5 s and 0.4 s) while the other nodes load, then 400 good steps
    wait = [0.05] * 10 + [1.5] + [0.05] * 20 + [0.4] + [0.05] * 9
    path = arb_log(tmp_path / 'run_20261125_100000_arbiter.csv', [0.05] * 401, wait)
    c = loop_time.main([path])
    assert c['ok'] is True and c['steps'] == 400 and c['within'] == 400
    assert c['max_s'] == pytest.approx(0.05, abs=1e-5) and c['mean_s'] == pytest.approx(0.05, abs=1e-5)
    assert c['left_out'] == 42 and c['left_out_max_s'] == pytest.approx(1.5, abs=1e-5)
    assert c['start_s'] == pytest.approx(sum(wait) + 0.05, abs=1e-5)
    out = capsys.readouterr().out
    assert 'counted   from the first row that is not WAIT (3.9 s after the log starts) to the end of the log' in out
    assert 'left out  42 steps before that, the largest 1.500 s (--all counts them too)' in out
    assert 'within    400 of 400 steps within 0.10 s = 100.00 % (needs 99 %)' in out
    assert ('RESULT    PASS: 100.00 % of 400 steps within 0.10 s (ok, needs 99 %), largest step 0.050 s '
            '(ok, limit 0.25 s)') in out
    # --all counts the pauses too: 440 of 442 steps on time is 99.5 %, but two steps are above 0.25 s
    c = loop_time.main([path, '--all'])
    assert c['ok'] is False and c['steps'] == 442 and c['within'] == 440 and c['over'] == 2
    assert c['share_ok'] is True and c['max_s'] == pytest.approx(1.5, abs=1e-5)
    assert c['max_at_s'] == pytest.approx(0.5, abs=1e-5)
    out = capsys.readouterr().out
    assert 'counted   every step of the log (--all)' in out and 'left out' not in out
    assert 'largest   1.500 s, at 0.5 s after the log starts; 2 steps above 0.25 s (needs 0)' in out
    assert 'RESULT    FAIL: 99.54 % of 442 steps' in out and 'largest step 1.500 s (TOO LONG, limit 0.25 s)' in out


@pytest.mark.parametrize('late,longest,ok,said', [
    (0, 0.05, True, 'RESULT    PASS: 100.00 %'),
    (2, 0.12, True, 'RESULT    PASS: 99.00 % of 200 steps within 0.10 s (ok, needs 99 %)'),      # just on the limit
    (3, 0.12, False, 'RESULT    FAIL: 98.50 % of 200 steps within 0.10 s (TOO FEW, needs 99 %)'),
    (1, 0.25, True, 'largest step 0.250 s (ok, limit 0.25 s)'),                                   # just on the limit
    (1, 0.251, False, 'largest step 0.251 s (TOO LONG, limit 0.25 s)'),
    (1, 0.10, True, 'RESULT    PASS: 100.00 % of 200 steps within 0.10 s'),                       # 0.100 is within
    (1, 0.101, True, 'RESULT    PASS: 99.50 % of 200 steps within 0.10 s'),
])
def test_loop_time_pass_and_fail_edges(tmp_path, capsys, late, longest, ok, said):
    steps = [0.05] * 201
    for i in range(late):
        steps[20 + 30 * i] = longest
    path = arb_log(tmp_path / 'run_20261125_100000_arbiter.csv', steps)
    c = loop_time.main([path])
    out = capsys.readouterr().out
    assert c['steps'] == 200 and c['ok'] is ok and said in out, out
    p = subprocess.run([sys.executable, os.path.join(TOOLS, 'loop_time.py'), path], capture_output=True, text=True)
    assert p.returncode == (0 if ok else 1) and said in p.stdout       # the exit code says it too


def test_loop_time_limits_can_be_given(tmp_path):
    steps = [0.05] * 201
    steps[50] = 0.12
    path = arb_log(tmp_path / 'run_20261125_100000_arbiter.csv', steps)
    assert loop_time.main([path])['ok'] is True
    assert loop_time.main([path, '--max', '0.11'])['ok'] is False
    assert loop_time.main([path, '--share', '99.9'])['ok'] is False
    assert loop_time.main([path, '--within', '0.15', '--share', '100'])['ok'] is True


def test_loop_time_without_a_mission_a_clock_step_and_an_empty_log(tmp_path, capsys):
    path = arb_log(tmp_path / 'run_20261125_100000_arbiter.csv', [], [0.05] * 50)       # never left WAIT
    c = loop_time.main([path])
    assert c['no_mission'] and c['steps'] == 50 and c['ok'] is True
    assert 'the state never left WAIT' in capsys.readouterr().out
    # the clock was set back by 30 s in the middle of a run: that step is not a loop time
    rows = [arb_row(1795600000.0 + 0.05 * i) for i in range(100)] + \
           [arb_row(1795599970.0 + 0.05 * i) for i in range(100)]
    path = write_log(tmp_path / 'run_20261125_110000_arbiter.csv', ARB_HEAD, rows)
    c = loop_time.main([path])
    assert c['back'] == 1 and c['steps'] == 198 and c['ok'] is True
    assert 'left out  1 steps where the clock went back' in capsys.readouterr().out
    path = write_log(tmp_path / 'run_20261125_120000_arbiter.csv', ARB_HEAD, [arb_row(1795600000.0)])
    c = loop_time.main([path])
    assert c['steps'] == 0 and c['ok'] is None and 'RESULT    no steps to check' in capsys.readouterr().out
    p = subprocess.run([sys.executable, os.path.join(TOOLS, 'loop_time.py'), path], capture_output=True, text=True)
    assert p.returncode == 1                                    # nothing checked is not a pass


@pytest.mark.parametrize('steps,ok', [(1, None), (19, None), (20, True)])
def test_loop_time_a_few_steps_are_not_a_pass(tmp_path, capsys, steps, ok):
    """One good step is not a measurement of the loop: under 20 steps (1 s) there is no PASS."""
    path = arb_log(tmp_path / 'run_20261125_100000_arbiter.csv', [0.05] * (steps + 1))
    c = loop_time.main([path])
    out = capsys.readouterr().out
    assert c['steps'] == steps and c['ok'] is ok, out
    if ok is None:
        assert 'RESULT    NOT JUDGED: only %d steps in this log (20 needed, 1 s of the loop)' % steps in out
        assert 'PASS' not in out
    p = subprocess.run([sys.executable, os.path.join(TOOLS, 'loop_time.py'), path], capture_output=True, text=True)
    assert p.returncode == (0 if ok else 1)


def test_loop_time_finds_the_arbiter_log_of_a_run(tmp_path, capsys):
    arb_log(tmp_path / 'run_20261125_100001_arbiter.csv', [0.05] * 101)
    write_log(tmp_path / 'run_20261125_100000_planner.csv', PLAN_HEAD, [[1795600000.0, 'goal', 'G1', 1, 1, 0, 180]])
    for arg in ([], ['run_20261125_1000'], [str(tmp_path / 'run_20261125_100000_planner.csv')]):
        c = loop_time.main(arg + ['--logs', str(tmp_path)])
        assert c['steps'] == 100 and c['ok'] is True
        assert 'log       run_20261125_100001_arbiter.csv (102 rows)' in capsys.readouterr().out
    os.remove(str(tmp_path / 'run_20261125_100001_arbiter.csv'))
    with pytest.raises(SystemExit):
        loop_time.main(['--logs', str(tmp_path)])


# cut_delay.py

CUT_HEAD = ['wall', 't', 'source', 'how', 'target', 'gone_s', 'result', 'what']
T0 = 1795600000.0


def cut_run(d, hold_i=208, why='lidar', slow=(), cuts=()):
    """A run of 20 s at 0.15 m/s along x. From row hold_i (at 0.05 s x hold_i) the arbiter holds for the reason
    why, and the robot rolls 0.03 m more. hold_i None: it never holds. slow: rows told to drive 0.05 m/s only.
    cuts: (seconds after the start, source, gone_s) for cuts.csv."""
    write_log(d / 'run_20261125_100000_planner.csv', PLAN_HEAD, [[T0, 'goal', 'G1', 5.0, 0.0, 0.0, 60.0]])
    rows = []
    for i in range(400):
        held = hold_i is not None and i >= hold_i
        x = 0.0075 * i if not held else 0.0075 * hold_i + min(0.03, 0.01 * (i - hold_i))
        r = arb_row(T0 + 0.05 * i, why=why if held else 'follow', x=round(x, 4), y=0.0)
        if i in slow:
            r[7] = 0.05
        if held:
            r[14] = round(0.05 * (i - hold_i + 1), 2)         # the pose froze at the hold
        rows.append(r)
    write_log(d / 'run_20261125_100001_arbiter.csv', ARB_HEAD, rows)
    if cuts:
        write_log(d / 'cuts.csv', CUT_HEAD, [
            [time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(T0 + s)), '%.3f' % (T0 + s), src,
             'usb off' if src == 'lowport' else 'INT', 'pid 4242', gone, 'stopped', 'a driver'] for s, src, gone in cuts])


def test_cut_delay_from_the_cut_to_the_hold(tmp_path, capsys):
    # an old cut of another day, the LiDAR cut of this run at 10.02 s, and a camera cut when the robot stood already
    cut_run(tmp_path, cuts=[(-90000.0, 'low', '0.10'), (10.02, 'lidar', '0.21'), (15.0, 'camera', '0.30')])
    res = cut_delay.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert [d['source'] for d in res] == ['lidar', 'camera']        # the old cut is not of this run
    d = res[0]
    assert d['driving'] and d['held'] and d['why'] == 'lidar' and d['v_before'] == 0.15
    assert d['delay_s'] == pytest.approx(0.38, abs=1e-5)          # the first held row is the one at 10.40 s
    assert d['told_m'] == pytest.approx(0.15 * 0.38, abs=1e-5)
    assert d['pose_m'] == pytest.approx(0.09, abs=1e-6) and d['pose_age_s'] == pytest.approx(2.05)
    assert 'run       run_20261125_100001_arbiter.csv' in out
    assert 't = %.3f (INT, pid 4242, stopped)' % (T0 + 10.02) in out
    assert 'gone      the program had ended 0.21 s after the cut' in out
    assert 'hold      0.38 s after the cut, reason "lidar" (state DRIVING)' in out
    assert 'told      to drive 0.057 m in that time (speed 0.15 m/s at the cut' in out
    assert 'pose      moved 0.090 m from the cut to 2 s after the hold (pose age then 2.05 s; check by tape)' in out
    assert ('RESULT    lidar: held 0.38 s after the cut, reason "lidar", told to drive 0.057 m '
            '(REQ-04: 0.25 m by tape)') in out
    assert not res[1]['driving']
    assert ('RESULT    camera: no stop delay from this cut, the robot was not driving at it (state DRIVING, '
            'why lidar)') in out
    assert out.count('hold      ') == 1


def test_cut_delay_counts_the_speed_that_was_told_row_by_row(tmp_path, capsys):
    # the low sensor port goes off at 10.02 s: three rows at 0.05 m/s before the hold at 10.40 s, reason low
    cut_run(tmp_path, why='low', slow=(205, 206, 207), cuts=[(10.02, 'lowport', '')])
    d = cut_delay.main([str(tmp_path / 'run_20261125_100000_planner.csv')])[0]
    assert d['why'] == 'low' and d['delay_s'] == pytest.approx(0.38, abs=1e-5)
    assert d['told_m'] == pytest.approx(0.15 * (0.03 + 4 * 0.05) + 0.05 * 3 * 0.05, abs=1e-5)
    out = capsys.readouterr().out
    assert 'RESULT    lowport: held 0.38 s after the cut, reason "low", told to drive 0.042 m' in out
    assert 'gone      ' not in out                                # a port has no program that ends
    # a cut that falls on a row: that row is the first one after the cut
    assert cut_delay.delay(run_logs.rows(str(tmp_path / 'run_20261125_100001_arbiter.csv')), T0 + 10.0)[
        'delay_s'] == pytest.approx(0.40, abs=1e-5)


def test_cut_delay_says_when_the_robot_was_not_held_and_when_there_is_no_cut(tmp_path, capsys):
    cut_run(tmp_path, hold_i=None, cuts=[(10.02, 'camera', '0.20')])
    res = cut_delay.main(['--logs', str(tmp_path)])
    assert res[0]['driving'] and not res[0]['held']
    assert 'RESULT    camera: the robot was NOT held after this cut, up to the end of the log' in capsys.readouterr().out
    # a cut file from somewhere else, with no cut of this run in it
    other = write_log(tmp_path / 'other.csv', CUT_HEAD, [['x', '%.3f' % (T0 + 500.0), 'lidar', 'INT', 'pid 1', '', '', '']])
    assert cut_delay.main(['--logs', str(tmp_path), '--cuts', other]) == []
    assert 'RESULT    no cut of other.csv lies inside this run' in capsys.readouterr().out
    os.remove(str(tmp_path / 'cuts.csv'))                           # no cut file at all
    assert cut_delay.main(['--logs', str(tmp_path)]) == []
    assert 'RESULT    no cut of cuts.csv lies inside this run' in capsys.readouterr().out
    os.remove(str(tmp_path / 'run_20261125_100001_arbiter.csv'))
    with pytest.raises(SystemExit):
        cut_delay.main(['--logs', str(tmp_path)])


def test_cut_delay_reads_the_line_that_the_cut_script_wrote(robot, capsys):
    """The two ends together: vn_cut.sh writes cuts.csv, cut_delay.py finds that cut in an arbiter log around it."""
    robot.whole_robot()
    rc, out = robot.run('lidar', '--now')
    assert rc == 0, out
    t = float(robot.cuts()[0]['t'])
    write_log(robot.logs / 'run_20261125_100000_planner.csv', PLAN_HEAD, [[t - 5.0, 'goal', 'G1', 5.0, 0.0, 0.0, 60.0]])
    rows = [arb_row(t - 5.0 + 0.05 * i, why='follow' if 0.05 * i < 5.3 else 'lidar') for i in range(200)]
    write_log(robot.logs / 'run_20261125_100001_arbiter.csv', ARB_HEAD, rows)
    res = cut_delay.main(['--logs', str(robot.logs)])
    assert len(res) == 1 and res[0]['source'] == 'lidar' and res[0]['why'] == 'lidar'
    assert 0.25 <= res[0]['delay_s'] <= 0.36
    assert 'RESULT    lidar: held 0.3' in capsys.readouterr().out


# run_summary.py with a low sensor log

def low_row(t, stop=0, why='', mark=('', ''), state='DRIVING', mm=(800, 900, 1000)):
    return ['%.3f' % t, mm[0], mm[1], mm[2], 'clear', 'near' if stop else 'clear', 'clear', stop, stop, why,
            mark[0], mark[1], state]


def make_low_run(d, low_name='run_20261118_113000_low.csv', head=LOW_HEAD, extra=()):
    """Goal G1 at t 100: a low stop from 130.0 to 131.5 with one mark at 130.2, ARRIVED at 160.
    Goal G2 at t 170: no low stop, no mark, NO_PATH at 185. The low sensor log started half an hour before
    the run (the node runs for the whole session). Before G1 (self test at 60 to 62) and between the goals
    (a person in front at 163 to 166, and a mark) the low log has stops that belong to no goal."""
    write_log(d / 'run_20261118_120000_planner.csv', PLAN_HEAD, [
        [100.0, 'goal', 'G1', 5.0, 2.0, 0.0, 10.0],
        [100.1, 'plan', 100.1, 'ok', 0.1, 300, 6.0],
        [100.1, 'state', 100.1, 'PLANNING', 'DRIVING', 'path 1, 6.00 m'],
        [160.0, 'state', 160.0, 'DRIVING', 'ARRIVED', 'goal reached'],
        [170.0, 'goal', 'G2', 1.0, 1.0, 0.0, 180.0],
        [170.2, 'plan', 170.2, 'no_path', 3.0, 9000, 0.0],
        [170.2, 'state', 170.2, 'PLANNING', 'NO_PATH_RETRY', 'no_path'],
        [185.0, 'state', 185.0, 'NO_PATH_RETRY', 'NO_PATH', 'no path after waiting']])
    rows, t = [], 100.0
    while t < 190.0:
        if t < 160.0:
            rows.append(arb_row(t, why='low' if 130.0 <= t < 131.5 else 'follow'))
        else:
            rows.append(arb_row(t, state='ARRIVED' if t < 170.0 else 'NO_PATH_RETRY', why='state', x=5.03, y=1.96))
        t = round(t + 0.05, 3)
    write_log(d / 'run_20261118_120000_arbiter.csv', ARB_HEAD, rows)
    low, t = [], 50.0
    while t < 190.0:
        if 60.0 <= t < 62.0:
            r = low_row(t, 1, 'self test: waiting for left', state='WAIT')
        elif 130.0 <= t < 131.5:
            r = low_row(t, 1, 'close centre 0.23 m', mark=('3.210', '2.040') if 130.2 <= t < 130.29 else ('', ''),
                        mm=(800, 230, 1000))                # one row has the mark
        elif 163.0 <= t < 166.0:
            r = low_row(t, 1, 'close left 0.20 m', mark=('5.300', '2.000') if 163.0 <= t < 163.09 else ('', ''),
                        state='ARRIVED')
        else:
            r = low_row(t)
        low.append(r + list(extra))
        t = round(t + 0.09, 3)
    if low_name:
        write_log(d / low_name, head, low)


def test_run_summary_counts_low_stops_and_low_marks_per_goal(tmp_path, capsys):
    make_low_run(tmp_path)
    run = run_logs.find_run(None, str(tmp_path))
    assert run['low'] is None                                   # not within 30 s of the run: it is the session's log
    assert run_logs.low_log(run).endswith('run_20261118_113000_low.csv')
    g1, g2 = run_summary.summarise(run)
    assert len(g1['low_stops']) == 1 and len(g1['low_marks']) == 1
    t, d, why = g1['low_stops'][0]
    assert t == pytest.approx(30.0, abs=0.1) and d == pytest.approx(1.5, abs=0.1) and why == 'close centre 0.23 m'
    assert g1['low_marks'][0] == (pytest.approx(30.25, abs=0.1), 3.21, 2.04)
    assert g2['low_stops'] == [] and g2['low_marks'] == []
    # the lines of v3.1 are still there, word for word, and the new ones are extra
    run_summary.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert 'stops     low 1 times, 1.5 s in all' in out
    assert 'RESULT    G1 ARRIVED in 60.0 s, goal error 0.05 m, replans 0, stops 1' in out
    assert 'RESULT    G2 NO_PATH in 15.0 s, goal error no error (not arrived), replans 0, stops 0' in out
    assert 'low log   run_20261118_113000_low.csv' in out
    assert 'low       low stops: 1, low marks: 1 (low sensor log, from the goal command to the end of this goal)' in out
    assert re.search(r'  low stop at +30\.\d s for +1\.\d s: close centre 0\.23 m', out)
    assert re.search(r'  low mark at +30\.\d s: x 3\.210, y 2\.040 \(map\)', out)
    assert 'low       low stops: 0, low marks: 0' in out
    assert 'LOW       this run: low stops: 1, low marks: 1, counted for 2 of 2 goals (LOW-03 needs 0 and 0)' in out


def test_run_summary_low_columns_are_read_by_name(tmp_path):
    """New columns at the end of the low log header, and another order, change nothing."""
    make_low_run(tmp_path, head=LOW_HEAD + ['wall_s', 'source'], extra=('0.0', 'low'))
    g1, g2 = run_summary.summarise(run_logs.find_run(None, str(tmp_path)))
    assert (len(g1['low_stops']), len(g1['low_marks']), len(g2['low_stops']), len(g2['low_marks'])) == (1, 1, 0, 0)
    path = str(tmp_path / 'run_20261118_113000_low.csv')
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    order = ['mark_y', 'mark_x', 'why', 'stop', 't', 'state']
    write_log(path, order, [[r[k] for k in order] for r in rows])
    g1, g2 = run_summary.summarise(run_logs.find_run(None, str(tmp_path)))
    assert (len(g1['low_stops']), len(g1['low_marks']), len(g2['low_stops']), len(g2['low_marks'])) == (1, 1, 0, 0)


def test_run_summary_a_mark_kept_over_rows_counts_once_and_a_new_place_counts_again(tmp_path):
    rows = [low_row(100.0 + 0.09 * i) for i in range(100)]
    for i in range(10, 20):
        rows[i] = low_row(100.0 + 0.09 * i, 1, 'close centre 0.20 m', mark=('1.000', '2.000'))     # the same mark, 10 rows
    for i in range(40, 43):
        rows[i] = low_row(100.0 + 0.09 * i, 1, 'close right 0.22 m', mark=('1.500', '2.%d00' % (i - 40)))   # 3 places
    ev = run_summary.low_events([dict(zip(LOW_HEAD, [str(v) for v in r])) for r in rows], 100.0, 200.0)
    assert ev['rows'] == 100 and len(ev['stops']) == 2
    assert [(x, y) for _, x, y in ev['marks']] == [(1.0, 2.0), (1.5, 2.0), (1.5, 2.1), (1.5, 2.2)]
    # a stop that is still up at the end of the time is counted, with the time it had so far
    ev = run_summary.low_events([dict(zip(LOW_HEAD, [str(v) for v in r])) for r in rows], 100.0, 100.0 + 0.09 * 14.5)
    assert ev['rows'] == 15 and len(ev['stops']) == 1 and ev['stops'][0][1] == pytest.approx(0.09 * 4, abs=1e-6)


def test_run_summary_counts_the_mark_rows_of_the_v32_low_node(tmp_path):
    """The low node of v3.2 writes a mark as a row of its own, once per mark: no readings, why "mark ...",
    the place in mark_x and mark_y, the stop still up. Two sensors can mark in the same step."""
    rows = []
    for i in range(100):
        t, up = 100.0 + 0.09 * i, 20 <= i < 40
        rows.append(low_row(t, 1 if up else 0, 'close centre 0.23 m' if up else ''))
        for at, name, x in ((22, 'centre', '3.21'), (22, 'left', '3.19'), (31, 'centre', '3.25')):
            if i == at:
                rows.append(['%.3f' % t, '', '', '', '', '', '', 1, 1, 'mark %s 0.23 m new' % name, x, '2.04', 'DRIVING'])
    ev = run_summary.low_events([dict(zip(LOW_HEAD, [str(v) for v in r])) for r in rows], 100.0, 200.0)
    assert len(ev['stops']) == 1 and ev['stops'][0][2] == 'close centre 0.23 m'       # the mark rows split no stop
    assert ev['stops'][0][1] == pytest.approx(0.09 * 20, abs=1e-6)
    assert [(x, y) for _, x, y in ev['marks']] == [(3.21, 2.04), (3.19, 2.04), (3.25, 2.04)]


def test_run_summary_says_when_the_low_stops_cannot_be_counted(tmp_path, capsys):
    make_low_run(tmp_path, low_name=None)                       # no low sensor log at all
    g1, g2 = run_summary.summarise(run_logs.find_run(None, str(tmp_path)))
    assert g1['low_stops'] is None and g1['low_marks'] is None and g1['low_log'] is None
    run_summary.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert 'low log   none (low stops and marks are not counted)' in out
    assert out.count('low       not counted: no low sensor log for this run') == 2 and 'LOW       ' not in out
    assert 'RESULT    G1 ARRIVED in 60.0 s, goal error 0.05 m, replans 0, stops 1' in out
    # a low log that ends before the run (the node was stopped): not counted, and it says so. Never "0 stops".
    write_log(tmp_path / 'run_20261118_110000_low.csv', LOW_HEAD, [low_row(10.0 + 0.09 * i) for i in range(50)])
    run_summary.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert 'low log   run_20261118_110000_low.csv' in out
    assert out.count('low       not counted: the low sensor log has no rows in this time') == 2
    # a low log that started after the run is not the run's
    os.remove(str(tmp_path / 'run_20261118_110000_low.csv'))
    write_log(tmp_path / 'run_20261118_130000_low.csv', LOW_HEAD, [low_row(100.0 + 0.09 * i) for i in range(50)])
    assert run_logs.low_log(run_logs.find_run(None, str(tmp_path))) is None


def test_run_summary_reads_the_log_of_our_real_low_node(tmp_path, monkeypatch, capsys):
    """The real node on fake ROS writes the low log (catches a changed column name). The made-up Arduino:
    self test, then two close readings at the centre sensor, then clear again."""
    import test_low_v3 as lowt
    w = lowt.ready().send('1000,200,1000', 2).send(lowt.CLEAR, 30)
    node = lowt.make_node(tmp_path, monkeypatch, w)
    lowt.step(node, w.t + 0.1)
    node.on_stop()
    with open(node.log.path, newline='') as f:
        rows = list(csv.DictReader(f))
    for name in ('t', 'stop', 'why', 'mark_x', 'mark_y'):
        assert name in rows[0], name                            # the columns the summary reads, by name
    up = [float(r['t']) for r in rows if r['stop'] == '1' and 'centre' in r['why']]
    assert up, 'the made-up Arduino gave no stop'
    # a planner log for a goal sent after the self test, just before the close readings
    t0, t1 = up[0] - 0.1, float(rows[-1]['t']) + 1.0
    assert [r['stop'] for r in rows if t0 - 0.2 <= float(r['t']) < up[0]] and \
        all(r['stop'] == '0' for r in rows if t0 - 0.2 <= float(r['t']) < up[0])        # the self test stop is over
    stamp = time.strftime('%Y%m%d_%H%M%S', time.localtime(run_logs._stamp(node.log.path) + 45))
    write_log(tmp_path / ('run_%s_planner.csv' % stamp), PLAN_HEAD, [
        [t0, 'goal', 'G1', 5.0, 2.0, 0.0, 10.0], [t1, 'state', t1, 'DRIVING', 'ARRIVED', 'goal reached']])
    write_log(tmp_path / ('run_%s_arbiter.csv' % stamp), ARB_HEAD, [arb_row(t0 + 0.05 * i) for i in range(20)])
    res = run_summary.main(['--logs', str(tmp_path)])
    assert res[0]['low_log'] == os.path.basename(node.log.path)
    assert len(res[0]['low_stops']) == 1 and 'centre' in res[0]['low_stops'][0][2]
    assert res[0]['low_stops'][0][0] == pytest.approx(0.1, abs=0.01)
    assert isinstance(res[0]['low_marks'], list)
    assert 'low       low stops: 1, ' in capsys.readouterr().out


def test_new_tools_read_the_logs_of_a_fake_world_run(tmp_path, capsys):
    """Our real nodes in the fake world: loop_time reads the real arbiter log (20 Hz, state WAIT before the goal),
    and run_summary says that it has no low sensor log, since the low node does not run in this world."""
    from fake_world import P, World
    w = World(tmp_path)
    w.run_to(P.goal_hold_s + 0.5)
    w.go()
    w.run(200.0, until=lambda: w.state() in ('ARRIVED', 'NO_PATH'))
    w.run(1.0)
    w.close()
    c = loop_time.main(['--logs', str(tmp_path)])
    assert c['ok'] is True and c['steps'] > 200 and c['max_s'] == pytest.approx(0.05, abs=1e-3)
    assert c['left_out'] > 50 and not c['no_mission']           # the rows before the goal are WAIT rows
    assert c['start_s'] == pytest.approx(P.goal_hold_s + 0.5, abs=0.3)
    res = run_summary.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert res[0]['end'] == 'ARRIVED' and 'RESULT    FINISH ARRIVED' in out
    if res[0]['low_log'] is None:
        assert res[0]['low_stops'] is None and 'low       not counted: no low sensor log for this run' in out
    else:                                                       # a later fake world may run the low node too
        assert 'low       ' in out


# vn_copy_logs.sh takes cuts.csv and the syslog files along

def test_copy_logs_takes_the_cuts_and_the_syslog_files(tmp_path):
    home, logs, cfg = tmp_path / 'home', tmp_path / 'home' / 'm4_logs', tmp_path / 'config'
    for d in (logs, home / 'shared', cfg, tmp_path / 'maps', tmp_path / 'bin'):
        d.mkdir(parents=True)
    (tmp_path / 'bin' / 'ps').write_text('#!/usr/bin/env bash\nexit 0\n')     # this machine's process list must not matter
    (tmp_path / 'bin' / 'ps').chmod(0o755)
    (cfg / 'm4_params.yaml').write_text('/**:\n  ros__parameters:\n    goals: "FINISH:1,1,0"\n')
    (logs / 'run_20261125_101500_arbiter.csv').write_text('t\n1\n')
    (logs / 'cuts.csv').write_text('wall,t,source,how,target,gone_s,result,what\n')
    os.utime(str(logs / 'cuts.csv'), (1e9, 1e9))                 # old, but always taken (like the drill log)
    (home / 'shared' / 'syslog_20261125_101400.csv').write_text('time,t,cpu_pct,mem_used_gb\n')
    old = home / 'shared' / 'syslog_20261101_090000.csv'
    old.write_text('time,t,cpu_pct,mem_used_gb\n')
    os.utime(str(old), (1e9, 1e9))                               # from another day: not taken
    (home / 'shared' / 'vn_syslog.sh').write_text('x\n')           # the script copy for the Jetson is not a log
    env = {k: v for k, v in os.environ.items() if not k.startswith('VN_')}
    env = dict(env, HOME=str(home), PATH='%s:%s' % (tmp_path / 'bin', os.environ['PATH']), VN_LOGS=str(logs),
               VN_MAPS=str(tmp_path / 'maps'), VN_PARAMS=str(cfg / 'm4_params.yaml'))
    p = subprocess.run(['bash', os.path.join(SCRIPTS, 'vn_copy_logs.sh'), 'lab7'], env=env, capture_output=True,
                       text=True, timeout=60, cwd=str(tmp_path))
    assert p.returncode == 0 and 'COPIED' in p.stdout, p.stdout + p.stderr
    zips = [f for f in os.listdir(str(home / 'shared')) if f.endswith('.zip')]
    assert len(zips) == 1
    stem = zips[0][:-4]
    names = set(zipfile.ZipFile(str(home / 'shared' / zips[0])).namelist())
    assert stem + '/m4_logs/cuts.csv' in names and stem + '/m4_logs/run_20261125_101500_arbiter.csv' in names
    assert stem + '/syslog/syslog_20261125_101400.csv' in names
    assert stem + '/syslog/syslog_20261101_090000.csv' not in names
    assert not [n for n in names if n.endswith('vn_syslog.sh')]
    assert 'syslog  1 files from %s' % (home / 'shared') in p.stdout
    assert old.exists() and (home / 'shared' / 'syslog_20261125_101400.csv').exists()      # copied, never moved
    # without syslog files there is no syslog folder and no syslog line
    os.remove(str(home / 'shared' / 'syslog_20261125_101400.csv'))
    p = subprocess.run(['bash', os.path.join(SCRIPTS, 'vn_copy_logs.sh'), 'lab7b'], env=env, capture_output=True,
                       text=True, timeout=60, cwd=str(tmp_path))
    assert p.returncode == 0 and 'syslog ' not in p.stdout, p.stdout + p.stderr
    z = [f for f in os.listdir(str(home / 'shared')) if f.endswith('lab7b.zip')][0]
    assert not [n for n in zipfile.ZipFile(str(home / 'shared' / z)).namelist() if '/syslog/' in n]


def test_the_new_files_are_where_the_copy_lines_of_the_run_sheet_find_them():
    """The two new scripts have their own folder, scripts_v32, and are copied with scripts_v32/*.sh. The
    scripts folder holds the 12 scripts of v3.1, because an old test counts them (also in the team pack).
    Tools are run from the tools folder. The helpers of ~/vn_scripts never move the robot, so the two new
    scripts send nothing."""
    assert sorted(os.listdir(NEW_SCRIPTS)) == ['vn_cut.sh', 'vn_syslog.sh']
    old = sorted(n for n in os.listdir(SCRIPTS) if n.endswith('.sh'))
    assert len(old) == 12 and 'vn_cut.sh' not in old and 'vn_syslog.sh' not in old
    for name in ('vn_cut.sh', 'vn_syslog.sh'):
        assert os.access(os.path.join(NEW_SCRIPTS, name), os.X_OK), name
        text = open(os.path.join(NEW_SCRIPTS, name)).read()
        assert text.startswith('#!/usr/bin/env bash\n# %s : ' % name)
        for word in ('cmd_vel', 'topic pub', '/vn/go', 'goal_pose', 'drive:=true'):
            assert word not in text, (name, word)
    for name in ('sys_summary.py', 'loop_time.py', 'cut_delay.py'):
        assert os.path.isfile(os.path.join(TOOLS, name))
    assert sorted(os.listdir(os.path.join(PKG, 'run'))) == ['vn_go.sh', 'vn_phase2.sh', 'vn_stop.sh']
