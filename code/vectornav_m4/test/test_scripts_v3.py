"""v3 helper and run scripts, run for real with a fake ros2 and a fake vn_check.py on PATH (no ROS needed).

The fake ros2 is a small shell script in tmp_path: it writes every call into calls.txt and answers
'ros2 topic echo' with the file echo_<topic> (/ turned into _) when that file is there.
"""
import os
import re
import shutil
import stat
import subprocess
import sys
import zipfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
SCRIPTS = os.path.join(PKG, 'scripts')
RUN = os.path.join(PKG, 'run')
sys.path.insert(0, PKG)

from vectornav_m4.ros_io import parse_goals  # noqa: E402

FAKE_ROS2 = r'''#!/usr/bin/env bash
D="${FAKE_ROS:?}"
printf '%s\n' "$*" >>"$D/calls.txt"
case "$1 $2" in
  "topic echo")
    t=""; for a in "$@"; do case "$a" in /*) t="$a" ;; esac; done
    f="$D/echo$(printf '%s' "$t" | tr '/' '_')"
    if [ -f "$f" ]; then cat "$f"; echo '---'; fi ;;
  "topic pub") echo "publisher: beginning loop"; exit "${FAKE_PUB_RC:-0}" ;;
  "topic info") echo "Publisher count: ${FAKE_SCAN_PUBS:-1}" ;;
  "node list") cat "$D/nodes" 2>/dev/null ;;
  "pkg prefix") echo /home/ubuntu/ros2_ws/install/vectornav_m4 ;;
  "run nav2_map_server")
    name=""; while [ $# -gt 0 ]; do [ "$1" = "-f" ] && name="$2"; shift; done
    printf 'P5\n4 3\n255\n' >"$name.pgm"; printf '\376\376\376\376\0\0\376\376\315\315\376\376' >>"$name.pgm"
    printf 'image: %s.pgm\nmode: trinary\nresolution: 0.050\norigin: [-1.000, -2.000, 0]\n' "$name" >"$name.yaml" ;;
  "launch vectornav_m4") echo "LAUNCH $*" ;;
esac
exit 0
'''

FAKE_CHECK = r'''import os, sys
pose = os.environ.get('FAKE_POSE', '')
if sys.argv[1:] == ['pose'] and pose:
    x, y, h = [float(v) for v in pose.split()]
    print('Robot on the map: x %+.3f m, y %+.3f m, heading %+.1f deg.' % (x, y, h))
    print('Rear wheels: x %+.2f, y %+.2f. That is 0.00 m from the START mark in a straight line.' % (x, y))
else:
    print('No map -> base_footprint transform. The map tab is not running, or it has no pose yet.')
'''

PARAMS = '''# Settings for all our M4 nodes.
/**:
  ros__parameters:
    # goals on the saved map: NAME:x,y,heading_deg; separate goals with ;
    goals: "FINISH:10.12,-5.34,0"
    map_frame: map
    rear_axle_x_m: -0.020
    body_front_m: 0.195        # rear wheel centres to the very front of the robot
    cam_stop_m: 0.15
    cam_image_timeout_s: 1.0   # 2 Nov lab: camera gaps up to 0.5 s at 10 Hz
'''


class Env:
    def __init__(self, tmp_path):
        self.root = tmp_path
        self.home = tmp_path / 'home'
        self.bin = tmp_path / 'bin'
        self.ros = tmp_path / 'ros'
        self.logs = self.home / 'm4_logs'
        self.maps = tmp_path / 'maps'
        self.cfg = tmp_path / 'config'
        for d in (self.home, self.bin, self.ros, self.logs, self.maps, self.cfg):
            d.mkdir(parents=True, exist_ok=True)
        ros2 = self.bin / 'ros2'
        ros2.write_text(FAKE_ROS2)
        ros2.chmod(ros2.stat().st_mode | stat.S_IEXEC)
        ps = self.bin / 'ps'                    # the process list of this machine must not matter
        ps.write_text('#!/usr/bin/env bash\nprintf "%s" "${FAKE_PS:-}"\n')
        ps.chmod(ps.stat().st_mode | stat.S_IEXEC)
        self.check = self.home / 'vn_check.py'
        self.check.write_text(FAKE_CHECK)
        (self.home / 'vn_teleop.py').write_text('')
        self.params = self.cfg / 'm4_params.yaml'
        self.params.write_text(PARAMS)
        self.env = dict(os.environ, HOME=str(self.home), PATH='%s:%s' % (self.bin, os.environ['PATH']),
                        FAKE_ROS=str(self.ros), VN_LOGS=str(self.logs), VN_MAPS=str(self.maps),
                        VN_PARAMS=str(self.params), VN_CHECK=str(self.check), VN_WARM_S='1', VN_NO_PICTURE='1',
                        MACHINE_TYPE='MentorPi_Acker')
        self.env.pop('FAKE_POSE', None)

    def run(self, script, *args, timeout=60, **env):
        e = dict(self.env, **{k: str(v) for k, v in env.items()})
        path = os.path.join(RUN if script in ('vn_go.sh', 'vn_stop.sh') else SCRIPTS, script)
        p = subprocess.run(['bash', path] + [str(a) for a in args], env=e, capture_output=True, text=True,
                           timeout=timeout, cwd=str(self.root))
        return p.returncode, p.stdout + p.stderr

    def echo(self, topic, text):
        (self.ros / ('echo' + topic.replace('/', '_'))).write_text(text + '\n')

    def calls(self):
        f = self.ros / 'calls.txt'
        return f.read_text().splitlines() if f.exists() else []

    def goals(self):
        line = [ln for ln in self.params.read_text().splitlines() if ln.strip().startswith('goals:')][0]
        return line, parse_goals(line.split(':', 1)[1].strip().strip('"'))


@pytest.fixture
def env(tmp_path):
    return Env(tmp_path)


ALL = sorted([os.path.join(SCRIPTS, n) for n in os.listdir(SCRIPTS) if n.endswith('.sh')]
             + [os.path.join(RUN, n) for n in os.listdir(RUN) if n.endswith('.sh')])


# every script: bash -n and shellcheck

@pytest.mark.parametrize('path', ALL, ids=os.path.basename)
def test_script_syntax_and_shellcheck(path):
    assert subprocess.run(['bash', '-n', path], capture_output=True).returncode == 0
    sc = shutil.which('shellcheck') or os.path.join(os.path.dirname(sys.executable), 'shellcheck')
    if not os.path.isfile(sc):
        pytest.skip('no shellcheck here')
    p = subprocess.run([sc, '-S', 'warning', path], capture_output=True, text=True)
    assert p.returncode == 0, p.stdout


def test_only_the_run_folder_sends_on_topics():
    """The helpers in ~/vn_scripts never move the robot (test_teleop checks them word by word).
    vn_go.sh and vn_stop.sh do send, so they live in run/ and are copied to ~/vn_run, not ~/vn_scripts."""
    assert sorted(os.listdir(RUN)) == ['vn_go.sh', 'vn_phase2.sh', 'vn_stop.sh']
    go, phase2, stop = (open(os.path.join(RUN, n)).read() for n in ('vn_go.sh', 'vn_phase2.sh', 'vn_stop.sh'))
    assert 'THIS MOVES THE ROBOT' in go and 'cmd_vel' not in go and 'drive:=true' in go
    assert 'THIS MOVES THE ROBOT' in phase2 and 'cmd_vel' not in phase2 and 'drive:=true' in phase2
    assert 'cmd_vel' not in stop and '/vn/go' not in stop.replace('# ', '')
    assert re.findall(r'ros2 topic pub [^\n]*', stop.split('set -u')[1]) == [
        'ros2 topic pub --times 3 --rate 10 /vn/estop std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1; then']


# vn_teach_goal.sh

def test_teach_goal_stores_the_rear_axle_pose_with_heading_and_tolerance(env):
    rc, out = env.run('vn_teach_goal.sh', 'entrance', FAKE_POSE='1.0 2.0 90.0')
    assert rc == 0, out
    line, g = env.goals()
    assert line == '    goals: "FINISH:10.12,-5.34,0; ENTRANCE:1.000,1.980,90.0,10"'   # rear axle 0.020 behind
    assert g['FINISH'] == (10.12, -5.34, 0.0) and g['ENTRANCE'][3] == 10.0
    assert 'stored  ENTRANCE:1.000,1.980,90.0,10' in out and 'bash ~/vn_run/vn_go.sh ENTRANCE' in out
    assert 'mapping runs' not in out                     # no mapping here (the check must not find itself)
    # every other line is as it was, and the backup is the old file
    assert [ln for ln in env.params.read_text().splitlines() if 'goals:' not in ln] == \
        [ln for ln in PARAMS.splitlines() if 'goals:' not in ln]
    baks = [f for f in os.listdir(str(env.cfg)) if '.bak_' in f]
    assert len(baks) == 1 and (env.cfg / baks[0]).read_text() == PARAMS
    assert (env.cfg / 'm4_params.yaml.orig').read_text() == PARAMS
    assert 'goal taught: ENTRANCE' in (env.logs / 'vn_drill_log.txt').read_text()


def test_teach_goal_while_mapping_says_to_save_the_map(env):
    rc, out = env.run('vn_teach_goal.sh', 'G1', FAKE_POSE='1 2 0', FAKE_PS='1 /usr/bin/python3 ros2 launch slam slam.launch.py\n')
    assert rc == 0 and 'NOTE    mapping runs: save the map before you stop mapping' in out


def test_teach_goal_replaces_a_goal_in_its_place_and_keeps_the_rest(env):
    env.params.write_text(PARAMS.replace('"FINISH:10.12,-5.34,0"', '"G1:1,1,0,10; FINISH:10.12,-5.34,0; G2:2,2,0"'))
    rc, out = env.run('vn_teach_goal.sh', 'G1', '15', FAKE_POSE='0.5 -0.5 -45.0')
    assert rc == 0, out
    line, g = env.goals()
    assert line == '    goals: "G1:0.486,-0.486,-45.0,15; FINISH:10.12,-5.34,0; G2:2,2,0"'
    assert 'was     G1:1,1,0,10' in out


def test_teach_goal_puts_a_new_finish_first_and_adds_a_missing_goals_line(env):
    env.params.write_text(PARAMS.replace('"FINISH:10.12,-5.34,0"', '"G1:1,1,0,10"'))
    assert env.run('vn_teach_goal.sh', 'FINISH', '180', FAKE_POSE='3 4 0')[0] == 0
    assert env.goals()[0] == '    goals: "FINISH:2.980,4.000,0.0,180; G1:1,1,0,10"'
    env.params.write_text(PARAMS.replace('    goals: "FINISH:10.12,-5.34,0"\n', ''))
    assert env.run('vn_teach_goal.sh', 'G3', FAKE_POSE='3 4 0')[0] == 0
    assert env.params.read_text().splitlines()[3] == '    goals: "G3:2.980,4.000,0.0,10"'


@pytest.mark.parametrize('args,pose,rc,text', [
    (['G1'], '', 2, 'NOT STORED. No pose'),
    ([], '1 2 3', 1, 'Give one goal name'),
    (['1ABC'], '1 2 3', 1, 'Give one goal name'),
    (['G1', '0'], '1 2 3', 1, 'heading tolerance'),
    (['G1', '200'], '1 2 3', 1, 'heading tolerance'),
    (['G1', 'x'], '1 2 3', 1, 'heading tolerance'),
    (['stop'], '1 2 3', 1, 'word the planner uses'),
])
def test_teach_goal_refuses_and_changes_nothing(env, args, pose, rc, text):
    got, out = env.run('vn_teach_goal.sh', *args, FAKE_POSE=pose)
    assert got == rc and text in out, out
    assert env.params.read_text() == PARAMS and not [f for f in os.listdir(str(env.cfg)) if '.bak_' in f]


# vn_finish_tape.sh and vn_check.py finish keep the taught goals

def test_finish_tape_keeps_taught_goals(env):
    env.params.write_text(PARAMS.replace('"FINISH:10.12,-5.34,0"', '"FINISH:1,1,0; G1:1,1,0,10"'))
    rc, out = env.run('vn_finish_tape.sh', '3.0', '0.5')
    assert rc == 0, out
    assert env.goals()[0] == '    goals: "FINISH:2.98,0.50,0; G1:1,1,0,10"'
    env.params.write_text(PARAMS)                           # a file with FINISH only: the line as in v2
    assert env.run('vn_finish_tape.sh', 'clear')[0] == 0
    assert env.goals()[0] == '    goals: "FINISH:0.0,0.0,0"'


def test_vn_check_finish_keeps_taught_goals(env, monkeypatch):
    import importlib.util
    spec = importlib.util.spec_from_file_location('vn_check_v3', os.path.join(PKG, 'tools', 'vn_check.py'))
    chk = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(chk)
    env.params.write_text(PARAMS.replace('"FINISH:10.12,-5.34,0"', '"G1:1,1,0,10; FINISH:9,9,0"'))
    monkeypatch.setattr(chk, 'YAML', str(env.params))
    chk.put('goals', chk.goals_with('FINISH:2.00,3.00,0'))
    assert env.goals()[0] == '    goals: "G1:1,1,0,10; FINISH:2.00,3.00,0"'
    env.params.write_text(PARAMS.replace('"FINISH:10.12,-5.34,0"', '"G1:1,1,0,10"'))
    chk.put('goals', chk.goals_with('FINISH:2.00,3.00,0'))
    assert env.goals()[0] == '    goals: "FINISH:2.00,3.00,0; G1:1,1,0,10"'


# vn_go.sh and vn_stop.sh

def test_go_sends_a_known_goal_the_way_the_team_does(env):
    env.params.write_text(PARAMS.replace('"FINISH:10.12,-5.34,0"', '"FINISH:10.12,-5.34,0; ENTRANCE:1,2,90,10"'))
    rc, out = env.run('vn_go.sh', 'entrance')
    assert rc == 0 and 'SENT    ENTRANCE' in out and 'goal    ENTRANCE:1,2,90,10' in out, out
    assert env.calls() == ['topic pub --once /vn/go std_msgs/msg/String {data: ENTRANCE}']
    assert 'go ENTRANCE' in (env.logs / 'vn_drill_log.txt').read_text()


def test_go_refuses_an_unknown_goal_and_sends_nothing(env):
    rc, out = env.run('vn_go.sh', 'FINSH')
    assert rc == 1 and 'NOT SENT' in out and 'Known goals: FINISH\n' in out
    assert env.calls() == []
    assert env.run('vn_go.sh')[0] == 1 and env.run('vn_go.sh', 'A', 'B')[0] == 1 and env.calls() == []


def test_go_stop_needs_no_goal_and_a_failed_send_says_so(env):
    assert env.run('vn_go.sh', 'stop')[0] == 0
    assert env.calls() == ['topic pub --once /vn/go std_msgs/msg/String {data: STOP}']
    rc, out = env.run('vn_go.sh', 'FINISH', FAKE_PUB_RC=1)
    assert rc == 1 and 'NOT SENT?' in out


def test_stop_sends_the_emergency_stop(env):
    rc, out = env.run('vn_stop.sh')
    assert rc == 0 and 'SENT    emergency stop' in out
    assert env.calls() == ['topic pub --times 3 --rate 10 /vn/estop std_msgs/msg/Bool {data: true}']
    rc, out = env.run('vn_stop.sh', FAKE_PUB_RC=1)
    assert rc == 1 and 'Ctrl+C in TAB 3 NOW' in out


def test_stop_without_ros2_says_what_to_do(env):
    rc, out = env.run('vn_stop.sh', PATH='/usr/bin:/bin')
    assert rc == 1 and 'NOT SENT' in out and 'Ctrl+C in TAB 3 NOW' in out


# vn_save_map.sh keeps the pose, vn_localize.sh uses it only for its own map

def save_map(env, name='vn_map_a', pose='1.5 -0.25 30.0'):
    rc, out = env.run('vn_save_map.sh', name, FAKE_POSE=pose)
    assert rc == 0, out
    return env.maps / (name + '.yaml'), out


def test_save_map_keeps_the_pose_with_the_map_name_and_fingerprint(env):
    y, out = save_map(env)
    pose = (env.maps / 'vn_map_a.pose.txt').read_text()
    assert 'map: vn_map_a\n' in pose and 'pose: 1.500 -0.250 30.0\n' in pose
    with open(str(y)) as f:
        crc, size = subprocess.run(['cksum'], stdin=f, capture_output=True, text=True).stdout.split()
    assert 'yaml: %s %s\n' % (crc, size) in pose and re.search(r'^pgm: \d+ 23$', pose, re.M)
    assert 'kept    the pose x, y, heading = 1.500 -0.250 30.0' in out and 'SAVED' in out


def test_save_map_without_a_pose_keeps_no_pose_file(env):
    (env.maps / 'vn_map_b.pose.txt').write_text('map: vn_map_b\npose: 9 9 9\n')     # an old one under this name
    rc, out = env.run('vn_save_map.sh', 'vn_map_b', FAKE_POSE='')
    assert rc == 0 and 'kept    NO pose' in out, out
    assert not (env.maps / 'vn_map_b.pose.txt').exists()


def launch_line(out):
    return [ln for ln in out.splitlines() if ln.startswith('LAUNCH ')][0]


def test_localize_starts_amcl_from_the_pose_kept_with_the_map(env):
    y, _ = save_map(env)
    rc, out = env.run('vn_localize.sh', VN_FORCE=1)
    assert rc == 0, out
    assert 'start_x:=1.500 start_y:=-0.250 start_yaw:=0.5236' in launch_line(out)
    assert 'where the robot stood when this map was saved' in out and 'LOOK:   the robot must not have moved' in out


def test_localize_typed_numbers_win_and_must_be_three(env):
    y, _ = save_map(env)
    rc, out = env.run('vn_localize.sh', 'newest', '0.15', '0', '0', VN_FORCE=1)
    assert rc == 0 and 'start_x:=0.15 start_y:=0 start_yaw:=0.0000' in launch_line(out) and 'typed on the line' in out
    for args in (['newest', '0.05', '0'], ['newest', '0.05'], ['newest', '1', '2', '3', '4']):
        rc, out = env.run('vn_localize.sh', *args, VN_FORCE=1)
        assert rc == 1 and 'NOT STARTED. Give the map and all three' in out and 'LAUNCH' not in out


def test_localize_ignores_a_pose_file_of_a_changed_map(env):
    y, _ = save_map(env)
    with open(str(env.maps / 'vn_map_a.pgm'), 'ab') as f:
        f.write(b'\0')                                       # the picture was changed after the save
    rc, out = env.run('vn_localize.sh', VN_FORCE=1)
    assert 'ignored: %s (vn_map_a.pgm changed after the pose was kept)' % (env.maps / 'vn_map_a.pose.txt') in out
    assert 'start_x:=0 start_y:=0 start_yaw:=0.0000' in launch_line(out) and 'where mapping began' in out


def test_localize_ignores_the_pose_file_of_another_map(env):
    save_map(env, 'vn_map_old', '4 4 90')
    save_map(env, 'vn_map_new', '1 1 0')
    shutil.copy(str(env.maps / 'vn_map_old.pose.txt'), str(env.maps / 'vn_map_new.pose.txt'))
    rc, out = env.run('vn_localize.sh', str(env.maps / 'vn_map_new.yaml'), VN_FORCE=1)
    assert "it is for the map 'vn_map_old'" in out and 'start_x:=0 start_y:=0' in launch_line(out)
    rc, out = env.run('vn_localize.sh', str(env.maps / 'vn_map_old.yaml'), VN_FORCE=1)
    assert 'start_x:=4.000 start_y:=4.000 start_yaw:=1.5708' in launch_line(out)


def test_localize_ignores_a_left_over_start_file_audit_case(env):
    """Audit 16 Nov, finding 6 / annex (e): a kept START from an older map must not move AMCL's start."""
    (env.maps / 'vn_course.pgm').write_bytes(b'P5\n2 2\n255\n\xfe\xfe\xfe\xfe')
    (env.maps / 'vn_course.yaml').write_text('image: vn_course.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    (env.logs / 'vn_start_pose.txt').write_text('1.250 -0.400 90.0\n')
    rc, out = env.run('vn_localize.sh', VN_FORCE=1)
    assert rc == 0, out
    assert 'start_x:=0 start_y:=0 start_yaw:=0.0000' in launch_line(out)
    assert 'ignored: %s' % (env.logs / 'vn_start_pose.txt') in out and '1.250 -0.400 90.0' in out
    rc, out = env.run('vn_localize.sh', 'newest', '1.250', '-0.400', '90.0', VN_FORCE=1)    # typed: used
    assert 'start_x:=1.250 start_y:=-0.400 start_yaw:=1.5708' in launch_line(out)


def test_localize_still_refuses_while_mapping_runs(env):
    save_map(env)
    (env.ros / 'nodes').write_text('/slam_toolbox\n')
    rc, out = env.run('vn_localize.sh')
    assert rc == 1 and 'Mapping still runs' in out and 'LAUNCH' not in out


# vn_ready.sh: the LOW line and the LOW MODE line in each mode

def ready(env, mode, low=('0.53', '1.20', '0.80'), status='ok', quick=True):
    text = PARAMS if mode is None else PARAMS + '    low_mode: %s          # "off" | "stop" | "full"\n' % mode
    env.params.write_text(text)
    env.echo('/scan_raw', '0.0087')
    env.echo('/ascamera/camera_publisher/depth0/image_raw', '16UC1')
    env.echo('/ros_robot_controller/battery', '8100')
    if status is not None:
        env.echo('/vn/low_status', status)
    elif (env.ros / 'echo_vn_low_status').exists():
        (env.ros / 'echo_vn_low_status').unlink()
    for s, r in zip(('left', 'centre', 'right'), low):
        f = env.ros / ('echo_vn_low_' + s)
        if r is not None:
            env.echo('/vn/low/' + s, r)
        elif f.exists():
            f.unlink()
    args = ['quick'] if quick else []
    return env.run('vn_ready.sh', *args, FAKE_POSE='0 0 0')


def line(out, word):
    return [ln for ln in out.splitlines() if re.match(r'^\S+\s+%s\s' % word, ln)][0]


@pytest.mark.parametrize('mode', ['"off"', '"stop"', '"full"', "'full'", 'off'])
def test_ready_all_three_real_readings_is_ok_in_every_mode(env, mode):
    rc, out = ready(env, mode)
    assert rc == 0 and out.rstrip().endswith('READY.'), out
    assert line(out, 'LOW') == 'OK    LOW      left 0.53 m, centre 1.20 m, right 0.80 m; status: ok'
    word = mode.strip('"\'')
    assert out.count('LOW MODE: %s ' % word) == 1 and out.splitlines()[-2].startswith('****  LOW MODE: ' + word)


def test_ready_missing_low_mode_means_off_and_is_said(env):
    rc, out = ready(env, None, low=(None, None, None), status=None)
    assert rc == 0, out
    assert line(out, 'LOW').startswith('--    LOW      left no message, centre no message, right no message')
    assert 'LOW MODE: off   (not in m4_params.yaml, so off) the robot does NOT stop for low obstacles' in out


def test_ready_off_mode_is_only_told_when_a_sensor_has_no_reading(env):
    rc, out = ready(env, '"off"', low=('0.53', '.inf', None))
    assert rc == 0 and 'READY.' in out, out
    assert line(out, 'LOW') == ('--    LOW      left 0.53 m, centre no echo, right no message; status: ok '
                                '(low_mode off: only told)')


@pytest.mark.parametrize('mode', ['"stop"', '"full"'])
@pytest.mark.parametrize('low,status,why', [
    (('0.53', '.inf', '0.80'), 'self test: waiting for centre', 'hold a hand 0.3 m in front'),
    (('0.53', 'inf', '0.80'), 'ok', 'hold a hand'),
    ((None, None, None), None, 'The low sensor node is not running'),
    ((None, None, None), 'no data', 'sends no readings: check the Arduino USB plug'),
    (('0.53', '1.20', '0.80'), 'fault centre', 'reports a fault'),
])
def test_ready_on_modes_need_three_real_readings(env, mode, low, status, why):
    rc, out = ready(env, mode, low=low, status=status)
    assert rc == 1 and out.rstrip().endswith('NOT READY. Read the LOOK lines. To map and drive by keys, '
                                             'POSE and LIDAR must be OK.'), out
    assert line(out, 'LOW').startswith('LOOK  LOW') and why in line(out, 'LOW')
    assert 'LOW MODE: %s ' % mode.strip('"') in out


def test_ready_unknown_mode_is_a_look(env):
    rc, out = ready(env, '"fll"')
    assert rc == 1 and 'LOW MODE: fll  (in m4_params.yaml) UNKNOWN' in out


def test_ready_full_list_has_the_low_lines_and_the_kept_map_pose(env):
    save_map(env)
    rc, out = ready(env, '"stop"', quick=False)
    assert rc == 0 and out.rstrip().endswith('READY.'), out
    assert line(out, 'LOW').startswith('OK    LOW') and 'LOW MODE: stop' in out.splitlines()[-2]
    assert line(out, 'MAPPOSE') == 'OK    MAPPOSE  kept with the newest map: 1.500 -0.250 30.0 (x y heading_deg, TAB 2 starts there)'
    rc, out = ready(env, '"stop"', low=('0.5', None, '0.5'), quick=False)
    assert rc == 1 and line(out, 'LOW').startswith('LOOK  LOW')


# vn_copy_logs.sh

def test_copy_logs_collects_this_sitting_into_a_dated_zip(env):
    (env.home / 'shared').mkdir()
    (env.logs / 'run_20261118_101500_arbiter.csv').write_text('t\n1\n')
    old = env.logs / 'run_20261101_090000_arbiter.csv'
    old.write_text('t\n')
    os.utime(str(old), (1e9, 1e9))
    (env.logs / 'vn_drill_log.txt').write_text('x localize on %s start 0 0 0\n' % (env.maps / 'vn_used.yaml'))
    os.utime(str(env.logs / 'vn_drill_log.txt'), (1e9, 1e9))     # old, but always taken
    for name, t in (('vn_used', 1e9), ('vn_new', None), ('vn_other', 1e9)):
        (env.maps / (name + '.yaml')).write_text('image: %s.pgm\n' % name)
        (env.maps / (name + '.pgm')).write_bytes(b'P5')
        (env.maps / (name + '.pose.txt')).write_text('map: %s\n' % name)
        if t:
            for ext in ('.yaml', '.pgm', '.pose.txt'):
                os.utime(str(env.maps / (name + ext)), (t, t))
    (env.cfg / 'amcl.yaml').write_text('x: 1\n')
    rc, out = env.run('vn_copy_logs.sh', 'lab2')
    assert rc == 0 and 'COPIED' in out, out
    zips = [f for f in os.listdir(str(env.home / 'shared')) if f.endswith('.zip')]
    assert len(zips) == 1 and re.match(r'vn_out_\d{4}_\d{4}_lab2\.zip$', zips[0])
    names = set(zipfile.ZipFile(str(env.home / 'shared' / zips[0])).namelist())
    stem = zips[0][:-4]
    assert stem + '/m4_logs/run_20261118_101500_arbiter.csv' in names
    assert stem + '/m4_logs/run_20261101_090000_arbiter.csv' not in names
    assert stem + '/m4_logs/vn_drill_log.txt' in names
    for f in ('vn_new.yaml', 'vn_new.pgm', 'vn_new.pose.txt', 'vn_used.yaml', 'vn_used.pose.txt'):
        assert stem + '/maps/' + f in names
    assert stem + '/maps/vn_other.yaml' not in names
    assert stem + '/m4_config/m4_params.yaml' in names and stem + '/m4_config/amcl.yaml' in names
    assert 'scp husainvectornav@JETSON_ADDRESS:vn_shared/%s ~/Desktop/' % zips[0] in out
    # nothing was moved or deleted
    assert old.exists() and (env.maps / 'vn_other.yaml').exists()


def test_copy_logs_refuses_a_bad_label(env):
    assert env.run('vn_copy_logs.sh')[0] == 1
    assert env.run('vn_copy_logs.sh', 'a b')[0] == 1
    assert env.run('vn_copy_logs.sh', 'lab', 'x')[0] == 1


# vn_add_settings.sh

PKG_YAML = '''/**:
  ros__parameters:
    goals: "FINISH:0.0,0.0,0"
    map_frame: map
    rear_axle_x_m: -0.085
    body_front_m: 0.195        # rear wheel centres to the very front of the robot
    cam_stop_m: 0.25
    cam_image_timeout_s: 2.5   # audit (a)
    low_mode: "off"            # "off" | "stop" | "full", in quotes
    low_stop_m: 0.25           # 2 readings in a row under this = stop
    cruise_mps: 0.25
'''


def test_add_settings_adds_missing_lines_and_changes_no_value(env):
    pkg = env.root / 'pkg.yaml'
    pkg.write_text(PKG_YAML)
    rc, out = env.run('vn_add_settings.sh', pkg)
    assert rc == 0, out
    new = env.params.read_text()
    assert new.startswith(PARAMS.replace('cam_image_timeout_s: 1.0', 'cam_image_timeout_s: 2.5'))
    added = new[len(PARAMS):].splitlines()
    assert added[0].startswith('    # added by vn_add_settings.sh on ')
    assert added[1:] == ['    low_mode: "off"            # "off" | "stop" | "full", in quotes',
                         '    low_stop_m: 0.25           # 2 readings in a row under this = stop',
                         '    cruise_mps: 0.25']
    assert 'changed cam_image_timeout_s 1.0 -> 2.5' in out and 'added   low_mode: "off"' in out
    assert 'REMIND  cam_stop_m is 0.15 here: it is measured from the camera lens' in out
    assert 'body_front_m' not in out                             # 18 Nov correction 2: it stays 0.195, no reminder
    assert 'DONE    3 added, 1 changed' in out
    p = parse_goals('FINISH:10.12,-5.34,0')
    assert env.goals()[1] == p                                   # robot values untouched (goals, axle, cam_stop)
    assert 'rear_axle_x_m: -0.020' in new and 'cam_stop_m: 0.15' in new
    baks = [f for f in os.listdir(str(env.cfg)) if '.bak_' in f]
    assert len(baks) == 1 and (env.cfg / baks[0]).read_text() == PARAMS
    # the second time there is nothing to do: no change, no new backup
    rc, out = env.run('vn_add_settings.sh', pkg)
    assert rc == 0 and 'NOTHING TO ADD' in out and env.params.read_text() == new
    assert len([f for f in os.listdir(str(env.cfg)) if '.bak_' in f]) == 1


def test_add_settings_keeps_a_deliberate_robot_value_and_reads_a_zip(env):
    env.params.write_text(PARAMS.replace('cam_image_timeout_s: 1.0', 'cam_image_timeout_s: 1.8'))
    z = env.root / 'vectornav_m4_v3.zip'
    with zipfile.ZipFile(str(z), 'w') as f:
        f.writestr('vectornav_m4/config/m4_params.yaml', PKG_YAML)
        f.writestr('vectornav_m4/config/amcl.yaml', 'a: 1\n')
    rc, out = env.run('vn_add_settings.sh', z)
    assert rc == 0, out
    assert 'kept    cam_image_timeout_s 1.8: not the old 1.0' in out
    assert 'cam_image_timeout_s: 1.8' in env.params.read_text() and 'cruise_mps: 0.25' in env.params.read_text()


def test_add_settings_with_the_real_package_yaml_on_a_v2_robot_file(env):
    """Generic: whatever keys the package yaml gets later, a robot file without them gets them."""
    pkg = os.path.join(PKG, 'config', 'm4_params.yaml')
    lines = open(pkg).read().splitlines(True)
    keys = [ln for ln in lines if re.match(r'^    [a-z_]+:', ln)]
    robot = ''.join(ln for ln in lines if ln not in keys[-3:])     # the robot lacks the last 3 settings
    env.params.write_text(robot)
    rc, out = env.run('vn_add_settings.sh', pkg)
    assert rc == 0, out
    for ln in keys[-3:]:
        assert 'added   ' + ln.strip() in out
    assert set(re.findall(r'^\s+([a-z_]+):', env.params.read_text(), re.M)) == \
        set(re.findall(r'^\s+([a-z_]+):', open(pkg).read(), re.M))


def test_add_settings_refuses_the_same_file_and_missing_files(env):
    assert env.run('vn_add_settings.sh', env.params)[0] == 1
    assert env.run('vn_add_settings.sh')[0] == 1
    assert env.run('vn_add_settings.sh', env.root / 'nope.yaml')[0] == 1
    assert env.params.read_text() == PARAMS
