"""The two launch files, loaded on fake launch modules: what they declare and what the defaults are.

A line that leaves something out must give the safe thing: no driving, no second set of drivers, no wrong map.
"""
import importlib.util
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import fake_ros  # noqa: E402


def load(name):
    fake_ros.install_launch()
    path = os.path.join(HERE, '..', 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def parts(desc, kind):
    return [e for e in desc.args[0] if type(e).__name__ == kind]


def declared(desc):
    """{argument name: default value, or None when the argument must be given}."""
    return {a.args[0]: a.kw.get('default_value') for a in parts(desc, 'DeclareLaunchArgument')}


def test_m4_launch_is_a_dry_run_unless_told_to_drive():
    desc = load('m4.launch.py').generate_launch_description()
    assert declared(desc)['drive'] == 'false'
    nodes = {n.kw['executable']: n for n in parts(desc, 'Node')}
    assert sorted(nodes) == ['vn_arbiter', 'vn_camera_guard', 'vn_dot', 'vn_follower', 'vn_lidar_watch', 'vn_passage',
                             'vn_planner']
    drive = nodes['vn_arbiter'].kw['parameters'][1]['drive']
    assert type(drive).__name__ == 'LaunchConfiguration' and drive.args == ('drive',)
    # the other six nodes never get the drive setting
    assert all(len(n.kw['parameters']) == 1 for exe, n in nodes.items() if exe != 'vn_arbiter')
    # the line on the screen says the truth about what arms the robot
    said = [''.join(x for x in e.kw['msg'] if isinstance(x, str)) for e in parts(desc, 'LogInfo')]
    assert any('true, yes, on or 1 = ARMED. Anything else = dry run' in ln for ln in said)


def test_m4_launch_sends_zeros_and_stops_when_the_arbiter_dies_by_itself():
    desc = load('m4.launch.py').generate_launch_description()
    arbiter = [n for n in parts(desc, 'Node') if n.kw['executable'] == 'vn_arbiter'][0]
    watch = [h.args[0] for h in parts(desc, 'RegisterEventHandler')]
    assert [type(h).__name__ for h in watch] == ['OnProcessExit', 'OnProcessExit']
    assert watch[0].kw['target_action'] is arbiter
    on_exit = watch[0].kw['on_exit']
    # Ctrl+C in the launch tab: the arbiter has sent its own zeros, nothing more is started
    assert on_exit(None, type('Ctx', (), {'is_shutdown': True})()) is None
    # killed or crashed while the launch runs: zero commands on the wheel topic
    said, zeros = on_exit(None, type('Ctx', (), {'is_shutdown': False})())
    assert type(said).__name__ == 'LogInfo' and 'arbiter is gone' in said.kw['msg']
    assert type(zeros).__name__ == 'ExecuteProcess'
    assert zeros.kw['cmd'] == ['ros2', 'topic', 'pub', '--times', '5', '--rate', '20', '/controller/cmd_vel',
                               'geometry_msgs/msg/Twist', '{}']
    # and when the zeros are out, everything else is stopped
    assert watch[1].kw['target_action'] is zeros
    last = watch[1].kw['on_exit']
    assert [type(a).__name__ for a in last] == ['EmitEvent'] and type(last[0].kw['event']).__name__ == 'Shutdown'


def test_m4_launch_still_starts_when_the_arbiter_watch_cannot_be_made(monkeypatch):
    mod = load('m4.launch.py')
    monkeypatch.setitem(sys.modules, 'launch.event_handlers', None)      # this import now fails
    desc = mod.generate_launch_description()
    assert len(parts(desc, 'Node')) == 7 and not parts(desc, 'RegisterEventHandler')
    assert any('no arbiter watch' in str(e.kw['msg']) for e in parts(desc, 'LogInfo'))


def test_arbiter_node_alone_is_a_dry_run_too(tmp_path):
    fake_ros.install()
    from vectornav_m4 import arbiter_node
    fake_ros.Bus.reset()
    fake_ros.Bus.overrides = {'log_dir': str(tmp_path)}
    arb = arbiter_node.ArbiterNode()
    assert arb.drive is False
    assert any('dry run' in ln[1] for ln in arb.logger.lines)
    # what drive:=... on the launch line turns into. A typing mistake gives the dry run, never the armed robot
    for text, want in (('true', True), ('True', True), (True, True), ('1', True), ('yes', True), ('false', False),
                       (False, False), ('0', False), ('ture', False)):
        fake_ros.Bus.reset()
        fake_ros.Bus.overrides = {'log_dir': str(tmp_path), 'drive': text}
        arb = arbiter_node.ArbiterNode()
        assert arb.drive is want
        assert any('ARMED' in ln[1] and ln[0] == 'warn' for ln in arb.logger.lines) is want


def test_localize_launch_has_no_default_map_and_no_drivers_by_default():
    desc = load('m4_localize.launch.py').generate_launch_description()
    args = declared(desc)
    assert 'map' in args and args['map'] is None         # no default: launch refuses to start without map:=
    assert args['robot'] == 'false'
    assert (args['start_x'], args['start_y'], args['start_yaw']) == ('0.0', '0.0', '0.0')
    map_arg = [a for a in parts(desc, 'DeclareLaunchArgument') if a.args[0] == 'map'][0]
    assert 'map:=' in map_arg.kw['description']          # the error line shows how to give it
    inc = parts(desc, 'IncludeLaunchDescription')
    assert len(inc) == 1
    cond = inc[0].kw['condition']
    assert type(cond).__name__ == 'IfCondition' and cond.args[0].args == ('robot',)   # drivers only with robot:=true
    assert dict(inc[0].kw['launch_arguments']) == {'sim': 'false'}


def test_localize_launch_checks_the_map_file_before_anything_starts(tmp_path):
    mod = load('m4_localize.launch.py')
    desc = mod.generate_launch_description()
    kinds = [type(e).__name__ for e in desc.args[0]]
    # the map check comes before the drivers, and no node is started outside of it
    assert kinds.index('OpaqueFunction') < kinds.index('IncludeLaunchDescription')
    assert 'Node' not in kinds and 'TimerAction' not in kinds
    check = parts(desc, 'OpaqueFunction')[0].kw['function']
    context = {'map': str(tmp_path / 'vn_nowhere.yaml'), 'start_x': '0.0', 'start_y': '0.0', 'start_yaw': '0.0',
               'amcl_params': 'amcl.yaml'}
    with pytest.raises(RuntimeError, match='map file not found: .*vn_nowhere.yaml'):
        check(context)
    good = tmp_path / 'vn_home.yaml'
    good.write_text('image: vn_home.pgm\nresolution: 0.05\n')
    # the yaml alone is not a map: the picture it names must be there too
    with pytest.raises(RuntimeError, match='map picture not found: .*vn_home.pgm'):
        check({**context, 'map': str(good)})
    (tmp_path / 'vn_home.pgm').write_bytes(b'P5 1 1 255 \xfe')
    empty = tmp_path / 'vn_empty.yaml'
    empty.write_text('resolution: 0.05\n')
    with pytest.raises(RuntimeError, match='no "image:" line'):
        check({**context, 'map': str(empty)})
    out = check({**context, 'map': str(good)})
    timers = [a for a in out if type(a).__name__ == 'TimerAction']
    assert len(timers) == 1
    nodes = {n.kw['name']: n for n in timers[0].kw['actions']}
    assert sorted(nodes) == ['amcl', 'lifecycle_manager_localization', 'map_server']
    assert nodes['map_server'].kw['parameters'] == [{'yaml_filename': str(good)}]
    assert any(type(a).__name__ == 'LogInfo' and str(good) in a.kw['msg'] for a in out)
