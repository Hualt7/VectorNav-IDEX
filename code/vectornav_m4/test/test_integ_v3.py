"""v3 merge checks: the shared topic names match between the nodes, every new setting has one commented yaml
line, and plan_map.py takes a negative start after a space (18 Nov correction 3)."""
import dataclasses
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, 'tools'))

import plan_map  # noqa: E402
from vectornav_m4.params import Params  # noqa: E402

SRC = os.path.join(PKG, 'vectornav_m4')


def topics(kind):
    """{topic: [files]} of every literal /vn/ topic a node publishes ('publisher') or reads ('subscription')."""
    out = {}
    for f in sorted(os.listdir(SRC)):
        if f.endswith('.py'):
            text = open(os.path.join(SRC, f)).read()
            for t in re.findall(r"create_%s\(\w+, '(/vn/[a-z_/]+)'" % kind, text):
                out.setdefault(t, []).append(f)
    return out


def test_the_new_flags_have_one_sender_and_the_arbiter_reads_them():
    pub, sub = topics('publisher'), topics('subscription')
    for t, sender in (('/vn/low_stop', 'low_node.py'), ('/vn/low_near', 'low_node.py'),
                      ('/vn/camera_near', 'camera_guard_node.py'), ('/vn/watch_near', 'lidar_watch_node.py')):
        assert pub.get(t) == [sender], t
        assert 'arbiter_node.py' in sub.get(t, []), t
    assert pub['/vn/low_status'] == ['low_node.py']
    assert 'planner_node.py' in sub['/vn/camera_stop'] and 'arbiter_node.py' in sub['/vn/camera_stop']
    low_node_src = open(os.path.join(SRC, 'low_node.py')).read()
    for t in ('/vn/low/left', '/vn/low/centre', '/vn/low/right'):
        assert "'%s'" % t in low_node_src


def test_every_setting_has_one_commented_yaml_line():
    text = open(os.path.join(PKG, 'config', 'm4_params.yaml')).read()
    cfg = yaml.safe_load(text)['/**']['ros__parameters']
    for f in dataclasses.fields(Params):
        lines = [ln for ln in text.splitlines() if re.match(r'\s*%s:' % f.name, ln)]
        if f.name.startswith(('low_', 'cruise_', 'cam_slow', 'cam_retry', 'watch_slow', 'near_timeout', 'accel_',
                              'loc_fit')):
            assert len(lines) == 1 and '#' in lines[0], f.name
            assert cfg[f.name] == (0.25 if f.name == 'cruise_mps' else f.default), f.name
    assert 'low_ahead_m' not in cfg and not hasattr(Params(), 'low_ahead_m')      # 18 Nov correction 2: low_x_m only
    assert cfg['low_x_m'] == 0.199 and cfg['body_front_m'] == 0.195


def test_plan_map_takes_a_negative_start_after_a_space():
    a = plan_map.parse(['m.yaml', '--start', '-0.085,0,0', '--goal', '-1.0,2.0,90', '--goal', '3,4,0'])
    assert a.start == '-0.085,0,0' and a.goal == ['-1.0,2.0,90', '3,4,0']
    assert plan_map.parse(['m.yaml', '--start=-0.085,0,0', '--goal=1,2,0']).start == '-0.085,0,0'
