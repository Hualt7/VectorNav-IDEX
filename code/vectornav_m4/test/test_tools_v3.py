"""v3 test tools on small made-up logs, and on the logs of a fake-world run: track_check.py (PTH-03),
run_summary.py (OBS-01, REQ-01), tape_to_map.py (LOC-01, OBS-02, LOW-02)."""
import csv
import math
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
TOOLS = os.path.join(PKG, 'tools')
sys.path.insert(0, HERE)
sys.path.insert(0, PKG)
sys.path.insert(0, TOOLS)

import run_logs  # noqa: E402
import run_summary  # noqa: E402
import tape_to_map  # noqa: E402
import track_check  # noqa: E402

ARB_HEAD = ['t', 'x', 'y', 'yaw', 'state', 'v_in', 'wz_in', 'v_out', 'wz_out', 'why',
            'cam_stop', 'rear_ok', 'watch_ok', 'state_ok', 'pose_age_s']
PLAN_HEAD = ['t', 'kind', 'a', 'b', 'c', 'd', 'e']


def write(path, head, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def arb_row(t, x, y, state='DRIVING', why='follow', yaw=0.0):
    return [round(t, 3), x, y, yaw, state, 0.15, 0.0, 0.15 if why == 'follow' else 0.0, 0.0, why, 0, 1, 1, 1, 0.05]


def path_rows(pts):
    return [['%.3f' % x, '%.3f' % y, '%.4f' % yaw, '%.3f' % k] for x, y, yaw, k in pts]


def make_track_run(d):
    """Path 1: straight along y 0 from x 0 to 5. Path 2 (from t 10): a left arc of radius 0.45, then straight.
    Driving rows: 40 on path 1 (36 on it, 4 at 0.10 m off), 20 on path 2 (all on it).
    Left out: back up rows far away, rows held by the camera, rows with no pose."""
    p1 = [(0.05 * i, 0.0, 0.0, 0.0) for i in range(101)]
    p2 = [(1.0 + 0.45 * math.sin(a), 0.45 - 0.45 * math.cos(a), a, 1 / 0.45)
          for a in [i * 0.05 for i in range(32)]]
    p2 += [(p2[-1][0] - 0.05 * i * math.sin(0), p2[-1][1] + 0.05 * i, math.pi / 2, 0.0) for i in range(1, 20)]
    write(str(d / 'run_20261118_101500_path1.csv'), ['x', 'y', 'yaw', 'kappa'], path_rows(p1))
    write(str(d / 'run_20261118_101500_path2.csv'), ['x', 'y', 'yaw', 'kappa'], path_rows(p2))
    write(str(d / 'run_20261118_101500_planner.csv'), PLAN_HEAD, [
        [0.0, 'goal', 'G1', 3.0, 3.0, 90.0, 10.0],
        [0.0, 'plan', 0.0, 'ok', 0.1, 300, 5.0],
        [0.1, 'state', 0.1, 'PLANNING', 'DRIVING', 'path 1, 5.00 m'],
        [9.9, 'state', 9.9, 'DRIVING', 'REPLANNING', 'off path'],
        [10.0, 'plan', 10.0, 'ok', 0.1, 300, 2.0],
        [10.0, 'state', 10.0, 'REPLANNING', 'DRIVING', 'path 2, 2.00 m']])
    rows = []
    for i in range(40):
        rows.append(arb_row(0.2 + 0.2 * i, 0.1 * i, 0.10 if i % 10 == 5 else 0.01))
    rows.append(arb_row(8.5, 2.0, 2.0, state='BACKING_UP'))       # far off: back up rows do not count
    rows.append(arb_row(8.6, 2.0, 2.0, why='camera'))             # held: not a driving row
    rows.append(arb_row(8.7, '', '', why='follow'))               # no pose
    for i in range(20):
        x, y = p2[i][0], p2[i][1] + 0.02                             # 0.02 m beside path 2
        rows.append(arb_row(10.1 + 0.2 * i, round(x, 3), round(y, 3)))
    write(str(d / 'run_20261118_101501_arbiter.csv'), ARB_HEAD, rows)    # its own stamp, a second later


def test_track_check_counts_driving_rows_against_the_path_of_their_time(tmp_path):
    make_track_run(tmp_path)
    run = run_logs.find_run(None, str(tmp_path))
    assert run['arbiter'].endswith('101501_arbiter.csv') and len(run['paths']) == 2
    c = track_check.check(run, 0.08)
    assert c['rows'] == 60 and c['within'] == 56 and c['share'] == pytest.approx(56 / 60)
    assert c['max_m'] == pytest.approx(0.10, abs=1e-3)
    assert c['left_r'] == pytest.approx(0.45, abs=1e-3) and math.isinf(c['right_r'])
    assert c['off_path_replans'] == 1 and c['timed']


def test_track_check_without_planner_times_uses_the_nearest_path(tmp_path):
    make_track_run(tmp_path)
    os.remove(str(tmp_path / 'run_20261118_101500_planner.csv'))
    run = {'arbiter': str(tmp_path / 'run_20261118_101501_arbiter.csv'), 'planner': None,
           'paths': [str(tmp_path / ('run_20261118_101500_path%d.csv' % k)) for k in (1, 2)]}
    c = track_check.check(run, 0.08)
    assert c['rows'] == 60 and not c['timed'] and c['within'] == 56


def test_track_check_prints_the_pth03_line(tmp_path, capsys):
    make_track_run(tmp_path)
    track_check.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert 'tightest planned: left 0.45 m, right no turn' in out
    assert 'RESULT    93.3 % within 0.08 m (PTH-03 needs 95 %), 1 off path replans' in out


def make_summary_run(d):
    """Goal G1 at t 100, a LiDAR replan at 110, a camera stop 120 to 122, a low stop 130 to 131,
    ARRIVED at 160, rest at (5.03, 1.96). Then goal G2 at 170 that ends in NO_PATH at 185."""
    write(str(d / 'run_20261118_120000_planner.csv'), PLAN_HEAD, [
        [95.0, 'goal_dropped', 'G1', 'the planner started less than 5 s ago'],
        [100.0, 'goal', 'G1', 5.0, 2.0, 0.0, 10.0],
        [100.1, 'plan', 100.1, 'ok', 0.1, 300, 6.0],
        [100.1, 'state', 100.1, 'PLANNING', 'DRIVING', 'path 1, 6.00 m'],
        [110.0, 'replan_request', 'lidar', 0.85],
        [110.0, 'state', 110.0, 'DRIVING', 'REPLANNING', 'lidar'],
        [110.5, 'plan', 110.5, 'ok', 0.2, 400, 5.5],
        [110.5, 'state', 110.5, 'REPLANNING', 'DRIVING', 'path 2, 5.50 m'],
        [112.0, 'replan_request', 'lidar', 0.70],
        [160.0, 'state', 160.0, 'DRIVING', 'ARRIVED', 'goal reached'],
        [170.0, 'goal', 'G2', 1.0, 1.0, 0.0, 180.0],
        [170.2, 'plan', 170.2, 'no_path', 3.0, 9000, 0.0],
        [170.2, 'state', 170.2, 'PLANNING', 'NO_PATH_RETRY', 'no_path'],
        [185.0, 'state', 185.0, 'NO_PATH_RETRY', 'NO_PATH', 'no path after waiting']])
    rows = []
    t = 100.0
    while t < 190.0:
        if t < 160.0:
            why = 'camera' if 120.0 <= t < 122.0 else 'low' if 130.0 <= t < 131.0 else 'follow'
            rows.append(arb_row(t, 1.0, 2.0, why=why))
        elif t < 170.0:
            x = 5.03 if t >= 160.5 else 4.99                # rolls 4 cm after the stop
            rows.append(arb_row(t, x, 1.96, state='ARRIVED', why='state', yaw=math.radians(4.0)))
        else:
            rows.append(arb_row(t, 5.03, 1.96, state='NO_PATH_RETRY', why='state'))
        t = round(t + 0.05, 3)
    write(str(d / 'run_20261118_120000_arbiter.csv'), ARB_HEAD, rows)
    write(str(d / 'run_20261118_120000_lidar_watch.csv'), ['t', 'event', 'n_points', 'nearest_m', 'x', 'y'],
          [[110.0, 'blocked', 6, 0.85, 3.21, 2.04]])


def test_run_summary_numbers_for_each_goal(tmp_path):
    make_summary_run(tmp_path)
    res = run_summary.summarise(run_logs.find_run(str(tmp_path / 'run_20261118_120000'), None))
    assert [r['name'] for r in res] == ['G1', 'G2']
    g1, g2 = res
    assert g1['end'] == 'ARRIVED' and g1['time_s'] == pytest.approx(60.0)
    assert g1['error_m'] == pytest.approx(math.hypot(0.03, 0.04), abs=1e-6)
    assert g1['heading_err_deg'] == pytest.approx(4.0, abs=0.1) and g1['tol_deg'] == 10.0
    assert g1['paths'] == 2 and g1['replans'] == [('lidar', 10.0)]
    assert g1['requests'][0] == ('lidar', 0.85, 10.0) and len(g1['requests']) == 2
    whys = [(w, round(s, 2), round(d, 2)) for w, s, d in g1['stops']]
    assert whys == [('camera', 20.0, 2.0), ('low', 30.0, 1.0)]
    assert g1['lidar_blocked'][0] == (10.0, 0.85, 3.21, 2.04)
    assert g2['end'] == 'NO_PATH' and g2['time_s'] == pytest.approx(15.0) and g2['error_m'] is None
    assert g2['failed_plans'] == [('no_path', pytest.approx(0.2))] and g2['stops'] == []


def test_run_summary_prints_one_result_line_per_goal(tmp_path, capsys):
    make_summary_run(tmp_path)
    run_summary.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert 'stops     camera 1 times, 2.0 s in all, low 1 times, 1.0 s in all' in out
    assert 'First: lidar at 10.0 s, 0.85 m ahead of the rear wheels' in out
    assert 'RESULT    G1 ARRIVED in 60.0 s, goal error 0.05 m, replans 1, stops 2' in out
    assert 'RESULT    G2 NO_PATH in 15.0 s, goal error no error (not arrived), replans 0, stops 0' in out


def test_run_logs_finds_the_newest_run_and_neighbours(tmp_path):
    make_track_run(tmp_path)
    make_summary_run(tmp_path)
    os.utime(str(tmp_path / 'run_20261118_101500_planner.csv'), (1, 1))     # older file
    run = run_logs.find_run(None, str(tmp_path))
    assert run['planner'].endswith('120000_planner.csv') and run['arbiter'].endswith('120000_arbiter.csv')
    assert run['lidar_watch'].endswith('120000_lidar_watch.csv') and run['camera'] is None
    run = run_logs.find_run(str(tmp_path / 'run_20261118_101501_arbiter.csv'), None)
    assert run['planner'].endswith('101500_planner.csv')
    run = run_logs.find_run('run_20261118_1015', str(tmp_path))         # a bare start of the names
    assert run['planner'].endswith('101500_planner.csv') and run['arbiter'].endswith('101501_arbiter.csv')


# the tools on the logs of our real nodes in the fake world (catches a changed column name)

def test_tools_read_the_logs_of_a_fake_world_run(tmp_path, capsys):
    from fake_world import P, World, sim_nav
    w = World(tmp_path, hidden_tall=sim_nav.SCENARIOS['B_tall_block']['hidden_tall'])
    w.run_to(P.goal_hold_s + 0.5)
    w.go()
    w.run(200.0, until=lambda: w.state() in ('ARRIVED', 'NO_PATH'))
    w.run(1.0)
    w.close()
    run = run_logs.find_run(None, str(tmp_path))
    res = run_summary.summarise(run)
    assert len(res) == 1 and res[0]['end'] == 'ARRIVED' and res[0]['paths'] >= 2
    assert res[0]['requests'][0][0] == 'lidar' and res[0]['lidar_blocked']
    assert res[0]['error_m'] == pytest.approx(w.goal_error(), abs=0.03)
    c = track_check.check(run)
    assert c['rows'] > 500 and c['share'] > 0.95 and c['left_r'] >= P.plan_radius_m - 1e-3
    run_summary.main(['--logs', str(tmp_path)])
    track_check.main(['--logs', str(tmp_path)])
    out = capsys.readouterr().out
    assert 'RESULT    FINISH ARRIVED' in out and 'PTH-03 needs 95 %' in out


# tape numbers

def test_tape_to_map_uses_the_rule_of_vn_finish_tape(tmp_path):
    params = tmp_path / 'm4_params.yaml'
    params.write_text('/**:\n  ros__parameters:\n    goals: "FINISH:0.0,0.0,0"\n    rear_axle_x_m: -0.020\n')
    logs = tmp_path / 'logs'
    logs.mkdir()
    (logs / 'vn_start_pose.txt').write_text('1.000 2.000 90.0\n')
    env = dict(os.environ, VN_PARAMS=str(params), VN_LOGS=str(logs))
    sh = subprocess.run(['bash', os.path.join(PKG, 'scripts', 'vn_finish_tape.sh'), '3.20', '-0.80'],
                        env=env, capture_output=True, text=True)
    assert sh.returncode == 0, sh.stdout + sh.stderr
    fx, fy = [float(v) for v in params.read_text().split('FINISH:')[1].split(',')[:2]]
    out = tape_to_map.main(['3.20', '-0.80', '--params', str(params), '--logs', str(logs)])
    assert out[0] == pytest.approx((fx, fy), abs=0.006)        # the script rounds to 1 cm
    # by hand: the mark is 0.02 m behind (1, 2) facing +y; 3.2 ahead is +y, 0.8 right is +x
    assert out[0] == pytest.approx((1.0 + 0.8, 2.0 - 0.02 + 3.2), abs=1e-9)


def test_tape_to_map_start_origin_and_negative_numbers(capsys):
    out = tape_to_map.main(['1.0', '-0.5', '2', '0', '--start', '-0.085,0,0', '--rear', '-0.085',
                            '--compare', '0.80,-0.45'])
    assert out[0] == pytest.approx((-0.17 + 1.0, -0.5)) and out[1] == pytest.approx((-0.17 + 2.0, 0.0))
    assert 'is 0.058 m from it' in capsys.readouterr().out
    out = tape_to_map.main(['1.0', '0.3', '--origin', '4.20,-1.10,90'])
    assert out[0] == pytest.approx((4.2 - 0.3, -1.1 + 1.0))
    with pytest.raises(SystemExit):
        tape_to_map.main(['1.0'])                              # numbers come in pairs
