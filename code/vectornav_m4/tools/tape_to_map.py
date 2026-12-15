"""Tape numbers to map coordinates, for LOC-01, OBS-02 and LOW-02. The same rule as vn_finish_tape.sh.

    python3 tools/tape_to_map.py AHEAD LEFT [AHEAD LEFT ...]
    python3 tools/tape_to_map.py 3.20 -0.80                  3.20 m ahead of START, 0.80 m to the RIGHT
    python3 tools/tape_to_map.py 2.0 0.5 --compare 1.93,0.47 also: how far a logged point is from it
    python3 tools/tape_to_map.py 1.0 0.3 --origin 4.20,-1.10,90   from another taped origin and direction

Measured from the START mark (the middle between the two rear wheel tapes):
  AHEAD = metres along the way the robot faced on START.
  LEFT  = metres to the robot's left. Write a minus for the right.
START is the robot's pose on START: where mapping began (0, 0, 0), or the spot kept by vn_start_here.sh
(~/m4_logs/vn_start_pose.txt), or --start X,Y,DEG. The START mark lies rear_axle_x_m (from m4_params.yaml)
from it, along its heading. --origin X,Y,DEG gives the taped origin itself on the map and the way AHEAD
points (no rear wheel offset then), for example a mark measured earlier. Only reads files.
"""
import argparse
import math
import os
import re
import sys

PARAMS = os.environ.get('VN_PARAMS', '/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml')
VALUE_OPTS = ('--start', '--origin', '--compare', '--rear', '--params', '--logs')


def triple(text, n=3):
    try:
        v = [float(s) for s in text.split(',')]
    except ValueError:
        v = []
    if len(v) != n:
        raise argparse.ArgumentTypeError('give %d numbers with commas, like %s' % (n, ','.join(['0.0'] * n)))
    return v


def pair(text):
    return triple(text, 2)


def kept_start(logs):
    """START from vn_start_pose.txt ('x y heading_deg'), or None."""
    try:
        v = open(os.path.join(os.path.expanduser(logs), 'vn_start_pose.txt')).read().split()
        return float(v[0]), float(v[1]), float(v[2])
    except (OSError, ValueError, IndexError):
        return None


def rear_axle(params):
    try:
        m = re.search(r'^[ \t]*rear_axle_x_m:[ \t]*([-+0-9.eE]+)', open(params).read(), re.M)
    except OSError:
        m = None
    return (float(m.group(1)), 'from %s' % params) if m else (-0.085, 'the package default')


def to_map(ahead, left, origin):
    """origin = (x, y, heading_deg) of the taped origin on the map -> (x, y) of the taped point."""
    c, s = math.cos(math.radians(origin[2])), math.sin(math.radians(origin[2]))
    return origin[0] + ahead * c - left * s, origin[1] + ahead * s + left * c


def start_mark(start, rear):
    """The START mark (rear wheel centres) on the map, from the robot's START pose and rear_axle_x_m."""
    c, s = math.cos(math.radians(start[2])), math.sin(math.radians(start[2]))
    return start[0] + rear * c, start[1] + rear * s, start[2]


def fix_argv(argv):
    # "--start -0.085,0,0" would be taken for an option: join it as "--start=-0.085,0,0"
    out, i = [], 0
    while i < len(argv):
        if argv[i] in VALUE_OPTS and i + 1 < len(argv):
            out.append('%s=%s' % (argv[i], argv[i + 1]))
            i += 2
        else:
            out.append(argv[i])
            i += 1
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('numbers', nargs='+', type=float, help='AHEAD LEFT pairs in metres')
    ap.add_argument('--start', type=triple, help="the robot's START pose X,Y,DEG on the map")
    ap.add_argument('--origin', type=triple, help='the taped origin itself X,Y,DEG on the map')
    ap.add_argument('--compare', type=pair, action='append', default=[], help='a map point X,Y to compare with')
    ap.add_argument('--rear', type=float, help='rear_axle_x_m (default: from the settings file)')
    ap.add_argument('--params', default=PARAMS)
    ap.add_argument('--logs', default=os.environ.get('VN_LOGS', '~/m4_logs'))
    a = ap.parse_args(fix_argv(sys.argv[1:] if argv is None else argv))
    if len(a.numbers) % 2:
        ap.error('give the numbers in pairs: AHEAD LEFT')
    if a.origin:
        origin = tuple(a.origin)
        print('origin    x %+.3f, y %+.3f, AHEAD points to %+.1f deg (typed)' % origin)
    else:
        if a.start:
            start, where = tuple(a.start), 'typed'
        else:
            start = kept_start(a.logs)
            start, where = (start, 'kept by vn_start_here.sh') if start else ((0.0, 0.0, 0.0), 'where mapping began')
        rear, rwhere = (a.rear, 'typed') if a.rear is not None else rear_axle(a.params)
        origin = start_mark(start, rear)
        print('START     robot at x %+.3f, y %+.3f, heading %+.1f deg (%s)' % (start + (where,)))
        print('mark      rear wheel centres at x %+.3f, y %+.3f (rear_axle_x_m %.3f, %s)'
              % (origin[0], origin[1], rear, rwhere))
    out = []
    for i in range(0, len(a.numbers), 2):
        ahead, left = a.numbers[i], a.numbers[i + 1]
        x, y = to_map(ahead, left, origin)
        out.append((x, y))
        print('tape      %.2f ahead, %.2f left  ->  map x %+.3f, y %+.3f' % (ahead, left, x, y))
        for cx, cy in a.compare:
            print('          %+.3f, %+.3f is %.3f m from it' % (cx, cy, math.hypot(cx - x, cy - y)))
    return out


if __name__ == '__main__':
    main()
