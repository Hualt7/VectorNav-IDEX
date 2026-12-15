#!/usr/bin/env bash
# vn_add_settings.sh : bring the robot's own m4_params.yaml up to a new package version.
#
#   bash ~/vn_scripts/vn_add_settings.sh NEW_PACKAGE_YAML_OR_ZIP [ROBOT_YAML]
#   bash ~/vn_scripts/vn_add_settings.sh ~/shared/vectornav_m4_v3.zip
#   bash ~/vn_scripts/vn_add_settings.sh ~/vectornav_m4_v3/config/m4_params.yaml ~/my_params.yaml
# v3.2: the same call with the v3.2 zip adds the low mark settings (low_mark_max_m, low_wall_match_m, ...).
#
# ROBOT_YAML is the robot's own file (default: the one in ~/ros2_ws/src/vectornav_m4/config).
# 1. Every setting under ros__parameters that the package file has and the robot's file has not is added
#    at the end of the robot's settings, as the package writes it (with its comment).
# 2. A short fixed list of deliberate changes to old settings, each only when the robot still has the
#    old value: cam_image_timeout_s 1.0 -> 2.5 (audit finding a).
# Every other line of the robot's file stays as it is: no value is changed, nothing is removed.
# The robot's file is copied first (.bak_<date>). Safe to run twice: the second time adds nothing.
# A robot file that is word for word the package file is refused: the robot's own file was left in the
# old package folder (run sheet step 1.4 moves it to ~/vectornav_m4_old_*). Copy it back first.
# It only writes this one file. It never moves the robot.
set -u
PKG="${1:-}"
ROBOT="${2:-${VN_PARAMS:-/home/ubuntu/ros2_ws/src/vectornav_m4/config/m4_params.yaml}}"

if [ -z "$PKG" ] || [ $# -gt 2 ]; then
  echo "NOTHING DONE. Give the new package's settings file, or the package zip. Example:"
  echo "  bash ~/vn_scripts/vn_add_settings.sh ~/shared/vectornav_m4_v3.zip"; exit 1
fi
if [ ! -f "$PKG" ]; then echo "NOTHING DONE. Not found: $PKG"; exit 1; fi
if [ ! -f "$ROBOT" ]; then echo "NOTHING DONE. The robot's settings file is not found: $ROBOT"; exit 1; fi
if [ "$(readlink -f "$PKG")" = "$(readlink -f "$ROBOT")" ]; then
  echo "NOTHING DONE. These are the same file: $ROBOT"
  echo "Give the NEW package's file (or its zip) first, the robot's own file second."; exit 1
fi
BAK="$ROBOT.bak_$(date +%Y%m%d_%H%M%S)"
[ -e "$BAK" ] && BAK="$BAK.$$"

python3 - "$PKG" "$ROBOT" "$BAK" <<'PY'
import glob, os, re, shutil, sys, time, zipfile
pkg, robot, bak = sys.argv[1:4]
# deliberate changes to existing settings: name, old value, new value, why. Only made when the robot has the old value.
CHANGES = [('cam_image_timeout_s', 1.0, 2.5, 'audit finding (a): a camera pause over 1 s held the camera stop')]
# settings to raise by hand on the day the low sensor mount is fitted (the lens is then 0.052 m behind the front)
REMIND = {'cam_stop_m': 'it is measured from the camera lens. The day the mount is fitted raise it by 0.052 m '
                        '(lens to the sensor cans), for example 0.15 to about 0.20. This script does not change it.',
          'cam_release_m': 'raise it by the same 0.052 m (0.20 to about 0.25). This script does not change it.',
          # v3.2: the marks and the new route only run with "full"
          'low_mode': 'from v3.2 "full" also marks a new low obstacle, backs up and plans a new route (test LOW-02). '
                      '"stop" only stops. This script does not change it. After a change of low_mode start the '
                      'low sensor tab again too (Ctrl+C there, then vn_low_start.sh): it reads low_mode only when '
                      'it starts, and TAB 3 takes no goal while the two differ.'}
KEY = re.compile(r'^(\s+)([A-Za-z_][A-Za-z0-9_.]*)\s*:(\s|$)')


def read(path):
    if path.endswith('.zip'):
        with zipfile.ZipFile(path) as z:
            names = sorted((n for n in z.namelist() if n.endswith('config/m4_params.yaml')), key=len)
            if not names:
                sys.exit('NOTHING DONE. No config/m4_params.yaml inside %s' % path)
            return z.read(names[0]).decode('utf-8').split('\n')
    return open(path).read().split('\n')


def block(lines):
    """(first, end, indent, {key: (first line, last line)}) of the ros__parameters block."""
    top = next((i for i, ln in enumerate(lines) if re.match(r'^\s*ros__parameters:\s*(#.*)?$', ln)), None)
    if top is None:
        return None
    base = len(lines[top]) - len(lines[top].lstrip())
    end, indent, keys = len(lines), None, {}
    for i in range(top + 1, len(lines)):
        ln = lines[i]
        if not ln.strip() or ln.lstrip().startswith('#'):
            continue
        ind = len(ln) - len(ln.lstrip())
        if ind <= base:
            end = i
            break
        if indent is None:
            indent = ind
        m = KEY.match(ln)
        if ind == indent and m:
            keys[m.group(2)] = [i, i]
            last = m.group(2)
        elif ind > indent and keys:
            keys[last][1] = i               # a value written over more lines
    return top, end, indent or base + 2, keys


p_lines, r_lines = read(pkg), read(robot)
if [ln.rstrip() for ln in p_lines] == [ln.rstrip() for ln in r_lines]:
    print('NOTHING DONE. The robot file %s is word for word the package file:' % robot)
    print('it is the new package copy, not the robot\'s own settings (its axle, goals and camera numbers).')
    old = sorted(glob.glob(os.path.expanduser('~/vectornav_m4_old_*/config/m4_params.yaml')), key=os.path.getmtime)
    if old:
        print('The robot\'s own file is probably the newest of these (the old package folders):')
        for f in old[-3:]:
            print('  %s  (%s)' % (f, time.strftime('%Y-%m-%d %H:%M', time.localtime(os.path.getmtime(f)))))
        print('Copy it back, then run this script again:')
        print('  cp %s %s' % (old[-1], robot))
    else:
        print('Copy the robot\'s own m4_params.yaml back to %s, then run this script again.' % robot)
    sys.exit(1)
p, r = block(p_lines), block(r_lines)
if p is None:
    sys.exit('NOTHING DONE. No ros__parameters in the package file %s' % pkg)
if r is None:
    sys.exit('NOTHING DONE. No ros__parameters in the robot file %s' % robot)
print('package %s (%d settings)' % (pkg, len(p[3])))
print('robot   %s (%d settings)' % (robot, len(r[3])))
missing = [k for k in sorted(p[3], key=lambda k: p[3][k][0]) if k not in r[3]]
add = []
for k in missing:
    a, b = p[3][k]
    for ln in p_lines[a:b + 1]:
        ind = len(ln) - len(ln.lstrip())
        add.append(' ' * (r[2] + ind - p[2]) + ln.strip())
changed = []
for name, old, new, why in CHANGES:
    if name not in r[3]:
        continue
    i = r[3][name][0]
    m = re.match(r'^(\s*%s\s*:\s*)([-+0-9.eE]+)(.*)$' % re.escape(name), r_lines[i])
    try:
        now = float(m.group(2)) if m else None
    except ValueError:
        now = None
    if now is not None and abs(now - old) < 1e-9:
        r_lines[i] = '%s%s%s' % (m.group(1), new, m.group(3))
        changed.append('changed %s %s -> %s   (%s)' % (name, m.group(2), new, why))
    elif now is not None and abs(now - new) < 1e-9:
        print('ok      %s is already %s' % (name, m.group(2)))
    else:
        print('kept    %s %s: not the old %s, so it was set on purpose. Not changed.'
              % (name, m.group(2) if m else '?', old))
if add or changed:
    shutil.copy2(robot, bak)
    print('backup  %s' % bak)
    end = r[1]
    while end > r[0] + 1 and not r_lines[end - 1].strip():
        end -= 1                            # after the last setting, before blank lines
    if add:
        head = ' ' * r[2] + '# added by vn_add_settings.sh on %s from %s' % (time.strftime('%Y-%m-%d %H:%M'),
                                                                           os.path.basename(pkg))
        r_lines[end:end] = [head] + add
    open(robot, 'w').write('\n'.join(r_lines))
for ln in add:
    if KEY.match(ln):
        print('added   %s' % ln.strip())
for ln in changed:
    print(ln)
for name, text in REMIND.items():
    if name in r[3]:
        m = re.match(r'^\s*%s\s*:\s*(\S+)' % re.escape(name), r_lines[r[3][name][0]])
        print('REMIND  %s is %s here: %s' % (name, m.group(1) if m else '?', text))
n_add = sum(1 for ln in add if KEY.match(ln))
if add or changed:
    print('DONE    %d added, %d changed. Every other line of the robot file is as it was.' % (n_add, len(changed)))
else:
    print('NOTHING TO ADD. The robot file already has every setting of the package. Nothing was written.')
PY
