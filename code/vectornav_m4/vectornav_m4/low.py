"""Low obstacle sensors (three HC-SR04 on the Arduino): read their lines, decide the stop and near flags. No ROS.

A line from the Arduino is "mmL,mmC,mmR": mm, 0 = no echo, -1 = dead wire. Lines starting with # are comments.
Anything stale, missing or broken = stop.

v3.2 (low_mode full): which readings are a mapped wall and which a new obstacle, and where a mark goes
(WallMap, wall_match, mark_points, Marker). The stop never uses any of that: it needs no map and no pose.
"""
import math
import re

import numpy as np

NAMES = ('left', 'centre', 'right')
FRAMES = ('low_left', 'low_centre', 'low_right')
PHASE2_STATES = ('APPROACH', 'FIND_DOT', 'PASSAGE')    # only the centre sensor may stop the robot here
MODES = ('off', 'stop', 'full')
MAX_MM = 5000           # an HC-SR04 never sends more: a bigger number is a broken line
MAX_LINE = 200          # longer than this without an end = garbage
CENTRE = (1,)
ALL = (0, 1, 2)
LOST = ('no_echo', 'fault', 'out')      # classes of a reading that gave no range
MARK_STATE = 'DRIVING'  # marks and replan requests only go out while the planner drives a path
RESEND_S = 1.0          # while the stop holds they are sent again this often (the planner only acts on a new cell)
_NUM = re.compile(r'\s*(-?[0-9]{1,6})\s*', re.ASCII)


def parse_line(line):
    """'212,0,-1' -> (212, 0, -1). None for a comment, an empty line or anything broken."""
    if isinstance(line, bytes):
        line = line.decode('ascii', 'replace')
    line = line.strip()
    if not line or line.startswith('#') or len(line) > MAX_LINE:
        return None
    parts = line.split(',')
    if len(parts) != 3:
        return None
    out = []
    for part in parts:
        m = _NUM.fullmatch(part)
        if m is None:
            return None
        v = int(m.group(1))
        if v < -1 or v > MAX_MM:
            return None
        out.append(v)
    return tuple(out)


def to_range(mm):
    """Value for sensor_msgs/Range: no echo is +inf (never 0), a dead wire is NaN, else metres."""
    if mm == 0:
        return math.inf
    if mm < 0:
        return math.nan
    return mm / 1000.0


def mode_of(text):
    """low_mode setting -> 'off', 'stop' or 'full', and a warning ('' if none).
    A yaml off without quotes arrives as False. A typing mistake gives 'stop': the sensors were meant to be used."""
    t = str(text).strip().lower()
    if t in MODES:
        return t, ''
    if t == 'false':        # the same words as arbiter.LOW_OFF, so the node and the arbiter agree
        return 'off', ''
    return 'stop', 'low_mode %r is not off, stop or full: using stop' % (text,)


def sensor_poses(p):
    """[(frame, x, y, z, (qx, qy, qz, qw))] of the three sensor faces in base_footprint. No yaw.
    x is low_x_m: base_footprint is tied to the LiDAR, so it does not move with rear_axle_x_m (18 Nov correction 2).
    In ROS a positive pitch turns +X down, so a sensor tilted up has a negative pitch."""
    pitch = -math.radians(p.low_pitch_deg)
    q = (0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0))
    return [(f, p.low_x_m, y, p.low_z_m, q) for f, y in zip(FRAMES, (p.low_y_m, 0.0, -p.low_y_m))]


def goal_block(status):
    """'' when a goal may be taken, else why not. status: the last /vn/low_status text.
    No goal before each sensor gave a real reading (self test), nor while there is no data or a fault:
    a goal kept waiting would start the robot by itself the moment someone fixes it in front of the robot."""
    s = str(status or '').strip()
    if s.startswith(('no data', 'self test', 'fault')):
        return 'the low sensors are not ready (%s)' % s
    return ''


def no_wall(name, r):
    """The wall check when there is none (low_mode off or stop, no map, no pose): no reading is judged."""
    return False


class WallMap:
    """The walls of the saved map, for the wall check only. No distance transform: it is ready at once."""

    def __init__(self, width, height, res, origin_x, origin_y, data, p):
        self.w, self.h, self.res = int(width), int(height), float(res)
        self.ox, self.oy = float(origin_x), float(origin_y)
        # the same rule as the planner's wall_occ: occupied cells only, unknown cells are no wall
        self.wall_occ = np.asarray(data, dtype=np.int16).reshape(self.h, self.w) >= p.occupied_thresh

    def same(self, other):
        """The same size, cell size, origin and walls as another WallMap."""
        return ((self.w, self.h) == (other.w, other.h)
                and all(abs(a - b) < 1e-9 for a, b in ((self.res, other.res), (self.ox, other.ox), (self.oy, other.oy)))
                and bool(np.array_equal(self.wall_occ, other.wall_occ)))


def sensor_xy(base, p):
    """[(x, y)] of the left, centre and right sensor face on the map. base: base_footprint (x, y, yaw) on the map.
    The beams look along yaw. The 3 deg tilt shortens a range by 0.1 %, that is left out."""
    x, y, yaw = base
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + p.low_x_m * c - side * s, y + p.low_x_m * s + side * c) for side in (p.low_y_m, 0.0, -p.low_y_m)]


def wall_match(wm, sx, sy, yaw, r, p):
    """True when a wall cell of the saved map explains range r (m) of a sensor face at (sx, sy) looking along yaw:
    the cell lies inside the beam and its centre is within low_wall_match_m of r (report M5 4.5 point 1).
    Inside the beam: any part of the cell is inside the low_beam_deg cone. That is so when a corner of the
    cell is in the cone, or the beam axis runs through the cell (at 0.15 m the cone is narrower than one cell)."""
    tol, res = p.low_wall_match_m, wm.res
    reach = r + tol + res
    ix0 = max(0, int(math.floor((sx - reach - wm.ox) / res)))
    ix1 = min(wm.w - 1, int(math.floor((sx + reach - wm.ox) / res)))
    iy0 = max(0, int(math.floor((sy - reach - wm.oy) / res)))
    iy1 = min(wm.h - 1, int(math.floor((sy + reach - wm.oy) / res)))
    if ix0 > ix1 or iy0 > iy1:
        return False
    ys, xs = np.nonzero(wm.wall_occ[iy0:iy1 + 1, ix0:ix1 + 1])
    if len(xs) == 0:
        return False
    dx = wm.ox + (xs + ix0 + 0.5) * res - sx
    dy = wm.oy + (ys + iy0 + 0.5) * res - sy
    c, s = math.cos(yaw), math.sin(yaw)
    along, side = c * dx + s * dy, -s * dx + c * dy
    half = math.tan(math.radians(p.low_beam_deg) / 2.0)
    h = 0.5 * res
    inside = (along > 0.0) & (np.abs(side) <= h * (abs(c) + abs(s)))        # the beam axis runs through the cell
    for kx, ky in ((h, h), (h, -h), (-h, h), (-h, -h)):                     # or one of its corners is in the cone
        a, b = along + c * kx + s * ky, side - s * kx + c * ky
        inside |= (a > 0.0) & (np.abs(b) <= a * half + 1e-9)
    return bool(np.any(inside & (np.abs(np.hypot(dx, dy) - r) <= tol + 1e-9)))


def mark_points(sx, sy, yaw, r, p):
    """The three points of one mark (left, middle, right): at range r on the beam axis and low_mark_width_m / 2
    to each side of it. The sensor gives a range but no direction inside its beam (report M5 4.5 point 2)."""
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = sx + r * c, sy + r * s
    h = 0.5 * p.low_mark_width_m
    return [(cx - k * h * s, cy + k * h * c) for k in (1.0, 0.0, -1.0)]


class Marker:
    """Which low readings become marks (low_mode full, report M5 section 4.5). No ROS.

    judge() gives LowFilter its wall check: 'wall' when a wall cell of the saved map explains the reading,
    'new' when none does and it is under low_mark_max_m. Without the map or the pose nothing is judged.
    step() says what to send. Only while an obstacle stop holds and the planner is DRIVING:
    a 'new' reading seen low_confirm_n times in a row, and a 'wall' reading under the stop distance that
    has held the stop for low_wall_hold_s. While that lasts the same marks go out again every RESEND_S,
    so a lost message cannot leave the robot waiting; the planner only acts on a mark that makes a new cell.
    """

    def __init__(self, p):
        self.p = p
        self.on = mode_of(p.low_mode)[0] == 'full'
        self.wm = None                  # the saved map's walls
        self.new_n = [0] * 3            # 'new' readings in a row (lost readings skipped)
        self.seen_t = [None] * 3        # time of the last 'new' or close 'wall' reading
        self.wall_t0 = [None] * 3       # since when a wall reading of this sensor holds the stop while DRIVING
        self.sent_t = None
        self.told = [False] * 3         # this sensor's mark of the current stop was already reported as first

    def set_map(self, wm):
        self.wm = wm

    def judge(self, base):
        """The wall check for one line. base: base_footprint (x, y, yaw) on the map, None = not known or old."""
        if not self.on or self.wm is None or base is None:
            return no_wall
        faces = sensor_xy(base, self.p)

        def explained(name, r):
            sx, sy = faces[NAMES.index(name)]
            if wall_match(self.wm, sx, sy, base[2], r, self.p):
                return 'wall'
            return 'new' if r < self.p.low_mark_max_m else ''
        return explained

    def _fresh(self, i, now):
        return self.seen_t[i] is not None and 0.0 <= now - self.seen_t[i] <= self.p.low_stale_s

    def step(self, now, f, state, base):
        """Call after f.update() of the same line, with the same base. Returns what to send now:
        [(sensor index, range m, 'new' or 'wall', [3 points], first)], mostly []. first: not sent before in
        this stop."""
        p = self.p
        if not self.on:
            return []
        held = bool(f.stop and f.trigger)       # an obstacle stop, not a fault or missing data alone
        if not held:
            self.told = [False] * 3
        driving = held and state == MARK_STATE
        if not driving:
            self.wall_t0 = [None] * 3
        stop_m = f.stop_m()
        due = []
        for i in ALL:
            c, r = f.cls[i], f.r[i]
            if c == 'new':
                self.new_n[i] = self.new_n[i] + 1 if self._fresh(i, now) else 1
                self.seen_t[i], self.wall_t0[i] = now, None
                if driving and self.new_n[i] >= p.low_confirm_n:
                    due.append((i, r, 'new'))
            elif c == 'wall' and r < stop_m:
                self.new_n[i] = 0
                if driving and (self.wall_t0[i] is None or not self._fresh(i, now)):
                    self.wall_t0[i] = now
                self.seen_t[i] = now
                if driving and now - self.wall_t0[i] >= p.low_wall_hold_s - 1e-9:
                    due.append((i, r, 'wall'))
            elif c in LOST and self._fresh(i, now):
                pass                            # a lost reading neither counts nor breaks the row
            else:
                self.new_n[i], self.wall_t0[i] = 0, None
        if not due or base is None or self.wm is None:
            return []
        if self.sent_t is not None and 0.0 <= now - self.sent_t < RESEND_S - 1e-9:
            return []
        self.sent_t = now
        faces = sensor_xy(base, p)
        out = []
        for i, r, kind in due:
            out.append((i, r, kind, mark_points(faces[i][0], faces[i][1], base[2], r, p), not self.told[i]))
            self.told[i] = True
        return out


class LowFilter:
    """Stop and near flags from the lines of the three sensors.

    Stop when low_confirm_n readings in a row of one sensor are under low_stop_m, or one is under low_hard_m.
    A lost reading (0 no echo, -1, under low_min_m) between them neither counts nor breaks the row, as long as
    the last one under low_stop_m is at most low_stale_s old: a missed echo must not hide an obstacle.
    Also stop for no line in low_stale_s, a sensor that sends -1 for low_stale_s, and until each sensor
    gave one real reading (self test). Release only when every counted sensor has been at or above
    low_release_m (or no echo) for low_release_s; a -1 now and then (ECHO still high after a long no echo
    pulse) neither starts nor breaks that time. In APPROACH, FIND_DOT and PASSAGE only the centre counts.
    A time ahead of the last line (the clock was set back) counts as a gap: no data.
    """

    def __init__(self, p):
        self.p = p
        self.state = ''
        self.last_t = None                  # time of the last good line
        self.r = [math.nan] * 3             # the last line in metres (inf, nan as in to_range)
        self.cls = [''] * 3
        self.seen = [False] * 3             # self test: a real reading came from this sensor
        self.under = [0] * 3                # readings in a row under low_stop_m (lost readings skipped)
        self.under_t = [None] * 3           # time and range of the last of them
        self.under_r = [math.nan] * 3
        self.clear_since = [None] * 3       # first reading of the current run of clear readings
        self.fault_since = [None] * 3       # first -1 of the current run of -1
        self.near_until = -math.inf
        self.stop = True                    # stopped until the data says otherwise
        self.why = 'no data'
        self.trigger = ''                   # what set the obstacle stop
        self.judge_error = ''               # the last error of the v3.2 wall check, '' = none

    def counted(self):
        if self.state in PHASE2_STATES and not self.p.pass_low_sides:
            return CENTRE
        return ALL

    def stop_m(self):
        """The stop distance: low_stop_m, or pass_low_stop_m in APPROACH, FIND_DOT and PASSAGE (v3.1): 5 cm inside the
        passage node's own pass_stop_m, so its "target reached" comes before this safety stop."""
        return self.p.pass_low_stop_m if self.state in PHASE2_STATES else self.p.low_stop_m

    def valid(self, r):
        return self.p.low_min_m <= r <= self.p.low_max_m

    def classify(self, mm, r):
        if mm == 0:
            return 'no_echo'
        if mm < 0:
            return 'fault'
        if not self.valid(r):
            return 'out'
        return 'near' if r < self.p.low_slow_m else 'clear'

    def stale(self, now):
        """No line for low_stale_s, or the last one lies ahead of the clock."""
        return self.last_t is None or not 0.0 <= now - self.last_t <= self.p.low_stale_s

    def update(self, now, mm, state=None, explained=no_wall):
        """One good line (mmL, mmC, mmR) at time now. Returns the stop flag."""
        p = self.p
        if state is not None:
            self.state = state
        if self.stale(now):
            # after a gap nothing counts "in a row" any more
            self.under = [0] * 3
            self.clear_since = [None] * 3
            self.fault_since = [None] * 3
        self.last_t = now
        stop_m = self.stop_m()
        for i, v in enumerate(mm):
            r = to_range(v)
            self.r[i] = r
            c = self.classify(v, r)
            if c in ('near', 'clear'):
                # v3.2: a mapped wall or a new obstacle? Only the class changes. The stop below is the same for
                # every class, so it never waits for the map or the pose, and an error in the check cannot stop it
                try:
                    e = explained(NAMES[i], r)
                except Exception as err:
                    e, self.judge_error = '', '%s: %s' % (type(err).__name__, err)
                if e:
                    c = e if e in ('wall', 'new') else 'wall'
            self.cls[i] = c
            ok = self.valid(r)
            self.seen[i] = self.seen[i] or ok
            if ok and r < stop_m:
                if self.under[i] and not 0.0 <= now - self.under_t[i] <= p.low_stale_s:
                    self.under[i] = 0                    # the one before is too old to count in a row
                self.under[i] += 1
                self.under_t[i], self.under_r[i] = now, r
            elif v > 0 and r >= stop_m:
                self.under[i] = 0                        # a real reading at or above the stop distance ends the row
            if v < 0:
                self.fault_since[i] = now if self.fault_since[i] is None else self.fault_since[i]
            else:
                if self.fault_since[i] is not None and now - self.fault_since[i] >= p.low_stale_s - 1e-9:
                    self.clear_since[i] = None           # that run of -1 was a fault: the clear time starts again
                self.fault_since[i] = None
            clear = v == 0 or r >= p.low_release_m       # no echo or far enough (beyond low_max_m too)
            if v < 0:
                pass                                     # a short run of -1: the clear time goes on as it was
            elif not clear:
                self.clear_since[i] = None
            elif self.clear_since[i] is None:
                self.clear_since[i] = now
            if ok and r < p.low_slow_m:
                self.near_until = now + p.low_release_s     # held, so the speed does not flicker
        return self.tick(now)

    def tick(self, now, state=None):
        """Called often (20 Hz): stale data and the release go by time. Returns the stop flag."""
        p = self.p
        if state is not None:
            self.state = state
        counted = self.counted()
        held = ''
        if self.stale(now):
            held = 'no data'
        else:
            dead = [NAMES[i] for i in counted
                    if self.fault_since[i] is not None and now - self.fault_since[i] >= p.low_stale_s - 1e-9]
            missing = [NAMES[i] for i in ALL if not self.seen[i]]
            if dead:
                held = 'fault ' + ', '.join(dead)
            elif missing:
                held = 'self test: waiting for ' + ', '.join(missing)
        hit = self.obstacle(counted, now)
        if hit:
            self.trigger = hit
        if held or hit:
            self.stop = True
            self.why = held or hit
        elif self.stop:
            if all(self.clear_since[i] is not None and now - self.clear_since[i] >= p.low_release_s - 1e-9
                   for i in counted):
                self.stop = False
                self.why = ''
                self.trigger = ''
            else:
                self.why = self.trigger or 'waiting for %.1f s clear' % p.low_release_s
        return self.stop

    def obstacle(self, counted, now):
        """'' or why the last readings stop the robot. A row under low_stop_m counts until low_stale_s after its
        last reading, so lost readings after it do not end the stop at once (nor hold it for ever)."""
        p = self.p
        for i in counted:
            r = self.r[i]
            if self.valid(r) and r < p.low_hard_m:
                return 'hard %s %.2f m' % (NAMES[i], r)
        for i in counted:
            if self.under[i] >= p.low_confirm_n and 0.0 <= now - self.under_t[i] <= p.low_stale_s:
                return 'close %s %.2f m' % (NAMES[i], self.under_r[i])
        return ''

    def near(self, now):
        """Something under low_slow_m lately, or no data (not known = near)."""
        if self.stale(now):
            return True
        return now < self.near_until

    def status(self, now):
        """Text for /vn/low_status: 'ok' or why the robot is held."""
        if self.stop:
            return self.why or 'stop'
        side = [NAMES[i] for i in ALL if i not in self.counted() and self.fault_since[i] is not None
                and now - self.fault_since[i] >= self.p.low_stale_s - 1e-9]
        if side:
            return 'ok, fault %s ignored in %s' % (', '.join(side), self.state)
        return 'ok'

    def lost(self):
        """The port went away: no data at once, without waiting for low_stale_s."""
        self.last_t = None
