"""Mission steps: wait for a goal, plan, drive, replan when something blocks the way.
Phase 2 (v3.1): after the waypoint, APPROACH the passage entrance, FIND_DOT, PID through the PASSAGE, FINISHED.
Low marks (v3.2, low_mode full, report M5 section 4.5): after a low mark the robot backs up until the low sensors
read low_backup_clear_m, then plans again. No path for low_forget_after_s: the low marks are forgotten once per goal.
At most low_retry_max such reverses per goal, and a low stop that no reverse answers ends the run after
no_path_wait_s, so the robot never backs up again and again and never waits for ever.

No ROS in here so the whole loop can be tested offline. The planner node calls tick().
"""
import math

from vectornav_m4 import low as lowmod
from vectornav_m4.hybrid_astar import HybridAStar

WAIT = 'WAIT'
PLANNING = 'PLANNING'
DRIVING = 'DRIVING'
REPLANNING = 'REPLANNING'
BACKING_UP = 'BACKING_UP'
NO_PATH_RETRY = 'NO_PATH_RETRY'
NO_PATH = 'NO_PATH'
ARRIVED = 'ARRIVED'
# Phase 2 (v3.1). The passage node drives in APPROACH and PASSAGE; the robot stands in HOLD, FIND_DOT and FINISHED
APPROACH = 'APPROACH'
HOLD = 'HOLD'
FIND_DOT = 'FIND_DOT'
PASSAGE = 'PASSAGE'
FINISHED = 'FINISHED'
PHASE2_STATES = (APPROACH, HOLD, FIND_DOT, PASSAGE, FINISHED)   # no marks and no replans in these
PAUSE_S = 1.0           # standing time at the entrance before the dot may send the robot in

# a failed plan in clear words, for the screen (16 Nov audit b)
PLAN_WHY = {
    'start_blocked': "start_blocked: the robot's own spot on the map is too close to a wall (is the start pose right?)",
    'goal_blocked': 'goal_blocked: the goal is inside or right next to a wall (check the goals line and the map name)',
    'no_path': 'no_path: no way to the goal on this map (a gap narrower than the robot, grey cells, or marks)',
    'timeout': 'timeout: no path found within plan_time_limit_s',
}


class Mission:
    def __init__(self, gm, p, planner=None, log=None, say=None):
        self.gm = gm
        self.p = p
        self.planner = planner or HybridAStar(gm, p)
        self.log = log or (lambda *a: None)
        self.say = say or (lambda text: None)     # a loud line on the screen
        self.state = WAIT
        self.goal = None
        self.path = []
        self.path_id = 0
        self.backed_up = False      # already reversed once while trying to get round this obstacle
        self.fail_t0 = None
        self.next_try = 0.0
        self.back_t0 = None
        self.last_plan = None
        self.replans = 0
        self.why = ''               # why the last state change happened
        self.fail_said = None       # the failed plan reason already on the screen
        self.cam_t0 = None          # the camera stop holds since then, while DRIVING
        self.cam_tries = 0          # back ups after a held camera stop, for this goal
        self.cam_backing = False    # this reverse is a camera retry (it has its own count)
        self.cam_said = False
        # low marks (v3.2). With low_mode off or stop none of this is ever used
        self.low_full = lowmod.mode_of(p.low_mode)[0] == 'full'
        self.low_backing = False    # this reverse follows a low mark: the low sensors end it, not backup_m
        self.low_new = False        # a low mark made a new cell since the last low request that counted
        self.low_wait_said = False
        self.low_forgot = False     # the low marks were already forgotten once for this goal
        self.low_forgets = 0        # how often in this run (the planner node tells the other copies of the marks)
        self.low_tries = 0          # reverses after a low mark, for this goal (low_retry_max at most)
        self.low_stuck = False      # a low reverse ran to its limit and the sensors still read close: no more of them
        self.low_wait_t0 = None     # since then a low stop holds while DRIVING and no reverse answers it
        self.low_inf_t0 = [None] * 3    # since then this sensor gives no echo, during a low reverse
        self.low_seen = None        # the low ranges and the pose of the last tick
        self.pose_seen = None
        self.back_from = None       # where this reverse began
        # Phase 2 (v3.1)
        self.phase2 = False         # this goal is the waypoint: arriving starts APPROACH
        self.p2_from_goal = False   # APPROACH began after a goal, so a retry can drive back to it
        self.p2_tries = 0           # back ups to the waypoint in this Phase 2
        self.p2_stop_t0 = None      # a stop (camera or low) holds since then, in APPROACH
        self.entrance_t = None      # when the robot arrived at the entrance
        self.dot_t0 = None          # when FIND_DOT began
        self.p2_result = ''         # 'goal reached', 'target reached', 'dot not found', ... for the log

    def set_goal(self, goal, now, phase2=False):
        """phase2: this goal is the waypoint before the passage, arriving there starts APPROACH by itself."""
        self.goal = tuple(goal)
        self.backed_up = False
        self.fail_t0 = None
        self.fail_said = None
        self.cam_t0, self.cam_tries, self.cam_said = None, 0, False
        self.low_forgot = False
        self.low_tries, self.low_stuck, self.low_wait_t0, self.low_wait_said = 0, False, None, False
        self.phase2, self.p2_from_goal, self.p2_tries = bool(phase2), bool(phase2), 0
        self.p2_stop_t0 = None
        self._go(PLANNING, now, 'new goal')

    def start_phase2(self, now):
        """vn_phase2.sh: APPROACH from where the robot stands (PID tuning, the passage rows). No goal, no retry."""
        if self.state in (PLANNING, DRIVING, REPLANNING, BACKING_UP, APPROACH, PASSAGE):
            return False
        self.goal = None
        self.phase2, self.p2_from_goal, self.p2_tries = True, False, 0
        self.p2_stop_t0 = None
        self._go(APPROACH, now, 'phase 2 from here')
        return True

    def release(self, now):
        """vn_phase2.sh release: go on from the hold at the entrance."""
        if self.state != HOLD:
            return False
        self._go(FIND_DOT, now, 'released')
        self.dot_t0 = now
        return True

    def passage_status(self, status, now, rear_ok=True):
        """What the passage node says. Returns the log word for the planner ('goal reached', 'target reached',
        'walls lost', '') ."""
        if status == 'approach_done' and self.state == APPROACH:
            self.entrance_t = now
            self.p2_result = 'goal reached'
            if self.p.phase2_auto:
                self._go(FIND_DOT, now, 'at the entrance: goal reached (Phase 1), looking for the dot')
                self.dot_t0 = now
            else:
                self._go(HOLD, now, 'at the entrance: goal reached (Phase 1), holding (phase2_auto false)')
            return 'goal reached'
        if status == 'target_reached' and self.state == PASSAGE:
            self.p2_result = 'target reached'
            self._go(FINISHED, now, 'target reached: stopped %.2f m before the surface' % self.p.pass_stop_m)
            return 'target reached'
        if status == 'walls_lost' and self.state == PASSAGE:
            self.p2_result = 'walls lost'
            self._go(NO_PATH, now, 'the passage walls were lost while inside')
            self.say('STOPPED in the passage: the walls were lost. Look at the robot, then vn_phase2.sh again.')
            return 'walls lost'
        if status == 'walls_lost' and self.state == APPROACH:
            self.p2_result = 'walls lost'
            self._phase2_retry(now, rear_ok, 'the passage walls were not seen')
            return 'walls lost'
        return ''

    def _phase2_retry(self, now, rear_ok, why):
        """Should 6 of the annex: back up to the waypoint and drive to it again (marks and replans work there),
        pass_retry_max times, then stop and report."""
        self.p2_tries += 1
        if self.goal is None or not self.p2_from_goal or self.p2_tries > self.p.pass_retry_max or not rear_ok:
            self._go(NO_PATH, now, why + ', stopped')
            self.say('STOPPED: %s. Look in front of the robot, then send the waypoint again or vn_phase2.sh.' % why)
            return
        self._go(BACKING_UP, now, '%s, back to the waypoint: try %d of %d' % (why, self.p2_tries, self.p.pass_retry_max))
        self.cam_backing = True     # this reverse keeps the one reverse of the obstacle cases

    def replan_request(self, reason, now, nearest_ahead_m=float('inf'), rear_ok=True, low=None):
        """low: the three low ranges (see tick), only needed for the reason 'low'."""
        if self.state != DRIVING:
            return
        if reason == 'low' and self.low_full:
            return self._low_request(now, rear_ok, low)
        self.replans += 1
        too_close = reason == 'camera' or nearest_ahead_m < self.p.backup_trigger_m
        if too_close and rear_ok and not self.backed_up:
            self._go(BACKING_UP, now, reason + ', too close to turn away')
        else:
            self._go(REPLANNING, now, reason)

    def low_marked(self, new_cells):
        """The planner node put low marks on the grid. new_cells: at least one of the cells is new."""
        if new_cells:
            self.low_new, self.low_wait_said = True, False

    def _low_request(self, now, rear_ok, low):
        """v3.2: the low sensors hold a stop and marked what they see (report M5 4.5 points 4 and 5).
        The stop lets go only when the robot backs away, so this reverse is not the one reverse per goal of the
        LiDAR cases. It has its own limits: only a request that comes with a new cell on the grid counts (the low
        node sends its request again while the stop holds), at most low_retry_max reverses per goal, and none
        after a reverse that ran to its limit with the sensors still reading close."""
        p = self.p
        if not self.low_new:
            if self.low_wait_t0 is None:
                self.low_wait_t0 = now
            if not self.low_wait_said and self.gm.kept:
                self.low_wait_said = True
                self.log('low_wait', now)
                self.say('low stop at a mark that is already on the grid: no new route to try, waiting %.0f s for it '
                         'to clear' % p.no_path_wait_s)
            return
        self.low_new = False
        self.replans += 1
        if not rear_ok:
            why = 'behind is not clear'
        elif low is None or low[1] is None:
            why = 'the centre low sensor is quiet or faulty'
        elif self.low_stuck:
            why = 'the low sensors still read close after the last reverse'
        elif self.low_tries >= p.low_retry_max:
            why = 'already %d reverses after low marks for this goal' % self.low_tries
        else:
            self.low_tries += 1
            self.low_wait_t0 = None
            self._go(BACKING_UP, now, 'low obstacle marked, backing up until the low sensors read %.2f m'
                     % p.low_backup_clear_m)
            self.low_backing = True
            return
        if self.low_wait_t0 is None:
            self.low_wait_t0 = now
        self._go(REPLANNING, now, 'low obstacle marked, no reverse: %s' % why)

    def _low_wait_end(self, now, low_stop):
        """A low stop that holds while DRIVING with a low mark already on the grid and that no reverse answers
        (the new route meets the same thing, a mapped wall on the only route, a sensor that reads close all the
        time). After no_path_wait_s of it the run ends with a clear word. True when it ended.
        Without any low mark on the grid the robot waits as in mode stop: the low sensor tab says why."""
        waiting = self.state == DRIVING and low_stop and bool(self.gm.kept)
        if waiting and self.low_wait_t0 is None:
            self.low_wait_t0 = now
        if self.low_wait_t0 is None:
            return False
        if self.state not in (DRIVING, PLANNING, REPLANNING) or (self.state == DRIVING and not waiting):
            self.low_wait_t0, self.low_wait_said = None, False      # the stop let go, or another rule has the robot
            return False
        held = now - self.low_wait_t0
        if self.state != DRIVING or held < self.p.no_path_wait_s:
            return False
        self.low_wait_t0 = None
        self.log('low_hold', now, round(held, 1))
        self._go(NO_PATH, now, 'low stop held %.0f s and there is no new route to try' % held)
        self.say('STOPPED: the low sensors held a stop for %.0f s and there is no new route to try (a mapped wall '
                 'on the route, a mark that is already on the grid, or a sensor that reads close all the time). '
                 'Look in front of the robot and at the low sensors, then send the goal again.' % held)
        return True

    def follower_status(self, status, now):
        if status == 'arrived' and self.state == DRIVING:
            if self.phase2:
                self.p2_stop_t0 = None
                self._go(APPROACH, now, 'waypoint reached, phase 2: approach the entrance')
            else:
                self._go(ARRIVED, now, 'goal reached')
        elif status == 'off_path' and self.state == DRIVING:
            self.replans += 1
            self._go(REPLANNING, now, 'off path')
        elif status == 'backed_up' and self.state == BACKING_UP:
            # after a low mark the follower only says this at low_backup_max_m (5 cm short still counts)
            self._backed(now, 'backed up', limit=self.low_backing
                         and self._backed_m() >= self.p.low_backup_max_m - 0.05)

    def _backed(self, now, why, limit=False):
        """limit: this reverse ran to its distance or time limit."""
        # a camera retry has its own count (cam_retry_max) and keeps the one reverse of the other cases.
        # A reverse after a low mark (v3.2) keeps it too
        if not self.cam_backing and not self.low_backing:
            self.backed_up = True
        if self.low_backing and limit:
            # 0.60 m further back a real obstacle reads far or not at all. Still close = the reading moved with
            # the robot (floor echo, a cable in front of a can, a stuck sensor): never back up for it again
            self.low_stuck = True
            self.log('low_stuck', now, round(self._backed_m(), 2))
            self.say('the low sensors still read close after backing up %.2f m: no more reverse after a low mark '
                     'for this goal. Check the low sensors (a cable, tape or the floor in front of one?)'
                     % self._backed_m())
        self._go(REPLANNING, now, why)

    def _backed_m(self):
        if self.back_from is None or self.pose_seen is None:
            return 0.0
        return math.hypot(self.pose_seen[0] - self.back_from[0], self.pose_seen[1] - self.back_from[1])

    def _low_clear(self, i, r, now):
        """Does sensor i read low_backup_clear_m or more? A real reading counts at once. No echo only counts when
        it has lasted low_stale_s: one lost echo must not end the reverse (report M5 4.3, lost readings)."""
        if r is None:
            self.low_inf_t0[i] = None
            return i != 1               # a quiet side sensor is not waited for; a quiet centre is a hard end
        if math.isinf(r):
            if self.low_inf_t0[i] is None:
                self.low_inf_t0[i] = now
            return now - self.low_inf_t0[i] >= self.p.low_stale_s - 1e-9
        self.low_inf_t0[i] = None
        return r >= self.p.low_backup_clear_m

    def _low_back_end(self, now, rear_ok, low):
        """'' while the reverse after a low mark goes on, else why it ends (report M5 4.5 point 4).
        It ends when the centre sensor reads low_backup_clear_m or more and no side sensor reads less; no echo
        counts as clear after low_stale_s. Hard ends: behind not clear, a centre sensor that is quiet or faulty,
        the time limit here, and low_backup_max_m in the follower."""
        p = self.p
        if not rear_ok:
            return 'stopped reversing: behind is not clear'
        if low is None or low[1] is None:
            return 'stopped reversing: the centre low sensor is quiet or faulty'
        if all([self._low_clear(i, r, now) for i, r in enumerate(low)]):
            return 'backed up: the low sensors read %.2f m or more' % p.low_backup_clear_m
        if now - self.back_t0 > 3.0 * p.low_backup_max_m / p.speed_mps:
            return 'stopped reversing: time limit'
        return ''

    def _forget_low(self, pose, now, rear_ok):
        """Report M5 4.5 point 6: no path for low_forget_after_s, so the low marks are forgotten, once per goal,
        and the planner tries again at once. A real obstacle is marked again when the robot meets it.
        Never later than no_path_wait_s, so the no path rule of v3.1 cannot end the try first.
        Returns True when that gave a path."""
        p = self.p
        after = min(p.low_forget_after_s, p.no_path_wait_s)
        if (not self.low_full or self.low_forgot or self.state != NO_PATH_RETRY or self.fail_t0 is None
                or now - self.fail_t0 < after - 1e-9 or not self.gm.kept):
            return False
        n = self.gm.forget_kept()
        self.low_forgot = True
        self.low_forgets += 1
        self.log('low_forget', now, n, round(now - self.fail_t0, 1))
        self.say('no path for %.0f s: the low marks are forgotten once (%d cells), planning again'
                 % (now - self.fail_t0, n))
        return self._try_plan(pose, now, rear_ok)

    def tick(self, pose, now, rear_ok=True, cam_stop=False, low_stop=False, dot_seen=False, low=None):
        """pose: rear axle (x, y, yaw) in the map. cam_stop: the camera stop holds (or the camera is quiet).
        low_stop: the low sensors hold a stop (only with low_mode on). dot_seen: the dot in dot_frames frames in a row.
        low: (left, centre, right) low ranges in m, inf = no echo, None = quiet or faulty; or None (v3.2, full).
        Returns True when a new path was made."""
        p = self.p
        self.low_seen, self.pose_seen = low, pose
        self.gm.expire_marks(now, p.mark_keep_s)
        if self.state in PHASE2_STATES:
            self._phase2_tick(now, rear_ok, cam_stop, low_stop, dot_seen)
            return False
        if self.low_full and self._low_wait_end(now, low_stop):
            return False
        if self._camera_held(cam_stop, now, rear_ok):
            return False
        if self.state in (PLANNING, REPLANNING):
            return self._try_plan(pose, now, rear_ok)
        if self.state == NO_PATH_RETRY and now >= self.next_try:
            # the obstacle may have been a person: forget marks not seen again lately
            self.gm.expire_marks(now, p.no_path_retry_s)
            if self._try_plan(pose, now, rear_ok):
                return True
            if self._forget_low(pose, now, rear_ok):
                return True
            if now - self.fail_t0 >= p.no_path_wait_s:
                if rear_ok and not self.backed_up:
                    self._go(BACKING_UP, now, 'no path, reversing for room')
                else:
                    self._go(NO_PATH, now, 'no path after waiting')
            return False
        if self.state == BACKING_UP:
            if self.back_t0 is None:
                self.back_t0, self.back_from = now, tuple(pose[:2])
                self.low_inf_t0 = [None] * 3
            if self.low_backing:
                why = self._low_back_end(now, rear_ok, low)
                if why:
                    self._backed(now, why, limit='time limit' in why)
            elif not rear_ok or now - self.back_t0 > 3.0 * p.backup_m / p.speed_mps:
                self._backed(now, 'stopped reversing')
        return False

    def _phase2_tick(self, now, rear_ok, cam_stop, low_stop, dot_seen):
        p = self.p
        if self.state == APPROACH:
            # a stop (camera or low) that holds pass_retry_s: back to the waypoint and try again
            if not (cam_stop or low_stop):
                self.p2_stop_t0 = None
                return
            if self.p2_stop_t0 is None:
                self.p2_stop_t0 = now
            elif now - self.p2_stop_t0 >= p.pass_retry_s:
                self.p2_stop_t0 = None
                self._phase2_retry(now, rear_ok, 'a stop held %.0f s in the approach' % p.pass_retry_s)
        elif self.state == FIND_DOT:
            if dot_seen and now - self.entrance_t >= PAUSE_S:
                self._go(PASSAGE, now, 'dot seen %d frames in a row' % p.dot_frames)
            elif now - self.dot_t0 >= p.dot_timeout_s:
                if p.dot_required:
                    self.p2_result = 'dot not found'
                    self.say('DOT NOT FOUND in %.0f s: the robot stays out of the passage.' % p.dot_timeout_s)
                    self._phase2_retry(now, rear_ok, 'dot not found')
                else:
                    self._go(PASSAGE, now, 'no dot in %.0f s, driving in on the walls alone (dot_required false)'
                             % p.dot_timeout_s)

    def _camera_held(self, cam_stop, now, rear_ok):
        """The camera only stops the robot (16 Nov audit d). A stop that holds cam_retry_s while driving: back up and
        plan again, at most cam_retry_max times for this goal, then stop and report. cam_retry_max 0 = wait where
        it stopped and drive on when the camera lets go (OBS-03). Returns True when it changed the state."""
        p = self.p
        if self.state != DRIVING or not cam_stop:
            self.cam_t0, self.cam_said = None, False
            return False
        if self.cam_t0 is None:
            self.cam_t0 = now
        held = now - self.cam_t0
        if held < p.cam_retry_s:
            return False
        if p.cam_retry_max <= 0:
            if not self.cam_said:
                self.cam_said = True
                self.log('camera_hold', now, round(held, 1), 0, 'wait')
                self.say('camera stop held %.0f s: waiting where it stopped (cam_retry_max 0)' % held)
            return False
        self.cam_t0 = None
        if self.cam_tries >= p.cam_retry_max:
            self._go(NO_PATH, now, 'camera stop held %.0f s after %d back ups' % (held, self.cam_tries))
            self.say('STOPPED: the camera stop held %.0f s after %d back ups. Look in front of the robot, '
                     'then send the goal again.' % (held, self.cam_tries))
            return True
        self.cam_tries += 1
        self.replans += 1
        if rear_ok:
            self._go(BACKING_UP, now, 'camera stop held %.0f s, back up %d of %d'
                     % (held, self.cam_tries, p.cam_retry_max))
            self.cam_backing = True
        else:
            self._go(REPLANNING, now, 'camera stop held %.0f s, behind not clear, new plan %d of %d'
                     % (held, self.cam_tries, p.cam_retry_max))
        return True

    def _try_plan(self, pose, now, rear_ok):
        res = self.planner.plan(pose, self.goal)
        self.last_plan = res
        self.log('plan', now, res.reason, round(res.time_s, 3), res.expanded, round(res.length_m, 2))
        if res.ok:
            self.path = res.path
            self.path_id += 1
            self.fail_t0 = None
            self.fail_said = None
            self._go(DRIVING, now, 'path %d, %.2f m' % (self.path_id, res.length_m))
            return True
        if res.reason != self.fail_said:
            # say each new reason once, not every no_path_retry_s
            self.fail_said = res.reason
            self.say('plan failed: %s' % PLAN_WHY.get(res.reason, res.reason))
        if res.reason == 'goal_blocked' and not self.gm.marks:
            self._go(NO_PATH, now, 'goal is inside a wall')
            return False
        if res.reason == 'start_blocked' and rear_ok and not self.backed_up:
            self._go(BACKING_UP, now, 'start blocked')
            return False
        if self.fail_t0 is None:
            self.fail_t0 = now
        self.next_try = now + self.p.no_path_retry_s
        if self.state != NO_PATH_RETRY:
            self._go(NO_PATH_RETRY, now, res.reason)
        return False

    def _go(self, state, now, why):
        if state != self.state:
            self.log('state', now, self.state, state, why)
            self.why = why
        self.state = state
        self.cam_backing = False
        self.low_backing = False
        if state == BACKING_UP:
            self.back_t0 = self.back_from = None


def waypoint_from_entrance(goals, p):
    """The goals line has ENTRANCE (taught at the passage entrance, facing in) but no phase2_goal (WAYPOINT):
    make it pre_entry_m (0.60 at least) straight back from ENTRANCE, facing the same way, with ENTRANCE's own
    heading tolerance (10 deg when it has none). Returns the goal added, or None."""
    name = str(p.phase2_goal).strip().upper()
    if not name or name in goals or 'ENTRANCE' not in goals:
        return None
    e = goals['ENTRANCE']
    d = max(0.60, float(p.pre_entry_m))
    g = (e[0] - d * math.cos(e[2]), e[1] - d * math.sin(e[2]), e[2], e[3] if len(e) > 3 else 10.0)
    goals[name] = g
    return g


def nearest_mark_ahead(gm, pose, half_width):
    """Distance from the rear axle to the closest mark in front of the robot, within its width."""
    best = float('inf')
    c, s = math.cos(pose[2]), math.sin(pose[2])
    for ix, iy in gm.marks:
        x, y = gm.centre(ix, iy)
        dx, dy = x - pose[0], y - pose[1]
        ahead, side = c * dx + s * dy, -s * dx + c * dy
        if ahead > 0 and abs(side) <= half_width:
            best = min(best, ahead)
    return best
