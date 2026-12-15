"""Our global planner: Hybrid A* for a car that cannot turn on the spot.

The search grows a tree of short arcs the robot can really drive (5 steering choices),
keeps one pose per (cell, heading) and is guided by the grid distance to the goal around
obstacles. Every few moves it tries a Dubins curve straight to the goal.
Poses are the rear axle centre (x, y, yaw) in the map frame.
"""
import heapq
import math
import time
from dataclasses import dataclass, field

from vectornav_m4 import dubins
from vectornav_m4.geometry import wrap

SQRT2 = math.sqrt(2.0)


@dataclass
class PlanResult:
    ok: bool
    reason: str                     # 'ok', 'start_blocked', 'goal_blocked', 'no_path', 'timeout'
    path: list = field(default_factory=list)   # [(x, y, yaw, curvature), ...] every map cell
    time_s: float = 0.0
    expanded: int = 0
    length_m: float = 0.0


def grid_heuristic(gm, goal_xy, clear_m):
    """Dijkstra from the goal over cells at least clear_m from obstacles. Metres, inf = cut off."""
    w, h, res = gm.w, gm.h, gm.res
    flat = gm._flat
    inf = float('inf')
    cost = [inf] * (w * h)
    gx, gy = gm.cell(*goal_xy)
    if not gm.inside(gx, gy):
        return cost
    start = gy * w + gx
    cost[start] = 0.0
    pq = [(0.0, start)]
    steps = [(1, 0, res), (-1, 0, res), (0, 1, res), (0, -1, res),
             (1, 1, res * SQRT2), (1, -1, res * SQRT2), (-1, 1, res * SQRT2), (-1, -1, res * SQRT2)]
    while pq:
        c, i = heapq.heappop(pq)
        if c > cost[i]:
            continue
        iy, ix = divmod(i, w)
        for dx, dy, dc in steps:
            nx, ny = ix + dx, iy + dy
            if 0 <= nx < w and 0 <= ny < h:
                j = ny * w + nx
                if flat[j] < clear_m:
                    continue
                nc = c + dc
                if nc < cost[j]:
                    cost[j] = nc
                    heapq.heappush(pq, (nc, j))
    return cost


def goal_tol_deg(goal, p):
    """Heading tolerance of one goal in degrees: its own 4th number, or goal_heading_tol_deg."""
    if len(goal) > 3 and goal[3] is not None:
        return abs(float(goal[3]))
    return p.goal_heading_tol_deg


class HybridAStar:
    def __init__(self, gm, p):
        self.gm = gm
        self.p = p
        r = p.plan_radius_m
        self.kappas = [1.0 / r, 0.5 / r, 0.0, -0.5 / r, -1.0 / r]
        self.cx = p.circle_x
        self.inflate = p.inflate_m
        self.relaxed = p.body_r + 0.01
        self.hcost = None
        self.hgoal = None

    # collision
    def clearance(self, x, y, yaw):
        """Smallest distance from the two body circle centres to an obstacle."""
        c, s = math.cos(yaw), math.sin(yaw)
        d = self.gm.dist_at
        return min(d(x + self.cx[0] * c, y + self.cx[0] * s), d(x + self.cx[1] * c, y + self.cx[1] * s))

    def pose_ok(self, x, y, yaw, travelled=1e9):
        need = self.relaxed if travelled < self.p.start_relax_m else self.inflate
        return self.clearance(x, y, yaw) >= need

    def soft_cost(self, clear, ds):
        p = self.p
        if clear >= p.soft_clear_m:
            return 0.0
        frac = (p.soft_clear_m - clear) / max(1e-6, p.soft_clear_m - self.inflate)
        return p.w_soft * ds * min(1.0, frac)

    # one move
    def arc(self, x, y, yaw, kappa, length, travelled):
        """Sample an arc every map cell. Returns (poses, min clearance) or (None, 0) if it hits something."""
        n = max(1, int(math.ceil(length / self.gm.res)))
        ds = length / n
        out = []
        cmin = 1e9
        for i in range(n):
            if kappa == 0.0:
                x += ds * math.cos(yaw)
                y += ds * math.sin(yaw)
            else:
                yaw2 = yaw + kappa * ds
                x += (math.sin(yaw2) - math.sin(yaw)) / kappa
                y -= (math.cos(yaw2) - math.cos(yaw)) / kappa
                yaw = yaw2
            cl = self.clearance(x, y, yaw)
            need = self.relaxed if travelled + ds * (i + 1) < self.p.start_relax_m else self.inflate
            if cl < need:
                return None, 0.0
            cmin = min(cmin, cl)
            out.append((x, y, wrap(yaw), kappa))
        return out, cmin

    def heuristic(self, x, y):
        ix, iy = self.gm.cell(x, y)
        e = math.hypot(x - self.hgoal[0], y - self.hgoal[1])
        if not self.gm.inside(ix, iy):
            return e
        g = self.hcost[iy * self.gm.w + ix]
        if g == float('inf') and self.gm._flat[iy * self.gm.w + ix] < self.inflate - 0.03:
            # inside the wall margin, e.g. stopped close to a block: guide by the straight line
            return e + 0.5
        return max(e, g)

    def plan(self, start, goal):
        """start, goal: (x, y, yaw) of the rear axle. goal yaw is ignored when the heading tolerance is >= 180.

        The tolerance is the goal's own 4th number (degrees) when it has one, else goal_heading_tol_deg.
        """
        p = self.p
        t0 = time.monotonic()
        tol_deg = goal_tol_deg(goal, p)
        any_heading = tol_deg >= 180.0
        head_tol = math.radians(tol_deg)
        if self.clearance(*start) < self.relaxed:
            return PlanResult(False, 'start_blocked', time_s=time.monotonic() - t0)
        if self.gm.dist_at(goal[0], goal[1]) < self.inflate - self.gm.res:
            return PlanResult(False, 'goal_blocked', time_s=time.monotonic() - t0)
        # the guide: grid distance around obstacles, a little looser than the robot needs
        self.hgoal = goal
        self.hcost = grid_heuristic(self.gm, goal[:2], self.inflate - 0.03)

        nb = p.heading_bins
        res = self.gm.res

        def key(x, y, yaw):
            return (int(math.floor((x - self.gm.ox) / res)), int(math.floor((y - self.gm.oy) / res)),
                    int(round(wrap(yaw) / (2 * math.pi / nb))) % nb)

        # node: [x, y, yaw, kappa_index, g, parent, poses_from_parent, travelled]
        nodes = [[start[0], start[1], start[2], 2, 0.0, -1, [], 0.0]]
        best_g = {key(*start): 0.0}
        h0 = self.heuristic(start[0], start[1])
        if h0 == float('inf'):
            return PlanResult(False, 'no_path', time_s=time.monotonic() - t0)
        pq = [(p.heuristic_weight * h0, 0)]
        closed = set()
        expanded = 0
        while pq:
            if time.monotonic() - t0 > p.plan_time_limit_s:
                return PlanResult(False, 'timeout', time_s=time.monotonic() - t0, expanded=expanded)
            _, ni = heapq.heappop(pq)
            x, y, yaw, kidx, g, _, _, trav = nodes[ni]
            k = key(x, y, yaw)
            if k in closed:
                continue
            closed.add(k)
            expanded += 1
            dgoal = math.hypot(goal[0] - x, goal[1] - y)
            if dgoal <= p.goal_tol_m and (any_heading or abs(wrap(goal[2] - yaw)) <= head_tol):
                return self._result(nodes, ni, [], t0, expanded)
            if expanded % p.dubins_every == 1 and dgoal < p.dubins_max_m:
                tail = self._dubins_shot(x, y, yaw, goal, any_heading, trav)
                if tail is not None:
                    return self._result(nodes, ni, tail, t0, expanded)
            for j, kap in enumerate(self.kappas):
                poses, cmin = self.arc(x, y, yaw, kap, p.step_m, trav)
                if poses is None:
                    continue
                nx, ny, nyaw, _ = poses[-1]
                nk = key(nx, ny, nyaw)
                if nk in closed:
                    continue
                ng = g + p.step_m * (1.0 + (p.w_turn if kap != 0.0 else 0.0))
                ng += p.w_switch * abs(j - kidx) + self.soft_cost(cmin, p.step_m)
                if ng >= best_g.get(nk, float('inf')):
                    continue
                hh = self.heuristic(nx, ny)
                if hh == float('inf'):
                    continue
                best_g[nk] = ng
                nodes.append([nx, ny, nyaw, j, ng, ni, poses, trav + p.step_m])
                heapq.heappush(pq, (ng + p.heuristic_weight * hh, len(nodes) - 1))
        return PlanResult(False, 'no_path', time_s=time.monotonic() - t0, expanded=expanded)

    def _dubins_shot(self, x, y, yaw, goal, any_heading, trav):
        rho = self.p.plan_radius_m
        if any_heading:
            # arrive pointing along the line from here to the goal, or keep the current heading
            cands = [math.atan2(goal[1] - y, goal[0] - x), yaw]
        else:
            cands = [goal[2]]
        best = None
        for gy in cands:
            path = dubins.shortest((x, y, yaw), (goal[0], goal[1], gy), rho)
            if path is not None and (best is None or path[0] < best[0][0]):
                best = (path, gy)
        if best is None:
            return None
        poses = dubins.sample((x, y, yaw), best[0], rho, self.gm.res)
        s = trav
        for px, py, pyaw, _ in poses:
            s += self.gm.res
            if not self.pose_ok(px, py, pyaw, s):
                return None
        return [(px, py, wrap(pyaw), k) for px, py, pyaw, k in poses]

    def _result(self, nodes, ni, tail, t0, expanded):
        chain = []
        while ni >= 0:
            chain.append(nodes[ni])
            ni = nodes[ni][5]
        chain.reverse()
        path = [(chain[0][0], chain[0][1], chain[0][2], 0.0)]
        for n in chain[1:]:
            path.extend(n[6])
        path.extend(tail)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
        return PlanResult(True, 'ok', path, time.monotonic() - t0, expanded, length)
