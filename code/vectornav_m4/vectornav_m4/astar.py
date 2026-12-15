"""Plain grid A* with line-of-sight smoothing. Our backup planner and the comparison in the report.

It treats the robot as one circle around the body, so it needs wider gaps than Hybrid A*,
and its corners are sharper than the car can drive.
"""
import heapq
import math
import time

from vectornav_m4.hybrid_astar import PlanResult

SQRT2 = math.sqrt(2.0)


def single_circle_clear(p):
    half_len = (p.body_rear_m + p.body_front_m) / 2.0
    return math.hypot(half_len, p.body_half_width_m) + p.margin_m


def plan(gm, start, goal, p):
    t0 = time.monotonic()
    clear = single_circle_clear(p)
    w, h, res, flat = gm.w, gm.h, gm.res, gm._flat
    sx, sy = gm.cell(start[0], start[1])
    gx, gy = gm.cell(goal[0], goal[1])
    if not (gm.inside(sx, sy) and gm.inside(gx, gy)):
        return PlanResult(False, 'no_path', time_s=time.monotonic() - t0)
    if flat[gy * w + gx] < clear:
        return PlanResult(False, 'goal_blocked', time_s=time.monotonic() - t0)
    s, g = sy * w + sx, gy * w + gx
    cost = {s: 0.0}
    parent = {s: -1}
    pq = [(0.0, s)]
    steps = [(1, 0, res), (-1, 0, res), (0, 1, res), (0, -1, res),
             (1, 1, res * SQRT2), (1, -1, res * SQRT2), (-1, 1, res * SQRT2), (-1, -1, res * SQRT2)]
    closed = set()
    while pq:
        _, i = heapq.heappop(pq)
        if i in closed:
            continue
        closed.add(i)
        if i == g:
            break
        iy, ix = divmod(i, w)
        for dx, dy, dc in steps:
            nx, ny = ix + dx, iy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            j = ny * w + nx
            if flat[j] < clear and j != s:
                continue
            nc = cost[i] + dc
            if nc < cost.get(j, float('inf')):
                cost[j] = nc
                parent[j] = i
                hx, hy = (nx - gx) * res, (ny - gy) * res
                heapq.heappush(pq, (nc + math.hypot(hx, hy), j))
    if g not in parent:
        return PlanResult(False, 'no_path', time_s=time.monotonic() - t0, expanded=len(closed))
    cells = []
    i = g
    while i >= 0:
        cells.append(gm.centre(i % w, i // w))
        i = parent[i]
    cells.reverse()
    pts = _smooth(gm, cells, clear)
    path = _densify(pts, res)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
    return PlanResult(True, 'ok', path, time.monotonic() - t0, len(closed), length)


def _line_clear(gm, a, b, clear):
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (gm.res * 0.5)))
    for k in range(n + 1):
        t = k / n
        if gm.dist_at(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])) < clear:
            return False
    return True


def _smooth(gm, cells, clear):
    """Keep only the corners: jump ahead while the straight line stays clear."""
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not _line_clear(gm, cells[i], cells[j], clear):
            j -= 1
        out.append(cells[j])
        i = j
    return out


def _densify(pts, step):
    path = []
    for a, b in zip(pts, pts[1:]):
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
        for k in range(n):
            t = k / n
            path.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), yaw, 0.0))
    path.append((pts[-1][0], pts[-1][1], path[-1][2] if path else 0.0, 0.0))
    return path
