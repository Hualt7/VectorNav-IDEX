"""Dubins curves: the shortest forward-only car path between two poses for a turning radius.

Used as a shortcut at the end of the Hybrid A* search. Formulas from Shkel and Lumelsky (2001).
"""
import math

TWO_PI = 2.0 * math.pi


def _mod(a):
    return a % TWO_PI


def _words(alpha, beta, d):
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    cab = math.cos(alpha - beta)
    out = []
    # LSL
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p2 >= 0:
        tmp = math.atan2(cb - ca, d + sa - sb)
        out.append(('LSL', _mod(-alpha + tmp), math.sqrt(p2), _mod(beta - tmp)))
    # RSR
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if p2 >= 0:
        tmp = math.atan2(ca - cb, d - sa + sb)
        out.append(('RSR', _mod(alpha - tmp), math.sqrt(p2), _mod(-beta + tmp)))
    # LSR
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out.append(('LSR', _mod(-alpha + tmp), p, _mod(-_mod(beta) + tmp)))
    # RSL
    p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out.append(('RSL', _mod(alpha - tmp), p, _mod(beta - tmp)))
    # RLR
    tmp = (6.0 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8.0
    if abs(tmp) <= 1:
        p = _mod(TWO_PI - math.acos(tmp))
        t = _mod(alpha - math.atan2(ca - cb, d - sa + sb) + p / 2.0)
        out.append(('RLR', t, p, _mod(alpha - beta - t + p)))
    # LRL
    tmp = (6.0 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8.0
    if abs(tmp) <= 1:
        p = _mod(TWO_PI - math.acos(tmp))
        t = _mod(-alpha - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
        out.append(('LRL', t, p, _mod(_mod(beta) - alpha - t + p)))
    return out


def shortest(q0, q1, rho):
    """Shortest Dubins path from pose q0 to pose q1 (x, y, yaw). Returns (length_m, word, segs) or None."""
    dx, dy = q1[0] - q0[0], q1[1] - q0[1]
    d = math.hypot(dx, dy) / rho
    th = _mod(math.atan2(dy, dx)) if d > 1e-9 else 0.0
    alpha, beta = _mod(q0[2] - th), _mod(q1[2] - th)
    best = None
    for word, t, p, q in _words(alpha, beta, d):
        length = (t + p + q) * rho
        if best is None or length < best[0]:
            best = (length, word, (t, p, q))
    return best


def sample(q0, path, rho, step):
    """Poses every `step` metres along a Dubins path (start not included, end included)."""
    length, word, segs = path
    out = []
    x, y, th = q0
    s_done = 0.0
    for kind, seg in zip(word, segs):
        seg_len = seg * rho
        n = max(1, int(math.ceil(seg_len / step)))
        ds = seg_len / n
        for _ in range(n):
            if kind == 'S':
                x += ds * math.cos(th)
                y += ds * math.sin(th)
            else:
                k = (1.0 if kind == 'L' else -1.0) / rho
                th2 = th + k * ds
                x += (math.sin(th2) - math.sin(th)) / k
                y -= (math.cos(th2) - math.cos(th)) / k
                th = th2
            s_done += ds
            out.append((x, y, th, 0.0 if kind == 'S' else (1.0 if kind == 'L' else -1.0) / rho))
    return out
