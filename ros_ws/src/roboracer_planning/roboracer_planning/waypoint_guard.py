# SPDX-License-Identifier: MIT
# Authors: Sai Tarun Bhyri
# Copyright (c) 2026 AVAI Team, Chair of Software Engineering, Ruhr University Bochum
#
# Sanity checks for planned waypoints (used by delaunay_node with guards: true).
#
#   1. Corridor: every waypoint must lie inside the track formed by the left and
#      right cone chains, at least `margin` from each. A waypoint outside is moved
#      back inside (towards the middle), not dropped, so the path stays continuous.
#   2. Kinks: a single waypoint far from the line through its neighbours is dropped.
#   3. Jumps: if the new path near the car differs a lot from the last good path
#      (moved with odometry), the new one is rejected and the last good one is
#      reused for at most `reuse_max` s. The next scan recomputes the path anyway;
#      if it stays bad, nothing is published and the controller's HOLD takes over.

import math

from .path_utils import order_chain


def closest_on_polyline(p, poly):
    """(distance, closest point, side) with side +1 = left of the polyline direction."""
    best = None
    for a, b in zip(poly, poly[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
        q = (a[0] + t * dx, a[1] + t * dy)
        d = math.dist(p, q)
        if best is None or d < best[0]:
            cross = dx * (p[1] - a[1]) - dy * (p[0] - a[0])
            best = (d, q, 1.0 if cross >= 0.0 else -1.0)
    return best


class WaypointGuard:

    def __init__(self, margin, half_width, kink_tol, jump_tol, reuse_max,
                 cone_link, max_gap, max_range):
        self.margin = margin            # car half width + cone radius + safety [m]
        self.half_width = half_width    # one-chain corridor: path this far from the chain [m]
        self.kink_tol = kink_tol        # single waypoint vs its neighbours [m]
        self.jump_tol = jump_tol        # new vs last good path at 1-3 m ahead [m]
        self.reuse_max = reuse_max      # reuse the last good path at most this long [s]
        self._chain = (cone_link, max_gap, max_range)
        self._last = None               # (path, odom pose (x, y, yaw), time)
        self.stats = {'moved': 0, 'kinks': 0, 'reused': 0}

    def _poly(self, cones):
        link, gap, rng = self._chain
        poly, _ = order_chain(cones, link, gap, max_first=rng)
        return poly

    def corridor(self, waypoints, left, right):
        lp, rp = self._poly(left), self._poly(right)
        out = []
        for w in waypoints:
            cl = closest_on_polyline(w, lp) if len(lp) >= 2 else None
            cr = closest_on_polyline(w, rp) if len(rp) >= 2 else None
            nw = w
            if cl and cr:
                # inside = right of the left chain, left of the right chain
                inside = cl[2] < 0 and cr[2] > 0
                if not inside or cl[0] < self.margin or cr[0] < self.margin:
                    a, b = cl[1], cr[1]
                    L = math.dist(a, b)
                    if L > 2.0 * self.margin:
                        t = ((w[0] - a[0]) * (b[0] - a[0]) + (w[1] - a[1]) * (b[1] - a[1])) / (L * L)
                        t = max(self.margin / L, min(1.0 - self.margin / L, t))
                        nw = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                    else:
                        nw = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
            elif cl or cr:
                # one chain only: the path belongs half a track width inside it
                c, want = (cl, -1.0) if cl else (cr, 1.0)
                d, q, side = c
                if side != want or abs(d - self.half_width) > self.half_width - self.margin:
                    if d > 1e-6:
                        s = want * side
                        v = ((w[0] - q[0]) * s / d, (w[1] - q[1]) * s / d)
                    else:
                        v = (0.0, -want)
                    nw = (q[0] + self.half_width * v[0], q[1] + self.half_width * v[1])
            if nw != w:
                self.stats['moved'] += 1
            out.append(nw)
        return out

    def drop_kinks(self, waypoints):
        out = []
        for k, w in enumerate(waypoints):
            if 0 < k < len(waypoints) - 1:
                a, b = waypoints[k - 1], waypoints[k + 1]
                if math.dist(w, ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)) > self.kink_tol:
                    self.stats['kinks'] += 1
                    continue
            out.append(w)
        return out

    def check_jump(self, waypoints, odom, now):
        """Return the path to publish: the new one, or the last good one moved to now."""
        prev = self._moved_last(odom)
        if prev and waypoints and now - self._last[2] <= self.reuse_max:
            dev = [min(math.dist(w, q) for q in prev)
                   for w in waypoints if 1.0 <= math.hypot(*w) <= 3.0]
            if dev and max(dev) > self.jump_tol:
                self.stats['reused'] += 1
                return prev
        if waypoints:
            self._last = (waypoints, odom, now)
        return waypoints

    def _moved_last(self, odom):
        if self._last is None or odom is None or self._last[1] is None:
            return None
        path, (x0, y0, a0), _ = self._last
        x1, y1, a1 = odom
        out = []
        for px, py in path:     # base_link (then) -> odom -> base_link (now)
            wx = x0 + math.cos(a0) * px - math.sin(a0) * py
            wy = y0 + math.sin(a0) * px + math.cos(a0) * py
            dx, dy = wx - x1, wy - y1
            out.append((math.cos(a1) * dx + math.sin(a1) * dy,
                        -math.sin(a1) * dx + math.cos(a1) * dy))
        return [p for p in out if p[0] > 0.0]
