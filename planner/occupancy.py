"""A floor map for driving: which 25 cm cells are known to be safe.

A cell is SAFE for a robot only if
  * a laser actually saw bare floor there (unknown space counts as blocked), and
  * no sensed object point low enough to hit the robot is within the
    clearance distance, and
  * it is not too close to a wall.
Paths are found with A* (a standard shortest-path search over the cells).
"""
import heapq
import numpy as np
from scipy import ndimage

X0, Y0, X1, Y1 = -40.0, -36.0, 40.0, 36.0


class FloorMap:
    def __init__(self, cell, wall_margin):
        self.cell = cell
        self.nx = int(round((X1 - X0) / cell))
        self.ny = int(round((Y1 - Y0) / cell))
        self.seen_floor = np.zeros((self.nx, self.ny), bool)
        self.low_obj_z = np.full((self.nx, self.ny), np.inf)   # lowest object point seen per cell
        ii, jj = np.meshgrid(np.arange(self.nx), np.arange(self.ny), indexing="ij")
        xc, yc = X0 + (ii + 0.5) * cell, Y0 + (jj + 0.5) * cell
        self.inside = (xc > X0 + wall_margin) & (xc < X1 - wall_margin) & (yc > Y0 + wall_margin) & (yc < Y1 - wall_margin)

    def idx(self, xy):
        i = np.clip(((xy[..., 0] - X0) / self.cell).astype(int), 0, self.nx - 1)
        j = np.clip(((xy[..., 1] - Y0) / self.cell).astype(int), 0, self.ny - 1)
        return i, j

    def centre(self, i, j):
        return np.array([X0 + (i + 0.5) * self.cell, Y0 + (j + 0.5) * self.cell])

    def add_floor(self, pts):
        if len(pts):
            i, j = self.idx(pts[:, :2])
            self.seen_floor[i, j] = True

    def add_object(self, pts):
        if len(pts):
            i, j = self.idx(pts[:, :2])
            np.minimum.at(self.low_obj_z, (i, j), pts[:, 2])

    def mark_free_disc(self, xy, r):
        """The robot itself is standing here, so this patch is clear."""
        i, j = self.idx(np.asarray(xy))
        k = int(r / self.cell)
        self.seen_floor[max(0, i - k):i + k + 1, max(0, j - k):j + k + 1] = True

    def safe_mask(self, robot_top, clearance, extra_blocked=(), require_seen=True):
        """Cells a robot may drive through. require_seen=False also allows floor no
        laser has seen yet (used only as a fallback, with extra clearance)."""
        blocked = self.low_obj_z < robot_top + 0.3
        k = int(np.ceil(clearance / self.cell))
        yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
        disc = (xx ** 2 + yy ** 2) <= k * k
        blocked = ndimage.binary_dilation(blocked, structure=disc)
        # Floor returns are sparse far away; close small gaps between them.
        floor = ndimage.binary_closing(self.seen_floor, structure=np.ones((3, 3))) if require_seen else True
        safe = floor & ~blocked & self.inside
        for xy, r in extra_blocked:          # e.g. the other robot
            i, j = self.idx(np.asarray(xy))
            kk = int(np.ceil(r / self.cell))
            safe[max(0, i - kk):i + kk + 1, max(0, j - kk):j + kk + 1] = False
        return safe

    def path(self, safe, start_xy, goal_xy):
        """A* from start to goal over safe cells. Returns waypoints or None."""
        s, g = self.idx(np.asarray(start_xy)), self.idx(np.asarray(goal_xy))
        s, g = (int(s[0]), int(s[1])), (int(g[0]), int(g[1]))
        if not safe[g]:
            return None
        safe = safe.copy()
        safe[s] = True
        moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        best = {s: 0.0}
        came = {}
        h = lambda c: np.hypot(c[0] - g[0], c[1] - g[1])
        heap = [(h(s), s)]
        while heap:
            _, c = heapq.heappop(heap)
            if c == g:
                break
            for di, dj, w in moves:
                n = (c[0] + di, c[1] + dj)
                if 0 <= n[0] < self.nx and 0 <= n[1] < self.ny and safe[n]:
                    nd = best[c] + w
                    if nd < best.get(n, 1e18):
                        best[n] = nd
                        came[n] = c
                        heapq.heappush(heap, (nd + h(n), n))
        if g not in best:
            return None
        cells = [g]
        while cells[-1] != s:
            cells.append(came[cells[-1]])
        cells.reverse()
        pts = [self.centre(*c) for c in cells]
        return self._shortcut(safe, pts, start_xy, goal_xy)

    def _shortcut(self, safe, pts, start_xy, goal_xy):
        """Straighten the cell path: skip corners when a straight line stays safe."""
        pts = [np.asarray(start_xy, float)] + pts[1:-1] + [np.asarray(goal_xy, float)]
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._line_ok(safe, pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out[1:]

    def _line_ok(self, safe, a, b):
        n = int(np.linalg.norm(b - a) / (self.cell / 2)) + 2
        line = a + np.linspace(0, 1, n)[:, None] * (b - a)
        i, j = self.idx(line)
        return bool(safe[i, j].all())
