#!/usr/bin/env python3
"""
event3_plan_v2.py - event3_plan_v1 plus a fallback for boxes v1 refuses (too close to a wall).

    python3 event3_plan_v2.py maps/event3_layout_v5.yaml

Boxes v1 can use are planned exactly as v1 does. Only when v1 finds NO face of a box:
  entry E     d m in front of the face, checked with the robot OUTLINE (with a box on the forks),
              not with the 21 cm circle
  stand S     a point A* can reach (>= ENTRY_CLEAR) from which the robot drives straight to E
  drive       A* to S, turn to E, drive straight, turn to face the box (event3_run_v6.py)
UNTESTED on the robot. The outline is taken from the sim model (CAD dimensions), not measured.
"""
import math
import sys

import numpy as np
import yaml

import event3_plan_v1 as v1
from event3_plan_v1 import Entry, Paths, plan_order, ENTRY_CLEAR, D_END, FACE   # noqa: F401

MARGIN = 0.015                       # outline to the nearest obstacle (m)
OUT_DS = (0.35, 0.30, 0.28)          # entry distances tried by the fallback
S_RANGE = 0.60                       # S is at most this far from E (m)
VIA = {}                             # (S.x, S.y) rounded -> OutlineEntry, read by event3_run_v6

# half outline (x forward, y): body, wheels, then the carried box in front of the tines
_HALF = [(-0.105, 0.055), (-0.045, 0.0965), (0.045, 0.0965), (0.085, 0.058), (0.086, 0.050), (0.191, 0.050)]
_POLY = _HALF + [(x, -y) for x, y in _HALF[::-1]]
OUTLINE = np.array([(ax + (bx - ax) * i / n, ay + (by - ay) * i / n)
                    for (ax, ay), (bx, by) in zip(_POLY, _POLY[1:] + _POLY[:1])
                    for n in [max(1, int(math.hypot(bx - ax, by - ay) / 0.008))]
                    for i in range(n)])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def gap(pts, poses):
    """Smallest distance from the outline at any of the poses (x, y, heading) to the obstacle points."""
    poses = np.asarray(poses, float)
    mid = poses[:, :2].mean(axis=0)
    reach = 0.23 + np.hypot(*(poses[:, :2] - mid).T).max()
    near = pts[np.hypot(*(pts - mid).T) < reach]
    if not len(near):
        return 1.0
    best = 1.0
    for x, y, h in poses:
        c, s = math.cos(h), math.sin(h)
        dx, dy = near[:, 0] - x, near[:, 1] - y
        local = np.stack([dx * c + dy * s, -dx * s + dy * c], axis=1)
        local = local[(np.abs(local[:, 0]) < 0.23) & (np.abs(local[:, 1]) < 0.13)]
        if len(local):
            best = min(best, float(np.sqrt(((OUTLINE[:, None, :] - local[None, :, :]) ** 2).sum(-1)).min()))
            if best < MARGIN:
                break
    return best


class OutlineEntry(Entry):
    """x, y, yaw = the stand point S and the heading to E; ex, ey, face = entry E."""

    def __init__(self, box, side, tag, d, clear, s, e, face):
        super().__init__(box, side, tag, d, clear)
        self.ex, self.ey, self.face_yaw = e[0], e[1], face
        self.x, self.y = s
        self.yaw = math.atan2(e[1] - s[1], e[0] - s[0])

    def __str__(self):
        return (f"{self.box.name} tag {self.tag} side {self.side}: stand ({self.x:.3f}, {self.y:.3f}), drive "
                f"{math.hypot(self.ex - self.x, self.ey - self.y) * 100:.0f} cm to entry ({self.ex:.3f}, "
                f"{self.ey:.3f}), turn {math.degrees(wrap(self.face_yaw - self.yaw)):.0f} deg; d {self.d:.2f}")


class Layout(v1.Layout):
    def __init__(self, path):
        super().__init__(path)
        # lines drawn on the web page: A* must not cross them (used by event3_run_v6, not by the checks here)
        self.virtual_walls = [[float(v) for v in w] for w in yaml.safe_load(open(path)).get("virtual_walls") or []]

    def entries(self, name, gone=()):
        good, bad = super().entries(name, gone)
        if good:
            return good, bad                     # v1 can do it: change nothing
        b = self.boxes[name]
        occ, _ = self.grid(gone)
        pts, pts_in = self._points(occ), self._points(occ & ~self.cells[name])
        ys, xs = np.nonzero(self.slam_free)
        for side, tag, slot in b.faces():
            if b.color == "green" and not slot:
                continue
            e = self._outline_entry(b, side, tag, pts, pts_in, gone)
            if e:
                VIA[round(e.x, 3), round(e.y, 3)] = e
                good.append(e)
        return good, bad

    def _outline_entry(self, b, side, tag, pts, pts_in, gone):
        fx, fy, nx, ny = b.face(side)
        face = math.atan2(-ny, -nx)
        _, free = self.grid(gone)
        for d in OUT_DS:
            ex, ey = fx + d * nx, fy + d * ny
            c = self.cell(ex, ey)
            if c is None or not free[c]:
                continue
            # straight from E into the box (the target box itself is not an obstacle here)
            line = [(fx + s * nx, fy + s * ny, face) for s in np.arange(d, D_END + 0.10, -0.015)]
            if gap(pts_in, line) < MARGIN or gap(pts, [(ex, ey, face)]) < MARGIN:
                continue
            stands = []
            for r in np.arange(0.06, S_RANGE, 0.03):
                for a in np.arange(-math.pi, math.pi, math.radians(10)):
                    sx, sy = ex - r * math.cos(a), ey - r * math.sin(a)
                    k = self.cell(sx, sy)
                    if k is not None and free[k]:
                        turn = abs(wrap(face - a))
                        stands.append((r + 0.1 * turn, r, a, sx, sy))
            if not stands:
                continue
            clear = self._dist(np.array([[s[3], s[4]] for s in stands]), pts)
            for (_, r, a, sx, sy), room in zip(stands, clear):
                if room < ENTRY_CLEAR:
                    continue
                turn = wrap(face - a)
                arc = [(ex, ey, a + turn * t) for t in np.linspace(0, 1, max(2, int(abs(turn) / 0.08) + 1))]
                if gap(pts, arc) < MARGIN:
                    continue
                way = [(sx + (ex - sx) * t, sy + (ey - sy) * t, a) for t in np.linspace(0, 1, int(r / 0.02) + 2)]
                if gap(pts, way) < MARGIN:
                    continue
                return OutlineEntry(b, side, tag, d, float(room), (float(sx), float(sy)), (ex, ey), face)
        return None


def main():
    v1.Layout = Layout
    return v1.main()


if __name__ == "__main__":
    sys.exit(main())
