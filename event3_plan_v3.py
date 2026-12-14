#!/usr/bin/env python3
"""
event3_plan_v3.py - event3_plan_v2 plus "do it anyway" for boxes YOU mark as a wall risk.

    risk: [R3, G1]        # in the layout; a pair number (3) means both G3 and R3

For a marked box that v1 and v2 refuse, the robot outline may go up to WALL_SCRAPE into a wall (the field
walls are corrugated plastic and give way). Other boxes are still never touched (BOX_GAP). Of all the ways in,
the one that goes least into a wall is used. Boxes without the mark are planned exactly as before.
UNTESTED on the robot.
"""
import math
import sys

import numpy as np
import yaml

import event3_plan_v1 as v1
import event3_plan_v2 as v2
from event3_plan_v2 import Entry, Paths, plan_order, ENTRY_CLEAR, D_END, FACE, VIA, wrap   # noqa: F401

WALL_SCRAPE = 0.03                   # m the outline may go into a wall, ASSUMPTION (walls bend)
BOX_GAP = 0.005                      # m the outline must stay away from any other box
POLY = np.array(v2._POLY)


def signed(pts, poses, floor):
    """Smallest distance outline - obstacle points over the poses (x, y, heading), negative = the point is
    inside the outline. Stops early once below floor."""
    best = 1.0
    if not len(pts):
        return best
    for x, y, h in poses:
        near = pts[(np.abs(pts[:, 0] - x) < 0.35) & (np.abs(pts[:, 1] - y) < 0.35)]
        if not len(near):
            continue
        c, s = math.cos(h), math.sin(h)
        dx, dy = near[:, 0] - x, near[:, 1] - y
        loc = np.stack([dx * c + dy * s, -dx * s + dy * c], axis=1)
        loc = loc[(np.abs(loc[:, 0]) < 0.24) & (np.abs(loc[:, 1]) < 0.14)]
        if not len(loc):
            continue
        inside = np.zeros(len(loc), bool)
        for a, b in zip(POLY, np.roll(POLY, -1, axis=0)):
            if a[1] != b[1]:
                cross = (a[1] > loc[:, 1]) != (b[1] > loc[:, 1])
                inside ^= cross & (loc[:, 0] < (b[0] - a[0]) * (loc[:, 1] - a[1]) / (b[1] - a[1]) + a[0])
        d = np.sqrt(((v2.OUTLINE[:, None, :] - loc[None, :, :]) ** 2).sum(-1)).min(axis=0)
        best = min(best, float(np.where(inside, -d, d).min()))
        if best < floor:
            break
    return best


class RiskEntry(v2.OutlineEntry):
    wall = 0.0                       # m, smallest outline - wall distance on the way in (negative = into it)

    def __str__(self):
        how = f"goes {-self.wall * 100:.1f} cm INTO the wall" if self.wall < 0 else \
              f"passes {self.wall * 100:.1f} cm from the wall"
        return super().__str__() + f"  ** WALL RISK accepted: {how} **"


class Layout(v2.Layout):
    def __init__(self, path):
        super().__init__(path)
        self.risk = set()
        for r in yaml.safe_load(open(path)).get("risk") or []:
            self.risk |= {str(r)} if str(r)[0] in "GR" else {f"G{r}", f"R{r}"}

    def entries(self, name, gone=()):
        good, bad = super().entries(name, gone)
        if good or name not in self.risk:
            return good, bad
        b = self.boxes[name]
        occ, _ = self.grid(gone)
        others = occ & ~self.slam_occ                        # boxes still on the floor
        sets = dict(wall=self._points(self.slam_occ), box=self._points(others),
                    box_in=self._points(others & ~self.cells[name]), all=self._points(occ))
        found = []
        for side, tag, slot in b.faces():
            if b.color == "green" and not slot:
                continue
            e = self._risk_entry(b, side, tag, sets, gone)
            if e:
                found.append(e)
        if found:
            best = max(found, key=lambda e: e.wall)
            VIA[round(best.x, 3), round(best.y, 3)] = best
            good.append(best)
        return good, bad

    def _risk_entry(self, b, side, tag, sets, gone):
        fx, fy, nx, ny = b.face(side)
        face = math.atan2(-ny, -nx)
        _, free = self.grid(gone)
        best = None                                          # (wall margin, -drive length, d, S, E)

        def check(poses, box_pts):
            """wall margin of these poses, or None if a box or too much wall is in the way."""
            if signed(sets[box_pts], poses, BOX_GAP) < BOX_GAP:
                return None
            w = signed(sets["wall"], poses, -WALL_SCRAPE)
            return w if w >= -WALL_SCRAPE else None

        for d in v2.OUT_DS:
            ex, ey = fx + d * nx, fy + d * ny
            if self.cell(ex, ey) is None:
                continue
            line = check([(fx + s * nx, fy + s * ny, face) for s in np.arange(d, D_END + 0.10, -0.015)], "box_in")
            at = check([(ex, ey, face)], "box")
            if line is None or at is None:
                continue
            stands = []
            for r in np.arange(0.06, v2.S_RANGE, 0.03):
                for a in np.arange(-math.pi, math.pi, math.radians(10)):
                    sx, sy = ex - r * math.cos(a), ey - r * math.sin(a)
                    k = self.cell(sx, sy)
                    if k is not None and free[k]:
                        stands.append((r + 0.1 * abs(wrap(face - a)), r, a, sx, sy))
            if not stands:
                continue
            room = self._dist(np.array([[s[3], s[4]] for s in stands]), sets["all"])
            for (_, r, a, sx, sy), clear in sorted(zip(stands, room), key=lambda z: z[0][0]):
                if clear < ENTRY_CLEAR or (best and min(line, at) <= best[0]):
                    continue
                turn = wrap(face - a)
                arc = check([(ex, ey, a + turn * t) for t in np.linspace(0, 1, max(2, int(abs(turn) / 0.08) + 1))],
                            "box")
                if arc is None or (best and arc <= best[0]):
                    continue
                way = check([(sx + (ex - sx) * t, sy + (ey - sy) * t, a) for t in np.linspace(0, 1, int(r / 0.02) + 2)],
                            "box")
                if way is None:
                    continue
                margin = min(line, at, arc, way)
                if not best or margin > best[0]:
                    best = (margin, d, (float(sx), float(sy)), (ex, ey), float(clear))
        if not best:
            return None
        margin, d, s, e, clear = best
        entry = RiskEntry(b, side, tag, d, clear, s, e, face)
        entry.wall = margin
        return entry


def main():
    v1.Layout = Layout
    return v1.main()


if __name__ == "__main__":
    sys.exit(main())
