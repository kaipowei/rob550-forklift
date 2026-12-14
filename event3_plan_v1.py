#!/usr/bin/env python3
"""
event3_plan_v1.py - Event 3 planning only (no ROS, no motion): boxes on the map -> faces, entry poses, order.

    python3 event3_plan_v1.py maps/event3_layout_v5.yaml                  # layout "order", else shortest path
    python3 event3_plan_v1.py maps/event3_layout_v5.yaml --pairs 7 3      # this order (green box pair numbers)
    python3 event3_plan_v1.py maps/event3_layout_v5.yaml --start 0.1 0.2  # path starts here (default: layout / 0 0)

Layout format (MAP frame of the SLAM map):
    map: event3_slam_v1.yaml
    boxes:
      - {color: green, pair: 3, x: -0.227, y: 1.539, yaw_deg: 45}
  pair    = the odd tag number k of the box (1, 3, 5, 7). The box has tag k on its two slot faces and
            tag k+1 on the two other faces. Green k is stacked on red k.
  yaw_deg = direction a SLOT face (tag k) points to (either one of the two).

Rules used here:
  pick green   only the two slot faces (tag k)
  place on red all four faces
  entry        robot center d m in front of the face, facing it. d = the largest of ENTRY_DS with
               >= ENTRY_CLEAR to every obstacle and a free straight line in to the insert distance
  reachable    same rules as mbot_nav A*: no unknown / occupied cells, >= INFLATION to obstacles
  order        --pairs, else "order: [7, 3]" in the layout, else all orders and the shortest total wins.
               Faces are chosen pair by pair (shortest path). A green box already picked is no obstacle.
"""
import argparse
import heapq
import itertools
import math
import os

import numpy as np
import yaml

COLORS = ("green", "red")
PAIRS = (1, 3, 5, 7)
FACE = 0.05                        # box center -> tag face (m)
ENTRY_DS = (0.45, 0.35, 0.30, 0.28)  # entry distance tag face -> robot center, tried in this order (m)
ENTRY_CLEAR = 0.21                 # entry point to the nearest obstacle (A* inflation + 1 cm)
INFLATION = 0.20                   # mbot_nav A*
LINE_CLEAR = 0.11                  # half width 0.0965 + 1.5 cm, along the straight line into the box
D_END = 0.086                      # robot center to the face at the end of the insert (stack_test --d)
PATH_STEP = 2                      # path lengths are computed on every PATH_STEP-th cell (speed)


# ---------------------------------------------------------------- map
def load_map(path):
    """nav2 map yaml (binary P5 pgm) -> (occupied, free) bool grids with row 0 = bottom, res, ox, oy."""
    m = yaml.safe_load(open(path))
    with open(os.path.join(os.path.dirname(path), m["image"]), "rb") as f:
        data = f.read()
    head, i = [], 0
    while len(head) < 4:                                  # magic, width, height, maxval (skip comments)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            i = data.index(b"\n", i) + 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        head.append(data[i:j])
        i = j
    if head[0] != b"P5":
        raise ValueError(f"{m['image']}: not a binary (P5) pgm")
    w, h = int(head[1]), int(head[2])
    img = np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)[::-1].astype(float)
    p = img / 255.0 if m.get("negate", 0) else (255.0 - img) / 255.0
    return (p > m.get("occupied_thresh", 0.65), p < m.get("free_thresh", 0.25),
            float(m["resolution"]), float(m["origin"][0]), float(m["origin"][1]))


# ---------------------------------------------------------------- layout
class Box:
    def __init__(self, d):
        self.color, self.pair = d["color"], int(d["pair"])
        self.x, self.y = float(d["x"]), float(d["y"])
        self.yaw = math.radians(float(d["yaw_deg"]))
        if self.color not in COLORS or self.pair not in PAIRS:
            raise ValueError(f"box {d}: color must be green / red, pair 1 / 3 / 5 / 7")
        self.name = f"{self.color[0].upper()}{self.pair}"   # G3, R7, ...

    def faces(self):
        """The four faces: (side 0..3, tag, slot face?)."""
        return [(k, self.pair + k % 2, k % 2 == 0) for k in range(4)]

    def face(self, side):
        """Face center and unit normal (away from the box)."""
        a = self.yaw + side * math.pi / 2
        nx, ny = math.cos(a), math.sin(a)
        return self.x + FACE * nx, self.y + FACE * ny, nx, ny


class Entry:
    """One usable way to a box: which face, which tag to align on, where to stand."""

    def __init__(self, box, side, tag, d, clear):
        self.box, self.side, self.tag, self.d, self.clear = box, side, tag, d, clear
        fx, fy, nx, ny = box.face(side)
        self.x, self.y, self.yaw = fx + d * nx, fy + d * ny, math.atan2(-ny, -nx)

    def __str__(self):
        return (f"{self.box.name} tag {self.tag} side {self.side}: entry ({self.x:.3f}, {self.y:.3f}, "
                f"{math.degrees(self.yaw):.0f} deg) d {self.d:.2f} clearance {self.clear:.3f}")


class Layout:
    def __init__(self, path):
        d = yaml.safe_load(open(path))
        self.size = float(d.get("box_size", 0.10))
        self.start = tuple(d.get("start", (0.0, 0.0))[:2])
        self.order = [int(p) for p in d.get("order") or []]   # green pair numbers, in pick order
        self.skip = [int(p) for p in d.get("skip") or []]     # pairs left out of the automatic order
        self.boxes = {}
        for item in d["boxes"]:
            b = Box(item)
            if b.name in self.boxes:
                raise ValueError(f"two boxes {b.color} {b.pair}")
            self.boxes[b.name] = b
        occ, free, self.res, self.ox, self.oy = load_map(os.path.join(os.path.dirname(os.path.abspath(path)), d["map"]))
        self.cells = {n: self._box_cells(b, occ.shape) for n, b in self.boxes.items()}
        self.slam_occ, self.slam_free = occ, free
        self.occ, self.free = self.grid()

    def grid(self, gone=()):
        """(occupied, free) = SLAM map + every box except the names in gone (already picked up)."""
        occ = self.slam_occ.copy()
        for name, c in self.cells.items():
            if name not in gone:
                occ |= c
        return occ, self.slam_free & ~occ

    def _box_cells(self, b, shape):
        j, i = np.indices(shape)
        dx = self.ox + (i + 0.5) * self.res - b.x
        dy = self.oy + (j + 0.5) * self.res - b.y
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        return (np.abs(dx * c + dy * s) <= self.size / 2) & (np.abs(-dx * s + dy * c) <= self.size / 2)

    def _points(self, occ):
        j, i = np.nonzero(occ)
        return np.stack([self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res], axis=1)

    @staticmethod
    def _dist(pts, obstacles):
        """Distance from each point (N x 2) to the nearest obstacle point."""
        near = obstacles
        lo, hi = pts.min(axis=0) - 0.6, pts.max(axis=0) + 0.6
        near = near[((near >= lo) & (near <= hi)).all(axis=1)]
        if not len(near):
            return np.full(len(pts), 0.6)
        return np.sqrt(((pts[:, None, :] - near[None, :, :]) ** 2).sum(-1)).min(axis=1)

    def cell(self, x, y):
        """(row, column) of a map point, or None outside the map."""
        j, i = int((y - self.oy) // self.res), int((x - self.ox) // self.res)
        return (j, i) if 0 <= j < self.occ.shape[0] and 0 <= i < self.occ.shape[1] else None

    def entry(self, name, side, tag, gone=()):
        """Entry for this face with the largest usable d, else (None, reason)."""
        occ, free = self.grid(gone)
        points, points_in = self._points(occ), self._points(occ & ~self.cells[name])
        b = self.boxes[name]
        fx, fy, nx, ny = b.face(side)
        why = []
        for d in ENTRY_DS:
            p = np.array([[fx + d * nx, fy + d * ny]])
            c = self.cell(*p[0])
            clear = float(self._dist(p, points)[0])
            if c is None or not free[c]:
                why.append(f"d {d:.2f} outside the free map")
                continue
            if clear < ENTRY_CLEAR:
                why.append(f"d {d:.2f} clearance {clear:.3f}")
                continue
            line = np.array([[fx + s * nx, fy + s * ny] for s in np.arange(D_END, d, 0.01)])
            gap = float(self._dist(line, points_in).min())
            if gap < LINE_CLEAR:
                why.append(f"d {d:.2f} line in {gap:.3f}")
                continue
            return Entry(b, side, tag, d, clear), ""
        return None, "; ".join(why)

    def entries(self, name, gone=()):
        """Usable entries of a box: green = slot faces only (pick), red = any face (place)."""
        b = self.boxes[name]
        good, bad = [], []
        for side, tag, slot in b.faces():
            if b.color == "green" and not slot:
                continue
            e, why = self.entry(name, side, tag, gone)
            if e:
                good.append(e)
            else:
                bad.append(f"{name} tag {tag} side {side}: not usable ({why})")
        return good, bad


# ---------------------------------------------------------------- paths
class Paths:
    """A* path lengths (Dijkstra, 8 neighbours) from a point, with the mbot_nav inflation rule."""

    def __init__(self, lay, gone=()):
        self.lay = lay
        occ, free = lay.grid(gone)
        r = int(math.ceil(INFLATION / lay.res))
        near = np.zeros(occ.shape, bool)                  # cells closer than INFLATION to an obstacle
        padded = np.pad(occ, r)
        for dj in range(-r, r + 1):
            for di in range(-r, r + 1):
                if math.hypot(dj, di) * lay.res < INFLATION:
                    near |= padded[r + dj:r + dj + occ.shape[0], r + di:r + di + occ.shape[1]]
        ok = free & ~near
        k = PATH_STEP
        h, w = ok.shape[0] // k * k, ok.shape[1] // k * k
        self.ok = ok[:h, :w].reshape(h // k, k, w // k, k).any(axis=(1, 3))
        self.step = lay.res * k
        self.cache = {}

    def node(self, x, y):
        """Nearest drivable coarse cell within 0.15 m of (x, y), or None."""
        j = (y - self.lay.oy) / self.step - 0.5
        i = (x - self.lay.ox) / self.step - 0.5
        jj, ii = np.nonzero(self.ok)
        d = np.hypot(jj - j, ii - i)
        if not len(d) or d.min() * self.step > 0.15:
            return None
        return int(jj[d.argmin()]), int(ii[d.argmin()])

    def field(self, src):
        if src not in self.cache:
            h, w = self.ok.shape
            ok = self.ok.tolist()
            dist = {src: 0.0}
            todo = [(0.0, src)]
            moves = [(dj, di, math.hypot(dj, di)) for dj in (-1, 0, 1) for di in (-1, 0, 1) if dj or di]
            while todo:
                d, (j, i) = heapq.heappop(todo)
                if d > dist[(j, i)]:
                    continue
                for dj, di, c in moves:
                    a, b = j + dj, i + di
                    if 0 <= a < h and 0 <= b < w and ok[a][b] and d + c < dist.get((a, b), math.inf):
                        dist[(a, b)] = d + c
                        heapq.heappush(todo, (d + c, (a, b)))
            self.cache[src] = dist
        return self.cache[src]

    def length(self, a, b):
        """Path length in m between two points (x, y), inf if there is no path."""
        na, nb = self.node(*a), self.node(*b)
        if na is None or nb is None:
            return math.inf
        return self.field(na).get(nb, math.inf) * self.step


# ---------------------------------------------------------------- map files for the robot
def write_work_maps(layout_path, base):
    """Copy the layout's SLAM map to <base>.pgm/.yaml and write <base>_plan (SLAM + boxes, for A*),
    the two files start_nav_pipeline_v1.sh needs. Nothing inside the git repo has to change."""
    lay = Layout(layout_path)
    d = yaml.safe_load(open(layout_path))
    src = os.path.join(os.path.dirname(os.path.abspath(layout_path)), d["map"])
    occ, free, res, ox, oy = load_map(src)
    for name, o, f in ((base, occ, free), (base + "_plan", lay.occ, lay.free)):
        img = np.where(o, 0, np.where(f, 254, 205)).astype(np.uint8)[::-1]
        with open(name + ".pgm", "wb") as out:
            out.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode() + img.tobytes())
        with open(name + ".yaml", "w") as out:
            yaml.safe_dump(dict(image=os.path.basename(name) + ".pgm", mode="trinary", resolution=res,
                                origin=[ox, oy, 0.0], negate=0, occupied_thresh=0.65, free_thresh=0.25),
                           out, default_flow_style=None, sort_keys=False)


# ---------------------------------------------------------------- order
def plan_order(lay, start=None, pairs=None):
    """-> (steps [(pick Entry, place Entry, path m)], total m, rejected face messages).
    pairs: green pair numbers in pick order; None = the layout's order; neither = best order."""
    start = start or lay.start
    pairs = list(pairs or lay.order)
    have = [p for p in PAIRS if f"G{p}" in lay.boxes and f"R{p}" in lay.boxes]
    for p in pairs:
        if p not in have:
            raise ValueError(f"pair {p}: the layout needs both a green and a red box {p}")
    if not (pairs or have):
        raise ValueError("no green + red pair in the layout")
    bad, cache = [], {}

    def usable(name, gone):
        if (name, gone) not in cache:
            cache[name, gone], why = lay.entries(name, gone)
            bad.extend(m for m in why if m not in bad)
        return cache[name, gone]

    def paths(gone):
        if gone not in cache:
            cache[gone] = Paths(lay, gone)
        return cache[gone]

    best, errors = None, []
    for order in [tuple(pairs)] if pairs else itertools.permutations([p for p in have if p not in lay.skip]):
        pos, steps, total, gone = start, [], 0.0, frozenset()
        for p in order:
            after = gone | {f"G{p}"}                      # this green box is on the forks
            picks, places = usable(f"G{p}", gone), usable(f"R{p}", after)
            if not picks or not places:
                name = f"G{p}" if not picks else f"R{p}"
                errors.append(f"box {name}: no usable face\n  " + "\n  ".join(m for m in bad if m.startswith(name)))
                break
            length, i, j = min((paths(gone).length(pos, (g.x, g.y)) + paths(after).length((g.x, g.y), (r.x, r.y)), i, j)
                               for i, g in enumerate(picks) for j, r in enumerate(places))
            if math.isinf(length):
                errors.append(f"no A* path for pair {p} (start position? a box blocks a door?)")
                break
            steps.append((picks[i], places[j], length))
            total, gone, pos = total + length, after, (places[j].x, places[j].y)
        else:
            if best is None or total < best[1]:
                best = (steps, total)
    if best is None:
        raise ValueError(errors[0])
    return best[0], best[1], bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--pairs", nargs="*", type=int, help="green pair numbers in run order, e.g. 7 3")
    ap.add_argument("--start", nargs=2, type=float, metavar=("X", "Y"))
    a = ap.parse_args()
    try:
        lay = Layout(a.layout)
        steps, total, bad = plan_order(lay, tuple(a.start) if a.start else None, a.pairs)
    except ValueError as e:
        print(f"[FAIL] {e}")
        return 1
    for msg in bad:
        print(msg)
    for n, (g, r, length) in enumerate(steps, 1):
        print(f"step {n}  ({length:.2f} m)\n  pick   {g}\n  place  {r}")
    print(f"total path {total:.2f} m, order {' '.join(str(g.box.pair) for g, _, _ in steps)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
