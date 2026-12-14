#!/usr/bin/env python3
"""
hand_map_v1.py - hand-made Event 3 map from the arena yaml, aligned to a SLAM map.

Why: the SLAM map (slam_toolbox, what the lidar really sees) is used by MCL. A* needs a clean map:
no unknown cells inside the arena, and the crates drawn in (crates are 12 cm high, below the lidar
at 18.4 cm, so they are never in the SLAM map). This tool draws the arena (posts, walls, crates)
from sim/arena_v2.yaml, finds the transform arena -> SLAM map, and writes:

    <out>_hand.pgm/.yaml     hand map in the SLAM map frame, walls and posts only (compare with SLAM)
    <out>_plan.pgm/.yaml     same + crates: give this to navigation_node (A*)
    <out>_overlay.png        SLAM map (gray) with the hand map on top (red), crates (green / red)
    <out>_align.yaml         transform arena -> map, scores, crate poses in the map frame

Run (laptop, in sim/):
    python3 hand_map_v1.py ../maps/event3_slam_v1.yaml                 # writes ../maps/event3_slam_v1_*
    python3 hand_map_v1.py ../maps/event3_slam_v1.yaml --guess 0.4 0.3 90   # optional start guess x y deg
    python3 hand_map_v1.py --test                                       # synthetic check, no files needed

Arena frame: origin = center of the bottom-left post, x right, y up (arena_v2.yaml).
Map files follow nav2 map_server: pgm 0 = occupied, 254 = free, 205 = unknown, origin = lower-left corner.
"""
import argparse
import math
import os

import numpy as np
import yaml
from scipy import ndimage, optimize

from sim2d_v3 import Arena, transform

HERE = os.path.dirname(os.path.abspath(__file__))
ARENA_YAML = os.path.join(HERE, "arena_v2.yaml")
EDGE_STEP = 0.01       # m between sampled points on obstacle edges
TRUNC = 0.10           # m: distances above this count as "no match" (robust score)
GOOD = 0.03            # m: a point within this of the other map counts as matched
FREE, OCC, UNKNOWN = 254, 0, 205


# ---------------------------------------------------------------- map files
def load_map(path):
    """nav2 map yaml -> (occupied bool grid with row 0 = bottom, resolution, origin x y)."""
    m = yaml.safe_load(open(path))
    img_path = m["image"] if os.path.isabs(m["image"]) else os.path.join(os.path.dirname(path), m["image"])
    img = read_pgm(img_path).astype(float)
    p = img / 255.0 if m.get("negate", 0) else (255.0 - img) / 255.0      # occupancy probability
    occ = p > m.get("occupied_thresh", 0.65)
    known = (p > m.get("occupied_thresh", 0.65)) | (p < m.get("free_thresh", 0.25))
    return np.flipud(occ), np.flipud(known), m["resolution"], m["origin"][0], m["origin"][1]


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    parts, i = [], 0
    while len(parts) < 4:                          # magic, width, height, maxval (skip comments)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            i = data.index(b"\n", i) + 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    i += 1
    w, h = int(parts[1]), int(parts[2])
    if parts[0] == b"P5":
        return np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)
    return np.array(data[i:].split(), dtype=np.uint8).reshape(h, w)   # P2 (ascii)


def save_map(base, grid, res, ox, oy):
    """grid: uint8, row 0 = bottom. Writes base.pgm and base.yaml (nav2 format)."""
    img = np.flipud(grid)
    with open(base + ".pgm", "wb") as f:
        f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode())
        f.write(img.astype(np.uint8).tobytes())
    meta = dict(image=os.path.basename(base) + ".pgm", mode="trinary", resolution=float(res),
                origin=[float(ox), float(oy), 0.0], negate=0, occupied_thresh=0.65, free_thresh=0.25)
    with open(base + ".yaml", "w") as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)


# ---------------------------------------------------------------- arena geometry
def edge_points(polys, step=EDGE_STEP):
    pts = []
    for poly in polys:
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            n = max(int(np.linalg.norm(b - a) / step), 1)
            t = np.linspace(0, 1, n, endpoint=False)[:, None]
            pts.append(a + t * (b - a))
    return np.vstack(pts)


def fill_polys(grid, polys, res, ox, oy, value):
    """Set every cell whose center is inside a convex polygon (map frame) to value."""
    h, w = grid.shape
    for poly in polys:
        x0, y0 = poly.min(axis=0)
        x1, y1 = poly.max(axis=0)
        i0, i1 = max(int((x0 - ox) / res) - 1, 0), min(int((x1 - ox) / res) + 2, w)
        j0, j1 = max(int((y0 - oy) / res) - 1, 0), min(int((y1 - oy) / res) + 2, h)
        if i0 >= i1 or j0 >= j1:
            continue
        xs = ox + (np.arange(i0, i1) + 0.5) * res
        ys = oy + (np.arange(j0, j1) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)
        inside = np.ones(X.shape, bool)
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            cross = (b[0] - a[0]) * (Y - a[1]) - (b[1] - a[1]) * (X - a[0])
            inside &= cross >= 0 if _ccw(poly) else cross <= 0
        grid[j0:j1, i0:i1][inside] = value


def _ccw(poly):
    x, y = poly[:, 0], poly[:, 1]
    return (np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))) > 0


def to_map(pts, T):
    x, y, th = T
    return transform(pts, x, y, th)


def thicken(poly, min_w):
    """Walls (0.5 cm) are thinner than one 1 cm cell: widen a rectangle to at least min_w per side."""
    c = poly.mean(axis=0)
    e1, e2 = poly[1] - poly[0], poly[2] - poly[1]
    l1, l2 = np.linalg.norm(e1), np.linalg.norm(e2)
    u, v = e1 / l1, e2 / l2
    a, b = max(l1, min_w) / 2, max(l2, min_w) / 2
    return np.array([c + a * u + b * v, c - a * u + b * v, c - a * u - b * v, c + a * u - b * v])


# ---------------------------------------------------------------- alignment
class Aligner:
    def __init__(self, occ, res, ox, oy):
        self.res, self.ox, self.oy = res, ox, oy
        self.dist = ndimage.distance_transform_edt(~occ) * res      # m to the nearest SLAM wall cell
        self.h, self.w = occ.shape

    def d_at(self, pts):
        i = np.floor((pts[:, 0] - self.ox) / self.res).astype(int)
        j = np.floor((pts[:, 1] - self.oy) / self.res).astype(int)
        ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        d = np.full(len(pts), TRUNC)
        d[ok] = np.minimum(self.dist[j[ok], i[ok]], TRUNC)
        return d

    def cost(self, T, pts):
        return self.d_at(to_map(pts, T)).mean()

    def search(self, pts, guess=None):
        """Coarse grid over yaw and translation (vectorized per yaw), then Nelder-Mead from the best
        few distinct starts. Returns [(cost, (x, y, yaw))], best first."""
        sub = pts[:: max(len(pts) // 300, 1)]
        c_arena = pts.mean(axis=0)
        if guess is not None:
            yaws = guess[2] + np.radians(np.arange(-20, 21, 2))
            txs = np.arange(guess[0] - 0.3, guess[0] + 0.31, 0.02)
            tys = np.arange(guess[1] - 0.3, guess[1] + 0.31, 0.02)
        else:
            yaws = np.radians(np.arange(0, 360, 3))
            txs = tys = None
        coarse = []
        for th in yaws:
            rot = transform(sub, 0, 0, th)
            if guess is None:                       # arena center anywhere inside the SLAM map
                cc = transform(c_arena[None], 0, 0, th)[0]
                cx = np.arange(self.ox, self.ox + self.w * self.res, 0.04) - cc[0]
                cy = np.arange(self.oy, self.oy + self.h * self.res, 0.04) - cc[1]
            else:
                cx, cy = txs, tys
            TX, TY = np.meshgrid(cx, cy)
            TX, TY = TX.ravel(), TY.ravel()
            for k in range(0, len(TX), 2000):       # chunks keep memory small
                X = rot[None, :, 0] + TX[k:k + 2000, None]
                Y = rot[None, :, 1] + TY[k:k + 2000, None]
                i = np.floor((X - self.ox) / self.res).astype(int)
                j = np.floor((Y - self.oy) / self.res).astype(int)
                ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
                d = np.full(X.shape, TRUNC)
                d[ok] = np.minimum(self.dist[j[ok], i[ok]], TRUNC)
                c = d.mean(axis=1)
                for m in np.argsort(c)[:5]:
                    coarse.append((float(c[m]), (float(TX[k + m]), float(TY[k + m]), float(th))))
        coarse.sort(key=lambda b: b[0])
        out, starts = [], []
        for c0, T0 in coarse:
            if any(abs(T0[0] - T[0]) < 0.15 and abs(T0[1] - T[1]) < 0.15 and
                   abs(math.remainder(T0[2] - T[2], 2 * math.pi)) < math.radians(10) for T in starts):
                continue                            # same basin as a start already used
            starts.append(T0)
            simplex = np.array(T0) + np.vstack([np.zeros(3), np.diag([0.02, 0.02, 0.03])])
            r = optimize.minimize(lambda v: self.cost(v, pts), np.array(T0), method="Nelder-Mead",
                                  options=dict(xatol=1e-4, fatol=1e-7, maxiter=800, initial_simplex=simplex))
            T1 = tuple(float(x) for x in r.x)
            if not any(math.hypot(T1[0] - T[0], T1[1] - T[1]) < 0.02 and
                       abs(math.remainder(T1[2] - T[2], 2 * math.pi)) < math.radians(2) for _, T in out):
                out.append((float(r.fun), T1))      # different starts can end in the same place
            if len(starts) >= 5:
                break
        out.sort(key=lambda b: b[0])
        return out


# ---------------------------------------------------------------- main work
def build(arena, slam_yaml, out_base, guess=None, log=print):
    occ, known, res, ox, oy = load_map(slam_yaml)
    al = Aligner(occ, res, ox, oy)
    obst = arena.obstacles()
    pts = edge_points(obst)
    cands = al.search(pts, guess)
    cost, T = cands[0]
    T = (T[0], T[1], math.remainder(T[2], 2 * math.pi))

    # scores: hand -> SLAM (are our walls in the SLAM map?) and SLAM -> hand (extra stuff in SLAM?)
    d_hand = al.d_at(to_map(pts, T))
    hand_mask = np.zeros_like(occ)
    fill_polys_mask(hand_mask, [to_map(p, T) for p in obst], res, ox, oy)
    d_to_hand = ndimage.distance_transform_edt(~hand_mask) * res
    d_slam = d_to_hand[occ]
    scores = dict(mean_dist_hand_to_slam_cm=round(float(np.mean(np.minimum(d_hand, TRUNC))) * 100, 2),
                  hand_points_within_3cm=round(float(np.mean(d_hand < GOOD)), 3),
                  slam_occupied_within_3cm_of_hand=round(float(np.mean(d_slam < GOOD)), 3) if d_slam.size else None)
    log(f"transform arena -> map: x {T[0]:.3f} m  y {T[1]:.3f} m  yaw {math.degrees(T[2]):.2f} deg  "
        f"(cost {cost * 100:.2f} cm)")
    for k, v in scores.items():
        log(f"  {k}: {v}")
    for c2, T2 in cands[1:3]:
        log(f"  next best: x {T2[0]:.3f}  y {T2[1]:.3f}  yaw {math.degrees(T2[2]):.1f} deg  cost {c2 * 100:.2f} cm"
            + ("   <- close to the best: check the overlay (symmetric arena?)" if c2 < cost * 1.3 else ""))

    # hand map and plan map, same grid as the SLAM map
    p, n = arena_extent(arena)
    hand = np.full(occ.shape, UNKNOWN, np.uint8)
    fill_polys(hand, [to_map(np.array([[0, 0], [n, 0], [n, n], [0, n]], float), T)], res, ox, oy, FREE)
    walls_map = [to_map(thicken(q, res * 1.01), T) for q in obst]
    fill_polys(hand, walls_map, res, ox, oy, OCC)
    plan = hand.copy()
    crates_out = []
    for c in arena.crates:
        fill_polys(plan, [to_map(c["poly"], T)], res, ox, oy, OCC)
        cx, cy = to_map(np.array([[c["x"], c["y"]]]), T)[0]
        crates_out.append(dict(name=c["name"], tag=c.get("tag"), color=c["color"], x=round(float(cx), 4),
                               y=round(float(cy), 4), yaw_deg=round(math.degrees(math.remainder(c["th"] + T[2], 2 * math.pi)), 2)))
    save_map(out_base + "_hand", hand, res, ox, oy)
    save_map(out_base + "_plan", plan, res, ox, oy)
    with open(out_base + "_align.yaml", "w") as f:
        yaml.safe_dump(dict(slam_map=os.path.basename(slam_yaml), arena=os.path.basename(ARENA_YAML),
                            arena_to_map=dict(x=round(T[0], 4), y=round(T[1], 4), yaw_deg=round(math.degrees(T[2]), 3)),
                            scores=scores, crates_in_map=crates_out), f, sort_keys=False)
    overlay(out_base + "_overlay.png", occ, known, res, ox, oy, walls_map,
            [(to_map(c["poly"], T), c["color"], c.get("tag")) for c in arena.crates], T, scores)
    log(f"wrote {out_base}_hand.*, _plan.*, _align.yaml, _overlay.png")
    return T, scores


def fill_polys_mask(mask, polys, res, ox, oy):
    g = np.zeros(mask.shape, np.uint8)
    fill_polys(g, [thicken(q, res * 1.01) for q in polys], res, ox, oy, 1)
    mask |= g.astype(bool)


def arena_extent(arena):
    p = arena.size / 4
    return p, arena.size


def overlay(path, occ, known, res, ox, oy, walls_map, crates, T, scores):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    img = np.where(occ, 0.0, np.where(known, 1.0, 0.8))
    ext = [ox, ox + occ.shape[1] * res, oy, oy + occ.shape[0] * res]
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(img, cmap="gray", origin="lower", extent=ext, vmin=0, vmax=1)
    for q in walls_map:
        ax.add_patch(Polygon(q, closed=True, fc=(1, 0, 0, 0.45), ec="red", lw=0.6))
    for q, color, tag in crates:
        ax.add_patch(Polygon(q, closed=True, fc="none", ec="green" if color == "green" else "darkred", lw=1.5))
        if tag is not None:
            ax.text(*q.mean(axis=0), str(tag), ha="center", va="center", fontsize=8)
    o = to_map(np.array([[0.0, 0.0], [0.2, 0.0]]), T)
    ax.annotate("", o[1], o[0], arrowprops=dict(arrowstyle="->", color="blue"))
    ax.set_title(f"SLAM map (gray/black) + hand map (red)\n"
                 f"hand within 3 cm: {scores['hand_points_within_3cm']}, "
                 f"SLAM within 3 cm of hand: {scores['slam_occupied_within_3cm_of_hand']}")
    ax.set_aspect("equal")
    fig.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- self test
def self_test():
    """Fake a SLAM map: hand map moved by a known transform, 1 cm grid, a little noise and a gap."""
    import tempfile
    arena = Arena(ARENA_YAML)
    T_true = (0.37, -0.21, math.radians(93.0))
    res, ox, oy = 0.01, -2.6, -0.8
    occ = np.zeros((360, 340), bool)           # whole arena inside (no index wrap-around)
    rng = np.random.default_rng(0)
    pts = to_map(edge_points(arena.obstacles(), 0.005), T_true) + rng.normal(0, 0.006, (1, 2))
    pts = pts[rng.random(len(pts)) > 0.15]                          # 15 % of the wall not seen
    i = ((pts[:, 0] - ox) / res).astype(int)
    j = ((pts[:, 1] - oy) / res).astype(int)
    occ[j, i] = True
    tmp = tempfile.mkdtemp()
    save_map(os.path.join(tmp, "fake"), np.where(occ, OCC, FREE).astype(np.uint8), res, ox, oy)
    T, scores = build(arena, os.path.join(tmp, "fake.yaml"), os.path.join(tmp, "fake"))
    ex, ey = T[0] - T_true[0], T[1] - T_true[1]
    eth = math.degrees(math.remainder(T[2] - T_true[2], 2 * math.pi))
    ok = math.hypot(ex, ey) < 0.015 and abs(eth) < 1.0
    print(f"self test: error {math.hypot(ex, ey) * 100:.2f} cm, {eth:.2f} deg -> {'PASS' if ok else 'FAIL'}"
          f"   (files in {tmp})")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("slam_yaml", nargs="?", help="nav2 map yaml saved by map_saver_cli")
    ap.add_argument("--arena", default=ARENA_YAML)
    ap.add_argument("--out", help="output base path (default: next to the SLAM map)")
    ap.add_argument("--guess", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"),
                    help="arena origin in the map frame (speeds up and avoids a wrong symmetric match)")
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    if a.test:
        return self_test()
    if not a.slam_yaml:
        ap.error("give the SLAM map yaml, or --test")
    guess = None if a.guess is None else (a.guess[0], a.guess[1], math.radians(a.guess[2]))
    out = a.out or os.path.splitext(a.slam_yaml)[0]
    build(Arena(a.arena), a.slam_yaml, out, guess)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
