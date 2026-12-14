#!/usr/bin/env python3
"""
layout_v1.py - Event 3 layout (crates in the MAP frame) -> plan map for A*, entry poses, picture.

    python3 layout_v1.py ../maps/event3_layout_v1.yaml           # writes ../maps/event3_slam_v1_plan.* and _layout.png

Plan map = SLAM map + crates drawn as occupied (the lidar cannot see crates: 12 cm high, lidar 18.4 cm).
Used by navigation_node (A*) through start_nav_pipeline_v1.sh, and by map_sim_v1.py.
Also imported by event3_run_v1.py (entry poses) and map_sim_v1.py.
"""
import argparse
import math
import os

import numpy as np
import yaml
from scipy import ndimage

import hand_map_v1 as hm
from sim2d_v3 import rect

FACE = 0.05            # crate center -> tag face (crate 0.10 m)


class Layout:
    def __init__(self, path):
        self.path = path
        d = yaml.safe_load(open(path))
        self.dir = os.path.dirname(os.path.abspath(path))
        self.map_yaml = os.path.join(self.dir, d["map"])
        self.size = d.get("crate_size", 0.10)
        self.crates = {c["tag"]: dict(c, th=math.radians(c["yaw_deg"])) for c in d["crates"]}
        self.pairs = [tuple(p) for p in d["pairs"]]
        self.entry_d = {int(k): float(v) for k, v in d["entry_d"].items()}
        for pick, place in self.pairs:
            if pick % 2 != 1 or place % 2 != 0:
                raise ValueError(f"pair {pick}->{place}: pick must be odd, place even")

    def poly(self, tag):
        c = self.crates[tag]
        return rect(c["x"], c["y"], self.size, self.size, c["th"])

    def face(self, tag):
        """Tag face center and unit normal (pointing away from the crate), map frame."""
        c = self.crates[tag]
        nx, ny = math.cos(c["th"]), math.sin(c["th"])
        return c["x"] + FACE * nx, c["y"] + FACE * ny, nx, ny

    def entry(self, tag, d=None):
        """Robot pose (x, y, yaw) at distance d (robot center) from the tag face, facing the tag."""
        fx, fy, nx, ny = self.face(tag)
        d = self.entry_d[tag] if d is None else d
        return fx + d * nx, fy + d * ny, math.atan2(-ny, -nx)

    def plan_grid(self, skip=()):
        """SLAM occupancy + crates (except tags in skip). Returns (occ bool, known, res, ox, oy)."""
        occ, known, res, ox, oy = hm.load_map(self.map_yaml)
        occ = occ.copy()
        g = np.zeros(occ.shape, np.uint8)
        hm.fill_polys(g, [self.poly(t) for t in self.crates if t not in skip], res, ox, oy, 1)
        occ |= g.astype(bool)
        return occ, known | g.astype(bool), res, ox, oy


def clearance_map(occ, res):
    return ndimage.distance_transform_edt(~occ) * res


def write_plan_map(lay):
    occ, known, res, ox, oy = lay.plan_grid()
    grid = np.where(occ, hm.OCC, np.where(known, hm.FREE, hm.UNKNOWN)).astype(np.uint8)
    base = os.path.splitext(lay.map_yaml)[0] + "_plan"
    hm.save_map(base, grid, res, ox, oy)
    return base


def picture(lay, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    occ, known, res, ox, oy = hm.load_map(lay.map_yaml)
    clr = clearance_map(lay.plan_grid()[0], res)
    fig, ax = plt.subplots(figsize=(9, 9))
    ext = [ox, ox + occ.shape[1] * res, oy, oy + occ.shape[0] * res]
    ax.imshow(np.where(occ, 0, np.where(known, 1, .8)), cmap="gray", origin="lower", extent=ext)
    ax.contour(np.linspace(ext[0], ext[1], occ.shape[1]), np.linspace(ext[2], ext[3], occ.shape[0]), clr,
               levels=[0.20, 0.22], colors=["orange", "blue"], linewidths=0.6)
    for t, c in lay.crates.items():
        col = "green" if t % 2 else "darkred"
        ax.add_patch(Polygon(lay.poly(t), fc="none", ec=col, lw=2))
        ax.text(c["x"], c["y"], str(t), ha="center", va="center", color=col, fontsize=10, weight="bold")
        ex, ey, eyaw = lay.entry(t)
        ax.plot(ex, ey, "o", color=col)
        ax.annotate("", (ex + 0.1 * math.cos(eyaw), ey + 0.1 * math.sin(eyaw)), (ex, ey),
                    arrowprops=dict(arrowstyle="->", color=col))
    ax.set_title("layout: crates, entry poses (dot + arrow). orange = 0.20 m (A* limit), blue = 0.22 m (turn in place)")
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    a = ap.parse_args()
    lay = Layout(a.layout)
    base = write_plan_map(lay)
    png = os.path.splitext(a.layout)[0] + ".png"
    picture(lay, png)
    clr = clearance_map(lay.plan_grid()[0], hm.load_map(lay.map_yaml)[2])
    _, _, res, ox, oy = hm.load_map(lay.map_yaml)
    for t in lay.crates:
        ex, ey, eyaw = lay.entry(t)
        c = clr[int((ey - oy) / res), int((ex - ox) / res)]
        print(f"tag {t}: entry ({ex:.3f}, {ey:.3f}, {math.degrees(eyaw):.0f} deg)  clearance {c:.3f} m"
              + ("  <- below the A* limit 0.20" if c < 0.20 else ""))
    print(f"wrote {base}.pgm/.yaml and {png}")


if __name__ == "__main__":
    main()
