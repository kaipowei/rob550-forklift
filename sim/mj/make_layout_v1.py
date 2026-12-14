#!/usr/bin/env python3
"""
make_layout_v1.py - boxes given in ARENA coordinates (like the competition figure) -> a layout in the
map frame of the SLAM map, bent the same way as the sim walls.

    python3 make_layout_v1.py ../arena_v2.yaml layouts/fig_v1.yaml

Box numbers (pair) are not in the figure: green and red boxes get 1, 3, 5, 7 in list order.
"""
import math
import os
import sys

import numpy as np
import yaml

import world_v1 as world

SLAM = os.path.join(world.REPO, "maps", "event3_slam_v1.yaml")


def main():
    arena_path, out = sys.argv[1], os.path.abspath(sys.argv[2])
    os.makedirs(os.path.dirname(out), exist_ok=True)
    arena = yaml.safe_load(open(arena_path))
    probe = out + ".probe"
    yaml.safe_dump(dict(map=os.path.abspath(SLAM), boxes=[]), open(probe, "w"))
    world.walls_in_map(probe)                       # fills world.NODES: fitted post position per grid node
    os.remove(probe)
    align = yaml.safe_load(open(os.path.splitext(SLAM)[0] + "_align.yaml"))["arena_to_map"]
    yaw, pitch = math.radians(align["yaw_deg"]), arena["grid"]["pitch"]

    def node(i, j):
        if (i, j) in world.NODES:
            return world.NODES[(i, j)]
        return world.transform(np.array([[i * pitch, j * pitch]]), align["x"], align["y"], yaw)[0]

    boxes, count = [], {"green": 0, "red": 0}
    for c in arena["crates"]["list"]:
        u, v = c["x"] / pitch, c["y"] / pitch
        i, j = min(int(u), 3), min(int(v), 3)
        u, v = u - i, v - j
        p = ((1 - u) * (1 - v) * node(i, j) + u * (1 - v) * node(i + 1, j)
             + (1 - u) * v * node(i, j + 1) + u * v * node(i + 1, j + 1))
        pair = 2 * count[c["color"]] + 1
        count[c["color"]] += 1
        boxes.append(dict(color=c["color"], pair=pair, x=round(float(p[0]), 3), y=round(float(p[1]), 3),
                          yaw_deg=round(c["yaw_deg"] + align["yaw_deg"], 1)))
    yaml.safe_dump(dict(map=os.path.relpath(SLAM, os.path.dirname(out)), box_size=0.10, start=[0.0, 0.0],
                        boxes=boxes), open(out, "w"), sort_keys=False)
    print(open(out).read())


if __name__ == "__main__":
    main()
