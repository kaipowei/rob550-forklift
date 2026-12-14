#!/usr/bin/env python3
"""
event3_run_v8.py - event3_run_v7, but no straight drive longer than MAX_SEG: longer A* segments get
extra points on the same line, and the robot stops there, aims again with the localization and goes on.
A 2 m straight drive that is 2 deg off ends 7 cm to the side, more than the room to a wall.
UNTESTED on the robot.

    python3 event3_run_v8.py LAYOUT            # same arguments as v7 / v6 / v5
"""
import math
import sys

import event3_run_v7  # noqa: F401           # selects planner v3 (wall risk marks)
import event3_run_v6 as v6

MAX_SEG = 1.0                                # m


class Run(v6.Run):
    def follow(self, path, gyaw, v, settle, csv):
        x0, y0, _ = self.map_pose()
        pts = []
        for x, y, th in path:
            n = max(1, math.ceil(math.hypot(x - x0, y - y0) / MAX_SEG))
            pts += [(x0 + (x - x0) * k / n, y0 + (y - y0) * k / n, th) for k in range(1, n + 1)]
            x0, y0 = x, y
        return super().follow(pts, gyaw, v, settle, csv)


v6.Run = Run                                 # v6.main takes the class from this name

if __name__ == "__main__":
    sys.exit(v6.main())
