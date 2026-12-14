#!/usr/bin/env python3
"""
event3_run_v6.py - event3_run_v5 with event3_plan_v2: boxes close to a wall are approached in two steps
(A* to a stand point, turn, straight to the entry, turn to the box; leave the same way, backwards).

    python3 event3_run_v6.py maps/event3_layout_v5.yaml      # same arguments as v5

"virtual_walls: [[x1, y1, x2, y2], ...]" in the layout (map frame, m) is added to the A* map, so paths stay
away from a spot (e.g. a post the car clips). Without that line, and for boxes v1 / v5 can do, = v5. UNTESTED on the robot.
"""
import copy
import math
import sys
import time

import numpy as np

import event3_plan_v2 as plan2
import event3_run_v4 as v4
import event3_run_v5 as v5
import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out, wrap

def with_lines(lay, lines):
    """A copy of lay whose grid() also has the lines (1 cm thick) as obstacles."""
    j, i = np.indices(lay.slam_occ.shape)
    x, y = lay.ox + (i + 0.5) * lay.res, lay.oy + (j + 0.5) * lay.res
    add = np.zeros(lay.slam_occ.shape, bool)
    for x1, y1, x2, y2 in lines:
        dx, dy = x2 - x1, y2 - y1
        t = np.clip(((x - x1) * dx + (y - y1) * dy) / max(dx * dx + dy * dy, 1e-9), 0, 1)
        add |= np.hypot(x - x1 - t * dx, y - y1 - t * dy) <= 0.01
    new = copy.copy(lay)

    def grid(gone=()):
        occ, free = lay.grid(gone)
        return occ | add, free & ~add
    new.grid = grid
    return new


class Run(v5.Run):
    via = None                                   # the OutlineEntry we are standing at
    sent = None                                  # (layout, gone) of the last /map_plan

    def publish_map(self, lay, gone):
        self.sent = lay, set(gone)
        walls = getattr(lay, "virtual_walls", [])
        super().publish_map(with_lines(lay, walls) if walls else lay, gone)

    def plan(self, gx, gy, gyaw):
        try:
            return super().plan(gx, gy, gyaw)
        except Abort:
            lay, gone = self.sent
            if not lay.virtual_walls:
                raise
            out("           [warn] no path with the virtual walls: planning this drive without them")
            v5.Run.publish_map(self, lay, gone)
            try:
                return super().plan(gx, gy, gyaw)
            finally:
                self.publish_map(lay, gone)

    def goto(self, x, y, yaw, label, a, csv):
        super().goto(x, y, yaw, label, a, csv)
        e = plan2.VIA.get((round(x, 3), round(y, 3)))
        if not e:
            return
        t0 = time.time()
        mx, my, _ = self.map_pose()
        self.rotate_to(self.odom_yaw_for(math.atan2(e.ey - my, e.ex - mx)))
        time.sleep(a.settle)
        mx, my, _ = self.map_pose()
        self.drive(math.hypot(e.ex - mx, e.ey - my), v_max=st.V_SLOT)
        self.rotate_to(self.odom_yaw_for(e.face_yaw))
        time.sleep(a.settle)
        mx, my, _ = self.map_pose()
        out(f"{label:<10} stand -> entry: error {math.hypot(e.ex - mx, e.ey - my) * 100:.1f} cm  "
            f"{time.time() - t0:.1f} s")
        self.via = e

    def exit_back(self, label, otag=None):
        e, self.via = self.via, None
        if not e:
            return super().exit_back(label, otag)
        t0 = time.time()
        if otag is not None:                      # back along the insert line to the entry distance
            px, py, nx, ny = otag
            ox, oy, _ = self.pose()
            along = (ox - px) * nx + (oy - py) * ny
        else:
            fx, fy, nx, ny = e.box.face(e.side)
            mx, my, _ = self.map_pose()
            along = (mx - fx) * nx + (my - fy) * ny
        if along < e.d:
            self.drive(-(e.d - along), v_max=st.V_SLOT)
        time.sleep(self.settle)
        heading = math.atan2(e.ey - e.y, e.ex - e.x)
        self.rotate_to(self.odom_yaw_for(heading))
        time.sleep(self.settle)
        mx, my, _ = self.map_pose()
        back = (mx - e.x) * math.cos(heading) + (my - e.y) * math.sin(heading)
        moved = self.drive(-max(0.0, back), v_max=st.V_SLOT)
        out(f"{label:<10} back to the stand point: {-moved * 100:.1f} cm  {time.time() - t0:.1f} s")


def main():
    v5.Run, v5.plan = Run, plan2                  # v5.main uses these two names
    return v5.main()


if __name__ == "__main__":
    sys.exit(main())
