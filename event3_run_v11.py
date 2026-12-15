#!/usr/bin/env python3
"""
event3_run_v11.py - event3_run_v10, but after a two-step pick / place the robot backs toward the stand
point itself, not straight along the planned heading. A box that is some cm off the layout moves the
robot sideways while aligning; v10 and older keep that offset and can end too close to a wall, then
there is "no path" (seen on the robot 12/14, box 7 cm off). The turn and the straight back are checked
against the map first; not safe = the old way. UNTESTED on the robot.

    python3 event3_run_v11.py LAYOUT           # same arguments as v10
"""
import math
import sys
import time

import event3_run_v10 as v10
import event3_run_v6 as v6
import event3_plan_v2 as P2
import stack_test_v10_1 as st
from stack_test_v10_1 import out, wrap

SIDE_LIMIT = 0.04                               # m beside the planned line before aiming is used

class Run(v10.Run):
    def exit_back(self, label, otag=None):
        e, self.via = self.via, None
        if not e:
            return super().exit_back(label, otag)
        t0 = time.time()
        if otag is not None:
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
        mx, my, myaw = self.map_pose()
        heading = math.atan2(my - e.y, mx - e.x)             # front points away from the stand point
        back = math.hypot(mx - e.x, my - e.y)
        lay, gone = self.sent                                # walls + boxes still standing
        occ, _ = lay.grid(set(gone) | {e.box.name})
        pts = lay._points(occ)
        turn = wrap(heading - myaw)
        poses = [(mx, my, myaw + turn * k / 20) for k in range(21)]
        poses += [(mx + (e.x - mx) * k / 20, my + (e.y - my) * k / 20, heading) for k in range(21)]
        room = P2.gap(pts, poses)
        planned = math.atan2(e.ey - e.y, e.ex - e.x)
        side = abs(-(mx - e.x) * math.sin(planned) + (my - e.y) * math.cos(planned))   # beside the planned line
        ok = side > SIDE_LIMIT and room >= P2.MARGIN
        why = "USE IT" if ok else ("small, planned heading" if side <= SIDE_LIMIT else "not safe, planned heading")
        out(f"{label:<10} {side * 100:.1f} cm beside the planned line; aimed turn {math.degrees(wrap(heading - planned)):+.0f} "
            f"deg, room {room * 100:.1f} cm -> {why}")
        if not ok:
            heading = planned
            back = max(0.0, (mx - e.x) * math.cos(heading) + (my - e.y) * math.sin(heading))
        self.rotate_to(self.odom_yaw_for(heading))
        time.sleep(self.settle)
        moved = self.drive(-back, v_max=st.V_SLOT)
        mx, my, _ = self.map_pose()
        out(f"{label:<10} back to the stand point: {-moved * 100:.1f} cm, now {math.hypot(mx - e.x, my - e.y) * 100:.1f} cm "
            f"from it  {time.time() - t0:.1f} s")


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
