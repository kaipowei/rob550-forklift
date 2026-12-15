#!/usr/bin/env python3
"""
event3_run_v13.py - event3_run_v12 with two changes in the alignment (seen on the robot 12/15: "D 21.8 cm
< 22 cm: fork may be in the slot, will not turn" stopped the run by 2 mm):
  1. D_NO_TURN (closest the robot may turn in place to the tag) 0.22 m -> 0.215 m.
  2. If align() still stops for that reason, drive straight back BACK_CM (5 cm) and align again, at most
     BACK_TRIES times (15 cm in all); after that it stops as before. Straight back is the way out of a slot. The space behind is NOT checked (Kaipo's choice); if the
     back-up is blocked and times out, it aligns again anyway.
  3. Escapes no longer care about the space behind (Kaipo: no penalty for touching, walls can be pushed):
     - single-step exit (v4 exit_back): the search for a turn point behind used to stop where the line
       came closer than LINE_CLEAR (11 cm) to an obstacle, then "no turn point behind: turning here".
       Now it only stops where the line runs into an obstacle (center within INSIDE 3 cm).
     - two-step exit (v11): aims at the stand point whenever the robot is more than SIDE_LIMIT beside the
       planned line, also when the turn / back-up would touch something.
     - every back-up and turn of an escape that is blocked (drive / rotate timeout) is logged and the
       run goes on, it does not stop.
UNTESTED on the robot.

    python3 event3_run_v13.py LAYOUT           # same arguments as v12
"""
import math
import sys
import time

import numpy as np

import event3_run_v12 as v12
import event3_run_v11 as v11
import event3_run_v10 as v10
import event3_run_v6 as v6
import event3_run_v4 as v4
import event3_plan_v2 as P2
import stack_test_v10_1 as st
from stack_test_v10_1 import out, wrap

D_NO_TURN = 0.215                               # m (v12: 0.22)
BACK_CM = 5.0                                   # cm straight back before aligning again
BACK_TRIES = 3

st.D_NO_TURN = D_NO_TURN                        # used by measure_centered() and align() at run time


INSIDE = 0.03                                   # m: the line behind runs into an obstacle (center this close)


def choose_back(c, s):
    """Index into s (metres behind) to back up to, and whether it is a point with TURN_CLEAR.
    v4: the loop also stopped where the 13 cm behind a point had clearance < LINE_CLEAR. v13: it does not."""
    best = pick = None
    for k, sk in enumerate(s):
        if sk > v4.MAX_BACK:
            break
        if sk > 0.03 and c[k] < INSIDE:
            break
        if sk >= v4.MIN_BACK and (best is None or c[k] > c[best]):
            best = k
        if sk >= v4.MIN_BACK and c[k] >= v4.TURN_CLEAR:
            pick = k
            break
    return (pick if pick is not None else best), pick is not None


class Run(v12.Run):
    def soft(self, label, what, fn, *a, **kw):
        """Run a back-up or turn; if it is blocked (timeout) say so and go on."""
        try:
            return fn(*a, **kw)
        except st.Abort as e:
            out(f"{label:<10} {what} did not finish ({e}), going on")
            return 0.0

    def exit_back(self, label, otag=None):
        e, self.via = self.via, None
        t0 = time.time()
        if e:                                                    # two-step pick / place (as v11)
            if otag is not None:
                px, py, nx, ny = otag
                ox, oy, _ = self.pose()
                along = (ox - px) * nx + (oy - py) * ny
            else:
                fx, fy, nx, ny = e.box.face(e.side)
                mx, my, _ = self.map_pose()
                along = (mx - fx) * nx + (my - fy) * ny
            if along < e.d:
                self.soft(label, "back out", self.drive, -(e.d - along), v_max=st.V_SLOT)
            time.sleep(self.settle)
            mx, my, myaw = self.map_pose()
            heading = math.atan2(my - e.y, mx - e.x)             # front points away from the stand point
            back = math.hypot(mx - e.x, my - e.y)
            lay, gone = self.sent
            occ, _ = lay.grid(set(gone) | {e.box.name})
            pts = lay._points(occ)
            turn = wrap(heading - myaw)
            poses = [(mx, my, myaw + turn * k / 20) for k in range(21)]
            poses += [(mx + (e.x - mx) * k / 20, my + (e.y - my) * k / 20, heading) for k in range(21)]
            room = P2.gap(pts, poses)
            planned = math.atan2(e.ey - e.y, e.ex - e.x)
            side = abs(-(mx - e.x) * math.sin(planned) + (my - e.y) * math.cos(planned))
            ok = side > v11.SIDE_LIMIT                           # v13: room is only logged
            out(f"{label:<10} {side * 100:.1f} cm beside the planned line; aimed turn "
                f"{math.degrees(wrap(heading - planned)):+.0f} deg, room {room * 100:.1f} cm -> "
                f"{'aim at the stand point' if ok else 'small, planned heading'}")
            if not ok:
                heading = planned
                back = max(0.0, (mx - e.x) * math.cos(heading) + (my - e.y) * math.sin(heading))
            self.soft(label, "turn", self.rotate_to, self.odom_yaw_for(heading))
            time.sleep(self.settle)
            moved = self.soft(label, "back to the stand point", self.drive, -back, v_max=st.V_SLOT)
            mx, my, _ = self.map_pose()
            out(f"{label:<10} back to the stand point: {-moved * 100:.1f} cm, now "
                f"{math.hypot(mx - e.x, my - e.y) * 100:.1f} cm from it  {time.time() - t0:.1f} s")
            return
        if otag is not None:                                     # single-step exit (v4)
            px, py, nx, ny = otag
            ox, oy, _ = self.pose()
            along = (ox - px) * nx + (oy - py) * ny
            if along < v4.RETRACE_D:
                moved = self.soft(label, "retrace", self.drive, -(v4.RETRACE_D - along), v_max=st.V_SLOT)
                out(f"{label:<10} retrace {-moved * 100:.1f} cm along the insert line (was {along:.3f} m from the tag)")
            time.sleep(self.settle)
        mx, my, myaw = self.map_pose()
        s = np.arange(0.0, v4.MAX_BACK + 0.13, 0.01)
        c = self.clearance(np.stack([mx - s * math.cos(myaw), my - s * math.sin(myaw)], axis=1))
        k, found = choose_back(c, s)
        if k is None:                                            # nothing found: back up the minimum anyway
            out(f"{label:<10} no turn point behind (clearance here {c[0] * 100:.1f} cm): backing {v4.MIN_BACK * 100:.0f} cm anyway")
            self.soft(label, "back-up", self.drive, -v4.MIN_BACK)
            return
        moved = self.soft(label, "back-up", self.drive, -float(s[k]))
        out(f"{label:<10} back {-moved * 100:.1f} cm to clearance {c[k] * 100:.1f} cm"
            + ("" if found else f" (best found, below {v4.TURN_CLEAR * 100:.0f} cm)")
            + f"  {time.time() - t0:.1f} s")

    def align(self, tag, label):
        for k in range(BACK_TRIES + 1):
            try:
                return super().align(tag, label)
            except st.Abort as e:
                if "fork may be in the slot" not in str(e) or k == BACK_TRIES:
                    raise
                st.out(f"{label:<12} too close to turn ({e}): straight back {BACK_CM:.0f} cm, "
                       f"then align again (try {k + 1} of {BACK_TRIES})")
                try:                                    # no check of the space behind: back up anyway
                    moved = self.drive(-BACK_CM / 100.0, v_max=st.V_SLOT)
                except st.Abort as e2:                  # blocked (drive timeout): go on and align again
                    moved = 0.0
                    st.out(f"{label:<12} back-up did not finish ({e2}), aligning again anyway")
                st.time.sleep(self.settle)
                st.out(f"{label:<12} backed {-moved * 100:.1f} cm")


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
