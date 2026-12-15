#!/usr/bin/env python3
"""
event3_run_v18.py - event3_run_v17 plus two changes (12/15):

  ALIGN  Fix only the long back-up of stack_test_v10_1 align (G7 pushed the wall 18 cm, 12/15).
         v10_1: if the slant run-up is short, straight back along the heading first. Backing along the
         heading makes the lateral grow too, so the slant stays large: the back-up buys nothing.
         v18: if v10_1 would back up at most BACK_MAX, everything is exactly v10_1 (normal cases).
         If more: no long back-up. Back only to TURN_SAFE if closer, then turn, drive straight to the
         point on the normal (at the current distance, 24 to 30 cm), turn square to the tag.
         ALIGN_MODE=old (environment) keeps the old way, for A/B tests in the sim.
  FORCE  Stacking on a red box only (label starts with R): if align fails (drive timeout, too close,
         tag lost, ...) and the tag was measured at least once, stack with the last measured tag anyway.
         If the insert stops early (drive timeout) less than FORCE_GAP short, release there.
         The rules do not ask the two boxes to be lined up; the box only has to stay on top.
UNTESTED on the robot.

    python3 event3_run_v18.py LAYOUT           # same arguments as v17
"""
import math
import os
import sys
import time

import event3_run_v17 as v17
import event3_run_v10 as v10
import event3_run_v6 as v6
import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out, wrap, line

BACK_MAX = 0.05         # m: v10_1 back-up up to this: keep v10_1 exactly (normal cases unchanged)
TURN_SAFE = 0.24        # m: v18 path: closer than this to the tag (along the normal): back to here first, then turn
FORCE_GAP = 0.035       # m: red insert stopped this close to its goal: release anyway (box is 10 cm wide)
ALIGN_MODE = os.environ.get("ALIGN_MODE", "new")


def align_new(self, tag, label):
    """v18: stack_test_v10_1 Runner.align; only a back-up longer than BACK_MAX is replaced."""
    self.frame = f"tagCustom48h12:{tag}"
    for rnd in range(1, st.ALIGN_ROUNDS + 2):
        t0 = time.time()
        rep, otag = self.measure_centered()
        ok = abs(rep[1]) < st.ALIGN_LAT_CM and abs(rep[0]) < st.ALIGN_ANGLE
        if rnd > st.ALIGN_ROUNDS:
            line(f"{label} align end", rep, t0, "  [aligned]" if ok else
                 f"  [NOT aligned after {st.ALIGN_ROUNDS} rounds, inserting anyway]")
            self.log_tag(otag)
            return otag
        line(f"{label} align {rnd}", rep, t0, "  [aligned]" if ok else "")
        self.log_tag(otag)
        if ok:
            return otag
        px, py, nx, ny = otag
        th_n = math.atan2(-ny, -nx)                 # odom heading that faces the tag
        rx, ry, ryaw = self.pose()
        along = (rx - px) * nx + (ry - py) * ny
        lat = abs(-(rx - px) * ny + (ry - py) * nx)
        if along < st.D_NO_TURN:                    # as v10_1 (v13 backs 5 cm and tries again)
            raise Abort(f"along {along:.3f} m < {st.D_NO_TURN:.2f} m: fork may be in the slot, will not turn")
        need = lat / math.tan(self.slant)
        back_old = st.D_MIN_LINE - (along - need)   # what v10_1 would back up
        backed = 0.0
        if back_old <= BACK_MAX:                    # normal case: exactly v10_1
            if back_old > 0:
                backed = self.drive(-back_old)
                rx, ry, _ = self.pose()
                along = (rx - px) * nx + (ry - py) * ny
            t_along = max(min(self.d_stage, along - need), st.D_MIN_LINE)
            how = "slant"
        else:                                       # v18: no long back-up; straight sideways onto the normal
            if along < TURN_SAFE:                   # too close to turn: back only to TURN_SAFE
                c = max(math.cos(wrap(ryaw - th_n)), 0.5)
                backed = self.drive(-((TURN_SAFE - along) / c + 0.005), v_max=st.V_SLOT)
                rx, ry, _ = self.pose()
                along = (rx - px) * nx + (ry - py) * ny
            t_along = max(min(self.d_stage, along), st.D_MIN_LINE)
            how = f"[v18] straight (v10_1 would back {back_old * 100:.1f} cm)"
        moved = self.go_to_point(px + t_along * nx, py + t_along * ny)
        self.rotate_to(th_n)
        out(f"{'':<12} -> back-up {backed * 100:.1f} cm, onto normal at {t_along:.3f} m "
            f"(moved {moved * 100:.1f} cm, {how})  {time.time() - t0:5.1f} s")


if ALIGN_MODE != "old":
    st.Runner.align = align_new                 # the v13 / v14 / v17 wrappers still run around it


class Run(v17.Run):
    last_otag = None

    def log_tag(self, otag):
        self.last_otag = otag
        super().log_tag(otag)

    def align(self, tag, label):
        self.last_otag = None
        try:
            return super().align(tag, label)
        except Abort as e:
            if not label.startswith("R") or self.last_otag is None:
                raise
            out(f"{label:<12} [force] align failed ({e}): stacking with the last measured tag anyway")
            return self.last_otag

    def insert(self, otag, d, label):
        try:
            return super().insert(otag, d, label)
        except Abort as e:
            if not label.startswith("R"):
                raise
            px, py, nx, ny = otag
            x, y, _ = self.pose()
            gap = (x - px) * nx + (y - py) * ny - d
            if gap > FORCE_GAP:
                raise
            out(f"{label:<12} [force] insert stopped {gap * 100:.1f} cm short ({e}): releasing here")


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    out(f"[v18] align mode: {ALIGN_MODE}")
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
