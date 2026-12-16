#!/usr/bin/env python3
"""
event3_run_v21.py - event3_run_v20 plus (Kaipo 12/15 night):

 1. EVEN tag asked, ODD tag seen: the same "box is turned 90 deg" handling as odd-asks-even. v14 only knew
    "tag k not seen, tag k+1 seen"; a red box entered on its even face (tag 6) with tag 5 in view stopped with
    "tag not visible ... camera sees [5]". Now the run turns the box in the A* map and aligns on the ODD face
    (tag 5, a normal face for stacking). Same retries as v15 (wait, look 15 deg left and right).
 2. force: [G5] in the layout -> planner event3_plan_v4 (drive in at any cost, may push a wall).

The v19 "tag looks too oblique" rule is not applied to even tags (it assumed the other face is tag + 1).
Everything else is v20. UNTESTED on the robot.

    python3 event3_run_v21.py LAYOUT           # same arguments as v20
"""
import math
import sys
import time

import event3_plan_v4 as plan4
import event3_run_v14 as v14
import event3_run_v20 as v20
import event3_run_v10 as v10
import event3_run_v6 as v6
import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out
import event3_plan_v1 as P1

v6.plan2 = plan4                                # planner with force (v4 includes the v3 risk marks)
TAG_WAIT, TAG_TURN = 3.0, 15.0                  # as v15


class Run(v20.Run):
    def check_face(self, e, max_diff, label, around=False):
        if e.tag % 2 == 1:
            return super().check_face(e, max_diff, label, around)
        myaw0 = self.map_pose()[2]                  # even tag: v15 retries, but the other face is tag - 1
        tries = [None, 0.0, TAG_TURN, -TAG_TURN]
        for i, turn in enumerate(tries):
            if i == 1:
                out(f"{label:<10} [tag] no tag at all; last seen: {self.tag_ages()}")
                out(f"{label:<10} [tag] wait {TAG_WAIT:.0f} s and look again")
                time.sleep(TAG_WAIT)
            elif i > 1:
                out(f"{label:<10} [tag] turn {turn:+.0f} deg and look")
                self.soft(label, "tag search turn", self.rotate_to, self.odom_yaw_for(myaw0 + math.radians(turn)))
                time.sleep(self.settle)
            try:
                got = self._face_even(e, max_diff, label, around)
                if i > 0:
                    out(f"{label:<10} [tag] found on try {i + 1}")
                return got
            except Abort as err:
                if "camera sees no tag" not in str(err) or i == len(tries) - 1:
                    raise

    def _face_even(self, e, max_diff, label, around):
        """v14.check_face for an even tag: the other face of the same box is tag - 1."""
        self.swap = {}
        try:
            tx, ty, nx, ny = self.measure_face(e.tag)
        except Abort as err:
            other = e.tag - 1
            seen = self.seen_tags()
            if other not in seen:
                raise Abort(f"{err}. Looking for tag {e.tag} ({e.box.name}), camera sees {seen or 'no tag'}")
            out(f"{label:<10} [v21] asked for tag {e.tag}, camera sees tag {other}: using the odd face")
            return self.turned_box(e, other, max_diff, label, around)
        fx, fy, _, _ = e.box.face(e.side)
        diff = math.hypot(tx - fx, ty - fy)
        out(f"{label:<10} tag {e.tag} face in map ({tx:.3f}, {ty:.3f}), layout ({fx:.3f}, {fy:.3f}), diff {diff * 100:.1f} cm")
        if diff > max_diff:
            raise Abort(f"tag {e.tag} is {diff * 100:.0f} cm from where {e.box.name} should be "
                        f"(limit {max_diff * 100:.0f} cm): wrong box or wrong layout, not inserting")
        if diff <= v14.UPDATE_MAX:
            self.move_box(e.box, tx - P1.FACE * nx, ty - P1.FACE * ny, math.atan2(ny, nx) - e.side * math.pi / 2, label)
        else:
            out(f"{label:<10} [warn] {diff * 100:.0f} cm off the layout: map NOT updated (limit {v14.UPDATE_MAX * 100:.0f} cm)")

    def turned_box(self, e, other, max_diff, label, around):
        """v14.turned_box for either parity: other = the tag seen instead of e.tag (k+1 or k-1)."""
        if other == e.tag + 1:
            return super().turned_box(e, other, max_diff, label, around)
        b = e.box
        tx, ty, nx, ny = self.measure_face(other)
        cx, cy = tx - P1.FACE * nx, ty - P1.FACE * ny
        diff = math.hypot(cx - b.x, cy - b.y)
        out(f"{label:<10} tag {e.tag} not seen but tag {other} is: {b.name} is turned 90 deg "
            f"(center {diff * 100:.1f} cm from the layout)")
        if diff > max_diff:
            raise Abort(f"tag {other} is {diff * 100:.0f} cm from where {b.name} should be: wrong box or wrong layout")
        self.move_box(b, cx, cy, math.atan2(ny, nx), label)                # odd tag faces are sides 0, 2
        if b.color == "red":
            self.swap = {e.tag: other}
            out(f"{label:<10} stacking from the tag {other} face (the stack ends up turned 90 deg)")
            return
        if around:
            raise Abort(f"{b.name}: still no slot face after going around once")
        lay, gone = self.sent
        good, bad = lay.entries(b.name, gone)
        if not good:
            raise Abort(f"{b.name} is turned 90 deg and no slot face can be reached: {'; '.join(bad)}")
        mx, my, _ = self.map_pose()
        new = min(good, key=lambda n: math.hypot(n.x - mx, n.y - my))
        out(f"{label:<10} going around to a slot face: {new}")
        self.soft(label, "back-up before going around", self.drive, -0.10, v_max=st.V_SLOT)
        a, csv = self.goto_args
        self.goto(new.x, new.y, new.yaw, f"{b.name} goto", a, csv)
        return self.check_face(new, max_diff, label, around=True)


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--max-diff" or a.startswith("--max-diff=") for a in sys.argv[1:]):
        sys.argv += ["--max-diff", str(v20.MAX_DIFF)]
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
