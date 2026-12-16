#!/usr/bin/env python3
"""
event3_run_v19.py - event3_run_v18 plus: RED box, tag k and tag k+1 both in view: use the one that faces us
(robot 12/15 18:53, R7: the box was turned, tag 7 was seen 54 deg off, tag 8 35 deg off; v18 used tag 7, got
"too close to turn", backed up, and lost it).

  Two faces of a box are 90 deg apart, so the two angles add up to about 90 deg (R7 on the video: 54.1 + 35.3 = 89.4).
  The angle = between the robot heading and "straight at this face", camera only (no MCL), 5 samples.

  Red box, at the entry (check_face):
    tag k seen with angle <= FACE_MAX (50 deg), or tag k not seen: nothing changes (v18).
    tag k seen with angle > FACE_MAX:
      tag k+1 seen too, angles add up to 90 +- SUM_TOL (15 deg): use the smaller angle. k+1 smaller: the box
          counts as turned and is stacked from the k+1 face (as v14 does when tag k is not seen at all).
      tag k+1 not seen, or the sum is wrong: back LOOK_BACK (10 cm) and measure again, at most LOOK_TRIES times
          (the other face is probably just cut by the picture edge, as R1 on 12/15 16:46). Last try: use the
          smaller angle if both were measured, else tag k as before.
  Green boxes: unchanged (only the slot faces, tag k, can be used).
The earlier straight-line-distance idea is in event3_run_v19_dist.py (not used).
UNTESTED on the robot.

    python3 event3_run_v19.py LAYOUT           # same arguments as v18
"""
import sys
import time

import event3_run_v18 as v18
import event3_run_v10 as v10
import event3_run_v6 as v6
import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out

FACE_MAX = 50.0                                 # deg: tag k seen more obliquely than this: look at k+1 too
SUM_TOL = 15.0                                  # deg: |a_k| + |a_k+1| should be 90
LOOK_BACK = 0.10                                # m
LOOK_TRIES = 2


class Run(v18.Run):
    def tag_angle(self, tag):
        """deg between the robot heading and 'straight at this face' (0 = faces us). None if not visible."""
        self.frame = f"tagCustom48h12:{tag}"
        try:
            rep, _ = self.tag(timeout=3.0, samples=5)
        except Abort:
            return None
        return abs(rep[0])

    def check_face(self, e, max_diff, label, around=False):
        k, other = e.tag, e.tag + 1
        if e.box.color == "red" and k in self.seen_tags():
            for n in range(LOOK_TRIES + 1):
                ak = self.tag_angle(k)
                if ak is None or ak <= FACE_MAX:
                    break
                ao = self.tag_angle(other) if other in self.seen_tags() else None
                last = n == LOOK_TRIES
                if ao is not None and (abs(ak + ao - 90.0) <= SUM_TOL or last):
                    out(f"{label:<10} [v19] tag {k} {ak:.0f} deg, tag {other} {ao:.0f} deg (sum {ak + ao:.0f}): "
                        f"use tag {other if ao < ak else k}")
                    if ao < ak:
                        self.look_n, self.cur, self.swap = 0, (e, max_diff, label), {}
                        return self.turned_box(e, other, max_diff, label, around)
                    break
                if last:
                    out(f"{label:<10} [v19] tag {k} is {ak:.0f} deg off and the other face is not usable: going on with tag {k}")
                    break
                why = "tag %d not seen" % other if ao is None else f"angles {ak:.0f} + {ao:.0f} do not add up to 90"
                out(f"{label:<10} [v19] tag {k} is {ak:.0f} deg off, {why}: back {LOOK_BACK * 100:.0f} cm "
                    f"and measure again ({n + 1} of {LOOK_TRIES})")
                self.soft(label, "back-up to look again", self.drive, -LOOK_BACK, v_max=st.V_SLOT)
                time.sleep(self.settle)
                if k not in self.seen_tags():
                    break
        return super().check_face(e, max_diff, label, around)


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    out(f"[v19] align mode: {v18.ALIGN_MODE}")
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
