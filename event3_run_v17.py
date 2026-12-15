#!/usr/bin/env python3
"""
event3_run_v17.py - event3_run_v15 plus two guards for one edge case (robot 12/15 16:46, R1 stack):
the box was 13 cm closer than the web page, tag 1 (the facing face) was cut by the picture edge, tag 2 (a side
face, seen 75 deg off) was seen, so v14 decided "turned 90 deg", used tag 2, backed three times (too close to
turn), and then only tag 1 was visible: the run stopped.

  LOOK   Tag k not seen, tag k+1 seen: the angle between the robot heading and that face decides.
         k+1 facing us (angle <= FACE_MAX): the box really is turned, as v14.
         k+1 seen more obliquely (a side face): the box is not turned, tag k is just out of view:
         back LOOK_BACK and look again (at most LOOK_TRIES times), then fall back to the v14 decision.
  SWAP   Aligning on tag k+1 and it is lost but tag k is visible: use tag k (measure it, put the box in the
         map the normal way, align again).
Cases that already worked (tag k seen, or a box really turned about 90 deg facing us) take the same path as v15.
UNTESTED on the robot.

    python3 event3_run_v17.py LAYOUT           # same arguments as v15
"""
import math
import sys
import time

import event3_run_v14 as v14
import event3_run_v15 as v15
import event3_run_v10 as v10
import event3_run_v6 as v6
import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out

FACE_MAX = 50.0                                 # deg: k+1 seen more obliquely than this = a side face
LOOK_BACK = 0.10                                # m: back this far, then look for tag k again
LOOK_TRIES = 2


class Run(v15.Run):
    look_n = 0
    cur = None

    def check_face(self, e, max_diff, label, around=False):
        self.look_n = 0
        self.cur = (e, max_diff, label)
        return super().check_face(e, max_diff, label, around)

    def face_angle(self, tag):
        """deg between the robot heading and 'straight at this face' (0 = it faces us, 90 = edge on)."""
        _, _, nx, ny = self.measure_face(tag)
        _, _, myaw = self.map_pose()
        dot = -(nx * math.cos(myaw) + ny * math.sin(myaw))
        return math.degrees(math.acos(max(-1.0, min(1.0, dot))))

    def turned_box(self, e, other, max_diff, label, around):
        ang = self.face_angle(other)
        if ang > FACE_MAX and self.look_n < LOOK_TRIES:
            self.look_n += 1
            out(f"{label:<10} [look] tag {other} is seen {ang:.0f} deg off (a side face): tag {e.tag} is probably "
                f"out of view, the box is not turned. Back {LOOK_BACK * 100:.0f} cm and look again "
                f"({self.look_n} of {LOOK_TRIES})")
            self.soft(label, "back-up to look again", self.drive, -LOOK_BACK, v_max=st.V_SLOT)
            time.sleep(self.settle)
            return v15.Run.check_face(self, e, max_diff, label, around)
        out(f"{label:<10} [look] tag {other} is seen {ang:.0f} deg off: " +
            ("it faces us, the box is turned" if ang <= FACE_MAX else "still a side face, going on as v14"))
        return super().turned_box(e, other, max_diff, label, around)

    def align(self, tag, label):
        try:
            return super().align(tag, label)
        except Abort as err:
            if not self.swap or "tag not visible" not in str(err) or self.cur is None:
                raise
            e, max_diff, lab = self.cur
            if e.tag not in self.seen_tags():
                raise
            out(f"{label:<10} [look] tag {self.swap[e.tag]} is lost but tag {e.tag} is visible: using tag {e.tag}")
            self.swap = {}
            v14.Run.check_face(self, e, max_diff, lab)      # tag k: the box goes into the map the normal way
            return super().align(tag, label)


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
