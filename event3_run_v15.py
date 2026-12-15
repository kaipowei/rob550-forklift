#!/usr/bin/env python3
"""
event3_run_v15.py - event3_run_v14 plus one thing (robot 12/15 13:08: at the R7 entry the camera gave no tag
at all for 10 s and the run stopped; a still test right after saw tag 7 and tag 8, /detections delay 0.012 s):

  TAG  At a box entry, if the camera sees no tag at all (not k, not k+1):
         1. print when each tag 1 to 8 was last seen (any age), to find the cause next time,
         2. wait TAG_WAIT and look again,
         3. turn +TAG_TURN deg and look, then -TAG_TURN deg (from the first heading) and look.
       A tag found = go on as usual (a turned box still goes the v14 way). Nothing after all = stop as before.
       Runs where the tag is seen the first time do exactly what v14 does.
UNTESTED on the robot.

    python3 event3_run_v15.py LAYOUT           # same arguments as v14
"""
import math
import sys
import time

from rclpy.time import Time

import event3_run_v14 as v14
import event3_run_v10 as v10
import event3_run_v6 as v6
from stack_test_v10_1 import Abort, out

TAG_WAIT = 3.0                                  # s: wait before looking again
TAG_TURN = 15.0                                 # deg: look left and right this much


class Run(v14.Run):
    def check_face(self, e, max_diff, label, around=False):
        myaw0 = self.map_pose()[2]
        tries = [None, 0.0, TAG_TURN, -TAG_TURN]    # None = first look; 0 = wait and look again; else turn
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
                got = super().check_face(e, max_diff, label, around)
                if i > 0:
                    out(f"{label:<10} [tag] found on try {i + 1}")
                return got
            except Abort as err:
                if "camera sees no tag" not in str(err) or i == len(tries) - 1:
                    raise

    def tag_ages(self):
        """'k: age s' for every tag 1 to 8 the TF buffer has, any age."""
        now, ages = self.n.get_clock().now(), []
        for k in range(1, 9):
            try:
                tf = self.buf.lookup_transform("base_footprint", f"tagCustom48h12:{k}", Time())
            except Exception:
                continue
            ages.append(f"{k}: {(now - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9:.1f} s ago")
        return ", ".join(ages) or "never (no tag in the TF buffer)"


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
