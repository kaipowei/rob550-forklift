#!/usr/bin/env python3
"""
align_test_v1.py - one align + insert + lift on one box, with the robot's own code (12/15).
For A/B of the align back-up: ALIGN_MODE=old (stack_test_v10_1) or new (event3_run_v18 align).

    RUN=sim/mj/align_test_v1.py TAG=3 ALIGN_MODE=new SPAWN="x y deg" START="x y deg" bash run_v1.sh demo

Prints one RESULT line. Whether the box was really lifted is in the sim's own report at the end
(box line with "height"), and the wall push in "wall pushed in at most".
"""
import math
import os
import sys
import tempfile
import time

import rclpy

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import stack_test_v10_1 as st      # noqa: E402
import event3_run_v18             # noqa: E402,F401  (ALIGN_MODE=new: puts the v18 align in st.Runner)
from forklift_v5 import Forklift  # noqa: E402  (the sim's fake driver)

D_PICK = 0.086


def main():
    rclpy.init()
    r = st.Runner(tempfile.mkdtemp())
    r.d_stage, r.slant = 0.30, math.radians(30.0)
    while r.odom is None:
        time.sleep(0.1)
    fork = Forklift()
    fork.move_to("insert")
    tag = int(os.environ.get("TAG", "3"))
    t0 = time.time()
    try:
        otag = r.align(tag, "T")
        r.insert(otag, D_PICK, "T")
        fork.move_to("carry")
        time.sleep(1.0)
        res = "done"
    except st.Abort as e:
        res = f"ABORT {e}"
    print(f"RESULT mode={event3_run_v18.ALIGN_MODE} {res} time={time.time() - t0:.1f}s", flush=True)
    r.stop(0.5)
    r.ex.shutdown(timeout_sec=1.0)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
