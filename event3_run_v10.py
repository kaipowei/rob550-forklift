#!/usr/bin/env python3
"""
event3_run_v10.py - event3_run_v9 with faster long drives: --v 0.40 by default, turns up to 1.8 rad/s
with gain 3.0, acceleration 0.4. Align, insert, stack, back out and the fork are the same as v9.
UNTESTED on the robot. The version that worked on the robot is v9 (tag event3-v9-good).

    python3 event3_run_v10.py LAYOUT           # same arguments as v9; --v overrides 0.40
"""
import sys

import event3_run_v7  # noqa: F401              # selects planner v3 (wall risk marks)
import event3_run_v8 as v8
import event3_run_v6 as v6
import stack_test_v10_1 as st

V_GOTO, W_GOTO, K_W_GOTO, ACCEL_GOTO = 0.40, 1.8, 3.0, 0.4   # v9: 0.30, 1.4, 2.0, 0.3


class Run(v8.Run):
    def follow(self, path, gyaw, v, settle, csv):
        old = st.W_MAX, st.K_W, st.ACCEL
        st.W_MAX, st.K_W, st.ACCEL = W_GOTO, K_W_GOTO, ACCEL_GOTO
        try:
            return super().follow(path, gyaw, v, settle, csv)
        finally:
            st.W_MAX, st.K_W, st.ACCEL = old


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(V_GOTO)]
    sys.exit(v6.main())
