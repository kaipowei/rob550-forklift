#!/usr/bin/env python3
"""
event3_run_v9.py - event3_run_v8 with faster long drives only: --v 0.30 by default, turns up to
W_GOTO, acceleration ACCEL_GOTO. Align, insert, stack, back out and the fork are the same as v8.
UNTESTED on the robot (simulator at real time: 4/4 full runs, about 60 s faster than v8).

    python3 event3_run_v9.py LAYOUT            # same arguments as v8; --v overrides 0.30
"""
import sys

import event3_run_v8 as v8
import event3_run_v6 as v6
import stack_test_v10_1 as st

V_GOTO, W_GOTO, ACCEL_GOTO = 0.30, 1.4, 0.3     # m/s, rad/s, m/s^2 (v8: 0.20, 0.9, 0.2)


class Run(v8.Run):
    def follow(self, path, gyaw, v, settle, csv):
        old = st.W_MAX, st.ACCEL
        st.W_MAX, st.ACCEL = W_GOTO, ACCEL_GOTO
        try:
            return super().follow(path, gyaw, v, settle, csv)
        finally:
            st.W_MAX, st.ACCEL = old


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(V_GOTO)]
    sys.exit(v6.main())
