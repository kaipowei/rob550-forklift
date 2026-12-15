#!/usr/bin/env python3
"""
event3_run_v12.py - event3_run_v11 with gentle braking in straight drives. Seen on the robot 12/14 with
v10: the box slides forward when the robot brakes. drive() in stack_test_v10_1 limits only the speed-up;
braking is K_V * v (0.6 m/s^2 at 0.40 m/s). v12 also keeps v <= sqrt(2 * DECEL * distance left), so
braking is at most 2 * DECEL = 0.2 m/s^2. Slow moves (align, insert, back out) hardly change.
UNTESTED on the robot.

    python3 event3_run_v12.py LAYOUT           # same arguments as v11
"""
import math
import sys
import time

import event3_run_v11 as v11
import event3_run_v10 as v10
import event3_run_v6 as v6
import stack_test_v10_1 as st

DECEL = 0.1                                     # m/s^2; lower = gentler braking, longer brake distance


class Run(v11.Run):
    def drive(self, dist, yaw_hold=None, v_max=st.V_MAX):
        """stack_test_v10_1.drive with one more speed limit: sqrt(2 * DECEL * distance left)."""
        x0, y0, yaw0 = self.pose()
        hold = yaw0 if yaw_hold is None else yaw_hold
        ux, uy = math.cos(yaw0), math.sin(yaw0)
        t_end = time.time() + st.MOVE_TIMEOUT + v_max / DECEL    # braking takes longer now
        v_last = 0.0
        while True:
            x, y, yaw = self.pose()
            rem = dist - ((x - x0) * ux + (y - y0) * uy)    # signed distance still to go
            if abs(rem) < st.DIST_TOL or rem * dist < 0:
                break
            if time.time() > t_end:
                self.stop()
                raise st.Abort(f"drive timeout, {rem * 100:.1f} cm to go")
            brake = math.sqrt(2 * DECEL * abs(rem))         # new in v12
            v = math.copysign(max(min(st.K_V * abs(rem), v_max, brake), st.V_MIN), rem)
            if abs(v) > abs(v_last) + st.ACCEL * st.LOOP_DT:          # speed up limit, as before
                v = math.copysign(abs(v_last) + st.ACCEL * st.LOOP_DT, v)
            v_last = v
            w = max(min(st.K_HOLD * st.wrap(hold - yaw), st.W_MAX), -st.W_MAX)
            self.publish(v, w)
            time.sleep(st.LOOP_DT)
        self.stop()
        x, y, _ = self.pose()
        return (x - x0) * ux + (y - y0) * uy


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
