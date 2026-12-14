#!/usr/bin/env python3
"""
rot_test_v1.py - how much does a turn in place overshoot? Uses the robot code's own rotate_to.

    sim ../../sim/mj/rot_test_v1.py          (inside run_v1.sh, or through run_in_sim_v1.py)

For each angle: overshoot = how far the odom heading went past the goal; reversals = how many times
the turn command changed direction.
"""
import math
import os
import sys
import tempfile
import time

import rclpy

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import stack_test_v10_1 as st      # noqa: E402

ANGLES = (90, -90, 30, -30, 150, -10, 10)


def main():
    rclpy.init()
    r = st.Runner(tempfile.mkdtemp())
    while r.odom is None:
        time.sleep(0.1)
    seen = []                                       # (odom yaw, command) for every command sent
    publish = r.publish

    def record(v, w):
        seen.append((r.pose()[2], w))
        publish(v, w)
    r.publish = record
    total_over = total_rev = 0.0
    for deg in ANGLES:
        start = r.pose()[2]
        goal = st.wrap(start + math.radians(deg))
        seen.clear()
        t0 = time.time()
        r.rotate_to(goal)
        time.sleep(0.4)
        seen.append((r.pose()[2], 0.0))
        sign = 1 if deg > 0 else -1
        over = max(0.0, max(sign * st.wrap(y - goal) for y, _ in seen))
        signs = [w > 0 for _, w in seen if w]
        rev = sum(a != b for a, b in zip(signs, signs[1:]))
        total_over += math.degrees(over)
        total_rev += rev
        print(f"turn {deg:4d} deg: overshoot {math.degrees(over):4.1f} deg, reversals {rev}, "
              f"final error {math.degrees(st.wrap(goal - r.pose()[2])):5.1f} deg, {time.time() - t0:4.1f} s")
    print(f"mean overshoot {total_over / len(ANGLES):.1f} deg, reversals {total_rev:.0f}")
    r.ex.shutdown(timeout_sec=1.0)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
