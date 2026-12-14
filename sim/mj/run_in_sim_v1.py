#!/usr/bin/env python3
"""
run_in_sim_v1.py - run a robot script UNCHANGED against the MuJoCo sim.
Only one thing is swapped: "import forklift_v5" gets the fake fork driver in shim/.

    python run_in_sim_v1.py ../../event3_run_v5.py ../../maps/event3_layout_v5.yaml
"""
import importlib.util
import os
import runpy
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

spec = importlib.util.spec_from_file_location("forklift_v5", os.path.join(HERE, "shim", "forklift_v5.py"))
fake = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fake)
sys.modules["forklift_v5"] = fake

# SPEED=3: the sim runs 3x faster, so the script's clock and sleeps must too
SPEED = float(os.environ.get("SPEED", 1))
if SPEED != 1:
    _time, _sleep, _t0 = time.time, time.sleep, time.time()
    time.time = lambda: _t0 + (_time() - _t0) * SPEED
    time.sleep = lambda s: _sleep(s / SPEED)

if len(sys.argv) < 2:
    sys.exit(__doc__)
script = os.path.abspath(sys.argv[1])
sys.argv = [script] + sys.argv[2:]
sys.path.insert(0, os.path.dirname(script))
if SPEED != 1:
    # "no fresh /odom" after 0.5 s of script time is only 0.5 / SPEED s of real time: a short stall of
    # the sim would stop the run. Keep the limit at 0.5 REAL seconds.
    sys.path.append(os.path.dirname(os.path.dirname(HERE)))   # the repo root, for scripts in sim/mj
    import stack_test_v10_1 as st

    def pose(self):
        if self.odom is None or time.time() - self.odom[3] > 0.5 * SPEED:
            raise st.Abort("no fresh /odom (bringup down?)")
        return self.odom[:3]
    st.Runner.pose = pose

runpy.run_path(script, run_name="__main__")
