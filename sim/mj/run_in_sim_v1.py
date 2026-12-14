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

HERE = os.path.dirname(os.path.abspath(__file__))

spec = importlib.util.spec_from_file_location("forklift_v5", os.path.join(HERE, "shim", "forklift_v5.py"))
fake = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fake)
sys.modules["forklift_v5"] = fake

if len(sys.argv) < 2:
    sys.exit(__doc__)
script = os.path.abspath(sys.argv[1])
sys.argv = [script] + sys.argv[2:]
sys.path.insert(0, os.path.dirname(script))
runpy.run_path(script, run_name="__main__")
