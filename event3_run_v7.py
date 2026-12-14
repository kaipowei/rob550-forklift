#!/usr/bin/env python3
"""
event3_run_v7.py - event3_run_v6 with event3_plan_v3: boxes listed in "risk: [..]" in the layout are
approached even if the robot may touch a wall. Without that line = v6. UNTESTED on the robot.

    python3 event3_run_v7.py LAYOUT            # same arguments as v6 / v5
"""
import sys

import event3_plan_v3 as plan3
import event3_run_v6 as v6

v6.plan2 = plan3                             # v6 takes the planner and its VIA table from this name

if __name__ == "__main__":
    sys.exit(v6.main())
