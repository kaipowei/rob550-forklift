"""Which run script and planner the match tools use (menu, laptop command, preflight)."""
USE_V6 = True   # False = back to run v5 / planner v1 (one line)

RUN_SCRIPT = "event3_run_v6.py" if USE_V6 else "event3_run_v5.py"
PLANNER = "event3_plan_v2" if USE_V6 else "event3_plan_v1"
NOTE = ("run v6: passed the simulator, NEVER run on the real car (to go back: event3_versions_v1.py, USE_V6 = False)"
        if USE_V6 else "run v5: simulator only so far, virtual walls are ignored")
