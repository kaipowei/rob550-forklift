"""Which run script and planner the match tools use (menu, laptop command, preflight)."""
VERSION = 7     # 7 = wall risk marks; 6 / 5 = the older run + planner (one line to go back)

RUN_SCRIPT, PLANNER, NOTE = {
    7: ("event3_run_v7.py", "event3_plan_v3",
        "run v7: passed the simulator, NEVER run on the real car (to go back: event3_versions_v1.py, VERSION)"),
    6: ("event3_run_v6.py", "event3_plan_v2", "run v6: simulator only so far, wall risk marks are ignored"),
    5: ("event3_run_v5.py", "event3_plan_v1", "run v5: simulator only so far, virtual walls are ignored"),
}[VERSION]
