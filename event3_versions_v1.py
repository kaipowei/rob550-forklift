"""Which run script and planner the match tools use (menu, laptop command, preflight)."""
VERSION = 13    # 13 = 12 + back 5 cm when too close to turn; 12 = 11 + gentle braking; 11 = 10 + back toward the stand point; 9 = worked on the robot; 10 / 8 / 7 / 6 / 5

RUN_SCRIPT, PLANNER, NOTE = {
    13: ("event3_run_v13.py", "event3_plan_v3",
         "run v13: NEVER run on the real car (worked on the car: VERSION = 9 in event3_versions_v1.py)"),
    12: ("event3_run_v12.py", "event3_plan_v3",
         "run v12: NEVER run on the real car (worked on the car: VERSION = 9 in event3_versions_v1.py)"),
    11: ("event3_run_v11.py", "event3_plan_v3",
         "run v11: NEVER run on the real car (worked on the car: VERSION = 9 in event3_versions_v1.py)"),
    10: ("event3_run_v10.py", "event3_plan_v3",
         "run v10: faster, NEVER run on the real car (worked on the car: VERSION = 9 in event3_versions_v1.py)"),
    9: ("event3_run_v9.py", "event3_plan_v3",
        "run v9: worked on the real car 12/14 (3/3 and 4/4 pairs)"),
    8: ("event3_run_v8.py", "event3_plan_v3",
        "run v8: passed the simulator, NEVER run on the real car (to go back: event3_versions_v1.py, VERSION)"),
    7: ("event3_run_v7.py", "event3_plan_v3",
        "run v7: passed the simulator, NEVER run on the real car (to go back: event3_versions_v1.py, VERSION)"),
    6: ("event3_run_v6.py", "event3_plan_v2", "run v6: simulator only so far, wall risk marks are ignored"),
    5: ("event3_run_v5.py", "event3_plan_v1", "run v5: simulator only so far, virtual walls are ignored"),
}[VERSION]
