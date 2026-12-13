version | status | what changed | why
--- | --- | --- | ---
test_servo_v1 | GOOD | read / move --yes (+200 steps and back), added --max-voltage | wiring test; supply reads 6.5 V
test_full_travel_v1 | BROKEN | slow find-bottom, then full speed (Profile Velocity 500) up / down / up | full travel test (option B + 500); ran 12000 steps down with no stall, aborted (no hard stop detected)
test_full_travel_v2 | BROKEN (goes down too far per user) | full speed 85% travel using measured top 967 / end 12963 (this boot only), PWM 885 | v1 had no hard stop to detect
test_full_travel_v3 | UNTESTED (ran OK in log at 0.75) | --fraction arg (default 0.75, range 0.1-0.85) for the down distance | v2 at 0.85 went down too far
insert_test_v8 | UNTESTED | step 1 sends one waypoint straight to /waypoints (skips A*) when no occupied /map cell is within 12 cm of the line; else A* as before | after a restart A* refuses unknown cells, step 1 failed with "Failed to plan path"
sim2d_v1 | UNTESTED on real (self test 7/7 PASS; sim 30 cm straight stops 1.9 cm short vs real 1.4-2.7 cm) | 2D sim: arena_v1.yaml (60.5 cm post pitch), robot outline + forks from mbot_forklift_dimensions.yaml, RTR ported from rtr_controller.cpp 6e921ec, collision check, click-to-goal, teleop | Event 3 plan: validate path and task flow in sim before real robot
sim2d_v2 | UNTESTED on real (self test 14/14 PASS) | approach check per crate side (pre-pose 40 cm from tag face, straight sweep, turn in place), Run pick/stack button with reverse out | find which crates can be picked/stacked with a straight insert; result with figure positions: only G3 clear at 40 cm, G1 blocked by G2
