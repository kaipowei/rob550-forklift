version | status | what changed | why
--- | --- | --- | ---
test_servo_v1 | GOOD | read / move --yes (+200 steps and back), added --max-voltage | wiring test; supply reads 6.5 V
test_full_travel_v1 | BROKEN | slow find-bottom, then full speed (Profile Velocity 500) up / down / up | full travel test (option B + 500); ran 12000 steps down with no stall, aborted (no hard stop detected)
test_full_travel_v2 | BROKEN (goes down too far per user) | full speed 85% travel using measured top 967 / end 12963 (this boot only), PWM 885 | v1 had no hard stop to detect
test_full_travel_v3 | UNTESTED (ran OK in log at 0.75) | --fraction arg (default 0.75, range 0.1-0.85) for the down distance | v2 at 0.85 went down too far
insert_test_v8 | UNTESTED | step 1 sends one waypoint straight to /waypoints (skips A*) when no occupied /map cell is within 12 cm of the line; else A* as before | after a restart A* refuses unknown cells, step 1 failed with "Failed to plan path"
sim2d_v1 | UNTESTED on real (self test 7/7 PASS; sim 30 cm straight stops 1.9 cm short vs real 1.4-2.7 cm) | 2D sim: arena_v1.yaml (60.5 cm post pitch), robot outline + forks from mbot_forklift_dimensions.yaml, RTR ported from rtr_controller.cpp 6e921ec, collision check, click-to-goal, teleop | Event 3 plan: validate path and task flow in sim before real robot
sim2d_v2 | UNTESTED on real (self test 14/14 PASS) | approach check per crate side (pre-pose 40 cm from tag face, straight sweep, turn in place), Run pick/stack button with reverse out | find which crates can be picked/stacked with a straight insert; result with figure positions: only G3 clear at 40 cm, G1 blocked by G2
restart_cam_pipeline_v1 | UNTESTED | bringup + apriltag + controller_node use_localization:=false (odom), max_linear_vel 0.1; no slam, no navigation | camera-only stack test, no map
stack_test_v1 | UNTESTED | camera + odom only: `pick TAG` (fork insert -> measure tag once -> one RTR waypoint in odom at d-comp -> fork carry), `place TAG` (fork stack -> same drive -> fork release -> stop controller -> back out 15 cm with /cmd_vel); d 0.086, comp 0.02 | Event 3: insert / stack must work when the lidar is blocked; first see how plain RTR behaves
sim2d_v3 | UNTESTED on real (self test 23/23 PASS; one pick+stack G3->R3 from START 69 s) | A* port (0.05 m grid, 8-conn, inflation 0.20, isLineFree 0.15, e9b535b heading fix), RTR waypoint queue, crates not in planner map by default | stop driving through walls; match the real planner
stack_test_v1 | BROKEN (servo comm) | (see above) | with apriltag running, forklift_v4 read/write failed about 7 of 10 commands ("Incorrect status packet"); bringup only 6/6 OK, pipeline off 10/10 OK. Robot never moved.
forklift_v5 | UNTESTED | every servo read / write retried up to 5 times, 10 ms apart, prints [retry] lines | apriltag (CPU load, 推論) breaks servo packets
stack_test_v2 | UNTESTED | same as v1, imports forklift_v5 | retry servo comm
stack_test_v2 | pick GOOD (user: inserted and lifted), place BROKEN | (see above) | place: "tag not visible" at step 0, the green box at carry (24 mm) blocks the camera (camera h 54-81 mm, 推論)
stack_test_v3 | UNTESTED | place: Enter, fork to stack, then measure the tag (step 0); rest same as v2 | measure only after the box is above the camera
forklift_v5 | GOOD | (see above) | 2026-12-13: with apriltag running, 1 retry seen in place, no failure
stack_test_v2 pick | GOOD with error | (see above) | inserted and lifted (user); odom d 0.081 (sent 0.066, RTR 1.5 cm short); then "stuck: did not reach 24 mm in 3.4 s" at carry with the box -> controller stopped (why place found no controller)
stack_test_v3 place | GOOD | (see above) | stacked, about 1 cm too far (user); odom d 0.081; back out 15.7 cm, fork did not catch the box
stack_test_v4 | UNTESTED | `full GREEN RED` (pick, fork stack, measure red tag, place, back out; no Enter in between); place d from --d-place (default 0.096); fork_to(): "stuck" within 3 mm of the target = warn and go on | one-run test; fork plate pushes the green box to ~0.085 so place at 0.086 went ~1 cm too far (user eye); v2 pick stopped on "stuck" at carry
