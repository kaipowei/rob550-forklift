# Event 3 simulator: development status (v1, 2026-12-13)

## Goal
- Simulate the whole ROB550 Event 3 run (mapping, navigation, docking, pick, stack) before testing on the real robot.
- Make algorithms easy to swap. Atman should be able to run this repo with his robot and his nodes.
- Every model in the simulator gets a real-robot checkpoint (sim-to-real). A number in the sim must come from a real measurement, or be marked as a guess.

## Two tracks, one shared world model

| Track | Files | Use it for |
|---|---|---|
| Pure Python (matplotlib) | `sim/sim2d_v1.py` to `sim/sim2d_v3.py` | Fast checks: geometry, approach lines, task flow, later Monte Carlo runs |
| ROS 2 (RViz) | `sim/ros/rob550_sim/` (package), `sim/ros/build_v1.sh` | Run the REAL robot nodes unchanged (slam, navigation_node, controller_node, strategy nodes) against a fake robot |

Shared inputs (in `sim/`): `arena_v1.yaml` (arena), `mbot_forklift_dimensions.yaml` (robot + fork geometry).

## Arena and robot data
- Arena: competition figure, scaled with real measurements. Panel 50 cm, post 10.5 x 10.5 cm, post height 25.5 cm, so post pitch is 60.5 cm and the arena is about 2.42 m.
- Crate positions and angles: read from the figure (estimate). Red crate slot direction: unknown (placeholder 0 deg). Measure on competition day.
- Wall thickness 2 cm and wall height 25 cm: guesses.
- Robot: `mbot_forklift_dimensions.yaml` (from the MBot STEP and our fork v11 design). Fork 27 mm wide, real slot 31 to 34 mm, so the lateral margin is only 2 to 3.5 mm per side and the angle margin is about 2.3 to 4 deg.
- Lidar scan plane: 0.184 m above the floor (URDF: 0.042 + 0.14179). Crates (0.12 m) are below it, so the lidar does not see them unless stacked. Posts (0.255 m) are seen.

## Done

### Pure Python
| Version | What it adds | Check |
|---|---|---|
| sim2d_v1 | Arena, robot outline, differential drive, RTR controller ported 1:1 from `mbot_nav/src/controllers/rtr_controller.cpp` (6e921ec), collision check, click-to-goal, teleop | Self test 7/7. RTR stops 1.9 cm short on a 30 cm move; real robot measured 1.4 to 2.7 cm |
| sim2d_v2 | Approach check per crate side (pre-pose 40 cm from the tag face, straight insert, turn in place), Run pick/stack button, reverse out | Self test 14/14. With figure positions only G3 is clear at 40 cm; G2 works at 10 to 20 cm, G4 at 10 to 25 cm; G1 is blocked by G2 |
| sim2d_v3 | A* ported from `astar_planner.cpp` + `obstacle_distance_grid.cpp` (8-connected, inflation 0.20 m, isLineFree 0.15 m, e9b535b heading fix), RTR waypoint queue | Self test 23/23. START, pick G3, stack on R3: 69 s in sim, no wall hit |

Run (in `sim/`): `python3 sim2d_v3.py` (window), `--test` (self test), `--png out.png` (snapshot).

### ROS 2 track
- Laptop has ROS 2 Jazzy (installed 2026-12-13).
- Step A (done): workspace `~/rob550_sim_ws` with symlinks to the real `mbot_interfaces`, `mbot_description`, `mbot_nav`, plus `rob550_sim`. Build with `bash sim/ros/build_v1.sh` (it forces the system Python 3.12; a uv or conda python3 breaks the ROS build).
- Step B (done): `sim_world_node` plays the robot.
  - Firmware part: subscribes `/cmd_vel`, publishes `/odom` and TF `odom -> base_footprint` (same frames as `mbot_firmware_ros/src/mbot_ros_comms.c`), `/joint_states`.
  - Lidar part: `/scan` in frame `lidar_link` (yaw 3.14 as in the URDF), raycast against posts and walls, fork rails and rack block some beams.
  - Sim only: `/sim/ground_truth`, `/sim/markers`, static TF `map -> sim_world` so RViz shows the true arena over the SLAM map.
  - Robot is blocked by walls and posts (logs COLLISION).
  - Checked: `/scan` 10 Hz, `/odom` 50 Hz, TF tree correct, robot moves on `/cmd_vel`.
- Launch: `source ~/rob550_sim_ws/install/setup.bash && ros2 launch rob550_sim sim.launch.py` (RViz config `rviz/sim.rviz`).

## Blocked / open

1. slam_toolbox in the sim only uses the first scan, then the map stops updating. The simulated scan was checked (rays reach the far walls, timestamps are fine). Cause not found yet.
   - slam_toolbox on Jazzy is a lifecycle node: start it with `ros2 launch slam_toolbox online_async_launch.py slam_params_file:=...`, not `ros2 run` (that stays unconfigured).
2. Decision needed: which SLAM is used on competition day? slam_toolbox (used in the 2026-12-12 real pipeline) or our `mbot_slam slam_node` (Atman's live runs, `scripts/live_run.sh` on origin/atman). The sim should model the one we will use.
3. With 360 beams and a 1 cm map, most cells between beams stay unknown, and the real `navigation_node` reports "Failed to plan path" (same failure as the real robot in open areas). The real beam count per scan is not known yet.

## Known differences from the real robot (fix or measure)
- Laptop `mbot_nav` is 6e921ec. The robot also has e9b535b (heading recompute after pruning, not pushed) and `navigation_node.cpp` line 178 `planPath();` commented out (no 1 Hz replan, not committed). Copy these to the laptop before trusting step C.
- slam_toolbox map resolution is 0.01 m (`mbot_navigation/config/slam_toolbox_online_async.yaml`). sim2d_v3 uses 0.05 m.
- Real `/scan` is about 10.4 Hz and `/odom` about 23.4 Hz (maze1 bag metadata: 898 and 2020 messages in 86.4 s). The sim uses 10 and 50 Hz.
- Real lidar rays are stored newest-first and the scan stamp is the middle of the sweep (Atman, found with `deskew_timing_sweep.py` on the slam_test bag). The sim does not do this yet.
- `forklift_v5.py` talks to the servo over serial, not ROS. The sim needs a fork interface (`/fork/cmd`, `/fork/state`) and the real robot should get a thin `forklift_node` with the same topics.
- Crate physics (insert, push, self-centering by the fork taper, stacking) is not modeled yet.

## Sim-to-real data needed (most important first)
| # | Data | How | Default now |
|---|---|---|---|
| 1 | Insertion capture range: offset 0, 5, 10, 15 mm and 0, 3, 6 deg, success or fail | Real robot + one crate, about 30 min | Fork tip entry 9.5 mm per side (geometry) |
| 2 | Camera calibration `ost.yaml` (FOV, resolution) | scp from the robot: `~/mbot_ws/src/mbot_vision/calibration/ost.yaml` | FOV 60 deg (guess) |
| 3 | Tag noise vs distance and angle (3 x 3 poses, 100 samples each) | Robot standing still, record TF | Position 2.4%, angle jumps 5 to 9 deg |
| 4 | Beams per scan | On the robot: count `/scan` ranges once | 360 |
| 5 | Wall height and thickness | Tape measure | 25 cm, 2 cm |
| 6 | Localization error (tape vs `/tf`, 5 points) | Real robot | 1.7 cm, 0.6 deg (one point) |
| 7 | Motor response (`cmd_vel` to wheel speed lag) | Fit Task 1.2 step csv in `data/botlab_data` | tau 0.1 s |

Reusable tools from Atman (origin/atman, `scripts/`): `compare_maps.py` (score a map against a reference), `eval_localization.py` (RMSE vs reference path), `odom_calibration.py` (wheel radius and base). Use them to score sim results with the same rules as real results.

## Next steps
- C: run the chosen SLAM + real `navigation_node` + `controller_node` in the sim. Check: goal from RViz, robot arrives, map looks like the real maze map.
- D: camera (publish TF `camera -> tagCustom48h12:N` and `/detections` with noise), forklift (`/fork/cmd`), crate physics. Check: run a real strategy script unchanged.
- E: run the camera + odom docking strategy from this repo (`stack_test_v9.py` / `v10.py`, made in another session, v9 full mode worked twice on the real robot) in the sim.
- Later: Monte Carlo success rate with noise from the sysID table.
