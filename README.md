# rob550-forklift

Team 5 code for ROB550 Botlab Event 3 (pick up green AprilTag crates with the fork and stack them on red crates).
MBot Classic, Raspberry Pi 5, ROS 2 Jazzy.

## Current versions (use these)

| File | What it does | Status |
|---|---|---|
| `forklift_v5.py` | Fork driver and CLI: calibrate top/bottom, teach heights, move (retries servo read/write) | GOOD |
| `event3_run_v4.py` | Whole Event 3 run from a layout file: MCL + A* + our own driving to each crate, then `stack_test` align / insert / lift / place, back out, next pair | GOOD (robot, 2 pairs 3->4 and 7->8, 2026-12-14) |
| `start_nav_pipeline_v1.sh`, `stop_nav_pipeline_v1.sh` | Background nodes for event3_run: bringup, map servers, MCL (`LOC_WS=` for Atman's), A* planner, `TAGS=1` apriltag | GOOD |
| `goto_test_v2.py` | `init X Y YAW` (start pose), `where` (MCL pose), `go` (drive to a map pose) | GOOD |
| `maps/event3_slam_v1.*`, `maps/event3_layout_v4.yaml` | Real arena SLAM map; crate layout (green 3, 7; red 3/4, 7/8) | DATA |
| `stack_test_v10_1.py` | Camera + odometry pick and stack (used by event3_run); v10 had 3 of 3 full runs, v10_1 has no start limits | GOOD |
| `event3_menu_v1.py`, `event3_preflight_v1.py`, `event3_run_v5.py`, `event3_plan_v1.py` | Match UI in progress (menu, checks, new layout format) | UNTESTED, see `docs/match_ui_handoff_v1.md` |
| `restart_cam_pipeline_v2.sh` | Restart bringup + apriltag only (no SLAM, no controller), used by `stack_test` | GOOD |
| `insert_test_v8.py` | Older path: SLAM map + A* to the tag, then insert (skips A* when the line is clear) | Tested, see CHANGELOG |
| `sim/sim2d_v3.py` | 2D Python simulator of the arena, robot, RTR controller and A* | GOOD (self test 23/23) |
| `sim/ros/rob550_sim/` | ROS 2 simulator package (fake robot: `/odom`, TF, `/scan`, RViz) | Steps A and B done |

Older versions stay in the repo so we can go back. `CHANGELOG.md` has one line per version.

## Run on the robot

```bash
cd ~/forklift && git pull --ff-only
python3 forklift_v5.py move insert
TAGS=1 LOC_WS=~/atman_ws/install/setup.bash ./start_nav_pipeline_v1.sh ~/forklift/maps/event3_slam_v1
timeout 6 ros2 topic hz /scan                     # lidar must be about 8 to 10 Hz
python3 goto_test_v2.py init 0 0 0 && python3 goto_test_v2.py where   # robot at the mapping start point
python3 event3_run_v4.py maps/event3_layout_v4.yaml
```
Only the crate in front of the fork (one pair): `python3 stack_test_v10_1.py full 3 4`.

Calibrate the fork after each power-up first: see `FORKLIFT_README.md`.

## Documents

| File | Content |
|---|---|
| `FORKLIFT_README.md` | Fork hardware, calibration, heights, CLI |
| `docs/sim_status_v1.md` | Simulator: design, what works, what is blocked, sim-to-real data list |
| `CHANGELOG.md` | Every version: status, what changed, why |
| `CLAUDE.md`, `docs/*_dev_log_*.md` | Development rules and notes for Kaipo and Claude (Chinese) |

## Not in git
`forklift_cal.json`, `forklift_heights.json` (per robot, written on the robot), logs, csv files.
