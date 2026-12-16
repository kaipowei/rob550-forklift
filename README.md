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
| `event3_versions_v1.py` | One line `VERSION = N` picks which run script and planner the menu, preflight and laptop tools use. Real car good version: 9 (tag `event3-v9-good`) | GOOD |
| `event3_run_v9.py` | Full run, long drives 0.30 m/s | GOOD (robot 2026-12-14, 3/3 and 4/4 pairs in 568 s) |
| `event3_run_v10.py` | v9 with faster long drives (0.40 m/s, turn 1.8 rad/s) | OK on the robot 2026-12-15 when crates sit near the layout; stops with "no path" if a corner crate is far off |
| `event3_run_v11.py` | v10 plus: after a two-step pick or place, back toward the stand point itself | UNTESTED on the robot (sim: 7.5 cm offset recovers) |
| `event3_run_v12.py` | v11 plus gentle braking in straight drives (at most 0.2 m/s^2) so the crate does not slide | Ran on the robot 2026-12-15 without problems; not known if the v11 recovery fired |
| `event3_run_v13.py` | v12 plus: closer than 21.5 cm to turn = back 5 cm and align again; escapes ignore the space behind | READY-TO-GO (tag `event3-v13-ready`); boxes must be placed exactly as on the web page |
| `event3_run_v14.py` | v13 plus: boxes the camera measured move to their measured place in the A* map; a box turned 90 deg: red = stack from that face, green = go around to a slot face | UNTESTED on the robot |
| `event3_run_v15.py` | v14 + when no tag is seen at a box entry: wait, look again, turn 15 deg left and right | UNTESTED on the robot |
| `event3_run_v17.py` | v15 + side tag seen at a large angle: back 10 cm and look again; lost swapped tag: go back to tag k | UNTESTED on the robot |
| `event3_run_v18.py` | v17 + align: no long back-up (straight onto the normal instead); red stack: force the stack when align or insert fails | UNTESTED on the robot |
| `event3_run_v19.py` | v18 + red box: tag k and k+1 both in view: use the more frontal one (angles add up to 90); k+1 missing: back 10 cm, measure again | UNTESTED on the robot |
| `event3_run_v20.py` | v19 + wrong-box check 50 cm (was 20), map follows the box up to 40 cm (was 15) | READY-TO-GO (Kaipo 12/15 night, tag `event3-v20-ready`; passed the simulator, not yet run on the robot); menu default (`VERSION = 20`) |
| `event3_run_v21.py` | v20 + even tag asked / odd seen handled (aligns on the odd face) + `force: [G5]` (planner `event3_plan_v4.py`, drive in at any cost) | UNTESTED on the car (now the default: VERSION = 21; v20 stays the READY-TO-GO fallback, tag `event3-v20-ready`) |
| `emergency_manual_control_v1.py` | stuck? drive by hand (w a s d), `p` = automatic pick, `x` = automatic stack (press twice) | UNTESTED on the car |
| `layout_editor_v6.html` + `event3_laptop_v2.py` | editor: FORCE checkbox for boxes with no way in; laptop check uses planner v4 | UNTESTED by hand |
| `event3_menu_v5.py` (v5: step 8 can record the camera to ~/videos, `event3_record_v1.py`), `event3_menu_v4.py` (v4: step 4 always prints the laptop part; v3: also after step 3), `event3_preflight_v1.py`, `event3_plan_v3.py`, `event3_laptop_v1.py`, `layout_editor_v5.html` | Match UI: menu steps 1 to 9, checks, planner with wall-scrape marks (`risk: [G7]`), laptop tool and web layout editor | Used on the robot 2026-12-14 |
| `sim/mj/run_v1.sh` | MuJoCo simulator with the real MCL and A*; `SPAWN`, `START`, `TRUTH` (crate really somewhere else), `SIM_LABEL`, several at once with `ROS_ID` and `FORK_PORT` | GOOD |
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
