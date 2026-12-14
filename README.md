# rob550-forklift

Team 5 code for ROB550 Botlab Event 3 (pick up green AprilTag crates with the fork and stack them on red crates).
MBot Classic, Raspberry Pi 5, ROS 2 Jazzy.

## Current versions (use these)

| File | What it does | Status |
|---|---|---|
| `forklift_v5.py` | Fork driver and CLI: calibrate top/bottom, teach heights, move (retries servo read/write) | GOOD |
| `stack_test_v9.py` | Camera + odometry pick and stack: align on the tag normal, insert, lift, place (`full` mode) | GOOD (2 of 2 full runs) |
| `stack_test_v10.py` | Same as v9 with faster constants | UNTESTED |
| `restart_cam_pipeline_v2.sh` | Restart bringup + apriltag only (no SLAM, no controller), used by `stack_test` | GOOD |
| `insert_test_v8.py` | Older path: SLAM map + A* to the tag, then insert (skips A* when the line is clear) | Tested, see CHANGELOG |
| `sim/sim2d_v3.py` | 2D Python simulator of the arena, robot, RTR controller and A* | GOOD (self test 23/23) |
| `sim/ros/rob550_sim/` | ROS 2 simulator package (fake robot: `/odom`, TF, `/scan`, RViz) | Steps A and B done |

Older versions stay in the repo so we can go back. `CHANGELOG.md` has one line per version.

## Run on the robot

```bash
cd ~/forklift && git pull --ff-only
./restart_cam_pipeline_v2.sh
source /opt/ros/jazzy/setup.bash && source ~/mbot_ws/install/setup.bash
python3 stack_test_v9.py full 3 4    # green tag 3, red tag 4
```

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
