#!/usr/bin/env python3
"""
event3_menu_v1.py - one menu for the whole Event 3 day, on the robot. Every step says what to do.

    python3 ~/forklift/event3_menu_v1.py

Files made on the robot go to ~/event3/ (outside git, so "Update code" never conflicts):
    maps/   SLAM maps from step 3 (copy box layouts for those maps here too)
    work/   race.yaml + race_plan.yaml, written for the chosen layout
    state.json   chosen layout
"""
import glob
import json
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time

import yaml

REPO = os.path.dirname(os.path.abspath(__file__))
HOME = os.path.expanduser("~")
DATA = os.path.join(HOME, "event3")
MAPS, WORK, STATE = os.path.join(DATA, "maps"), os.path.join(DATA, "work"), os.path.join(DATA, "state.json")
ATMAN_WS = os.path.join(HOME, "atman_ws/install/setup.bash")
SOURCE = "source /opt/ros/jazzy/setup.bash && source ~/mbot_ws/install/setup.bash"

STEPS = {"1": "Update code", "2": "Fork: check / calibrate", "3": "Build map (drive by hand)",
         "4": "Choose box layout", "5": "Start robot nodes", "6": "Set start pose",
         "7": "Check everything", "8": "RUN THE MATCH", "9": "Stop all"}


# ---------------------------------------------------------------- helpers
def say(*lines):
    for line in lines:
        print("   " + line)


def ask(prompt="Enter = continue, b = back to menu"):
    return input(f"   {prompt}: ").strip()


def go():
    return ask().lower() != "b"


def ros(*args):
    """Run a program in the foreground with ROS sourced. Ctrl+C goes to the program, the menu stays."""
    cmd = " ".join(shlex.quote(a) for a in args)
    p = subprocess.Popen(["bash", "-c", f"{SOURCE} && exec {cmd}"], cwd=REPO)
    while True:
        try:
            return p.wait()
        except KeyboardInterrupt:
            pass


def script(name, *args):
    return ros(sys.executable, "-u", os.path.join(REPO, name), *args)


def background(cmd, log):
    with open(log, "w") as f:
        return subprocess.Popen(["bash", "-c", f"{SOURCE} && exec {cmd}"], stdout=f, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)


def stop_all():
    for name in ("stop_nav_pipeline_v1.sh", "stop_pipeline.sh"):
        subprocess.run(["bash", os.path.join(REPO, name)], stdout=subprocess.DEVNULL)


def load_state():
    try:
        return json.load(open(STATE))
    except (OSError, ValueError):
        return {}


def save_state(state):
    json.dump(state, open(STATE, "w"))


def commit():
    r = subprocess.run(["git", "-C", REPO, "log", "-1", "--format=%h %cd %s", "--date=format:%m-%d %H:%M"],
                       capture_output=True, text=True)
    return r.stdout.strip() or "unknown"


def layouts():
    found = []
    for path in sorted(glob.glob(os.path.join(MAPS, "*.yaml"))) + sorted(glob.glob(os.path.join(REPO, "maps/*.yaml"))):
        try:
            if "boxes" in yaml.safe_load(open(path)):
                found.append(path)
        except Exception:
            print(f"   (cannot read {path})")
    return found


# ---------------------------------------------------------------- steps (return True = OK)
def step_update(state):
    say("DO FIRST: the car needs Wi-Fi.", "This runs git pull and shows the version on the car.")
    if not go():
        return None
    before = commit()
    ok = subprocess.run(["git", "-C", REPO, "pull", "--ff-only"]).returncode == 0
    say(f"version: {commit()}")
    if not ok:
        say("FIX: check Wi-Fi. If git says files would be overwritten, ask Claude before touching them.")
    elif commit() != before:
        say("New code. The menu restarts now.")
        os.execv(sys.executable, [sys.executable, os.path.abspath(__file__)])
    return ok


def fork_calibrated():
    """forklift_v5 returns 0 even after an error, so check the calibration LED ourselves."""
    ok = ros(sys.executable, "-c", "from forklift_v5 import Forklift; f = Forklift(); f._check_cal(); f.close()") == 0
    say("fork is calibrated." if ok else "FAIL: fork NOT calibrated. FIX: run this step again and choose c.")
    return ok


def step_fork(state):
    say("The fork must be calibrated after EVERY power-up.",
        "Enter = only check.  c = calibrate (you move the fork by hand).")
    choice = ask("Enter, c, or b").lower()
    if choice == "b":
        return None
    if choice == "c":
        say("Motor torque goes OFF. Hold the fork so it does not drop.")
        script("forklift_v5.py", "calibrate")
    return fork_calibrated()


def step_map(state):
    say("DO FIRST: put the car on the START spot, facing the start direction.",
        "          The map origin is this spot: you will need it again in step 6.",
        "Then HOLD w / a / s / d (or arrows) to drive. Drive slowly past every wall.",
        "Come back to the start spot, then press m to save.")
    if not go():
        return None
    stop_all()
    name = os.path.join(MAPS, "map_" + time.strftime("%m%d_%H%M"))
    logs = os.path.join(HOME, "pipeline_logs", "map_" + time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(logs, exist_ok=True)
    say("starting bringup + slam_toolbox (10 s)...")
    procs = [background("ros2 launch mbot_bringup mbot_bringup.launch.py", f"{logs}/bringup.log")]
    time.sleep(5)
    procs.append(background("ros2 launch mbot_navigation slam_toolbox_online_async_launch.py", f"{logs}/slam.log"))
    time.sleep(5)
    try:
        if any(p.poll() is not None for p in procs):
            say(f"FAIL: a node stopped. FIX: run this step again. Logs: {logs}")
            return False
        code = script("event3_drive_v1.py")
        if code != 0:
            say("aborted, map NOT saved.")
            return False
        say("saving the map...")
        ros("ros2", "run", "nav2_map_server", "map_saver_cli", "-f", name)
        if not os.path.exists(name + ".pgm"):
            say(f"FAIL: no map written. FIX: run this step again. Logs: {logs}")
            return False
    finally:
        say("stopping the mapping nodes...")
        stop_all()
    ip = (subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split() or ["CAR_IP"])[0]
    base = os.path.basename(name)
    say(f"map saved: {name}.yaml",
        "NEXT, on the LAPTOP (copy the map):",
        f"  scp '{os.environ.get('USER', 'mbot')}@{ip}:event3/maps/{base}.*' ~/GRAD/1st_Sem/ROB550/Botlab/code/rob550-forklift/maps/",
        "Then make the box layout for this map and copy it back to ~/event3/maps/ on the car.",
        "(The web page for this is not built yet.)")
    return True


def step_layout(state):
    found = layouts()
    if not found:
        say("No layout file (yaml with 'boxes:'). Put one in ~/event3/maps/.")
        return False
    say("A layout says where the boxes are. It must belong to the map you use.")
    for n, path in enumerate(found, 1):
        mark = "  <- now" if path == state.get("layout") else ""
        say(f"{n}) {path.replace(HOME, '~')}{mark}")
    pick = ask("number, or b")
    if not (pick.isdigit() and 1 <= int(pick) <= len(found)):
        return None
    path = found[int(pick) - 1]
    if subprocess.run([sys.executable, os.path.join(REPO, "event3_plan_v1.py"), path]).returncode != 0:
        say("FAIL: fix the box positions in this layout.")
        return False
    state["layout"] = path
    save_state(state)
    say("Compare the order and faces above with the real field.", "If the nodes are running, do step 5 again.")
    return True


def need_layout(state):
    if state.get("layout") and os.path.exists(state["layout"]):
        return True
    say("No layout chosen. FIX: do step 4 first.")
    return False


def step_start(state):
    if not need_layout(state):
        return False
    say("DO FIRST: car on the floor, lidar free. This stops old nodes and starts new ones (30 s).")
    if not go():
        return None
    sys.path.insert(0, REPO)
    from event3_plan_v1 import write_work_maps
    write_work_maps(state["layout"], os.path.join(WORK, "race"))
    stop_all()
    env = dict(os.environ, TAGS="1")
    if os.path.exists(ATMAN_WS):
        env["LOC_WS"] = ATMAN_WS
    ok = subprocess.run(["bash", os.path.join(REPO, "start_nav_pipeline_v1.sh"), os.path.join(WORK, "race")],
                        env=env).returncode == 0
    if ok:
        time.sleep(12)
        say("started. NEXT: step 6 (start pose), then step 7 checks that everything really runs.")
    return ok


def step_pose(state):
    if not need_layout(state):
        return False
    start = yaml.safe_load(open(state["layout"])).get("start", [0.0, 0.0])
    default = f"{start[0]} {start[1]} {start[2] if len(start) > 2 else 0}"
    say("DO FIRST: put the car on the START spot (where the map was started), do not touch it after.",
        f"Enter = use '{default}' (x  y  heading in degrees), or type three numbers.")
    text = ask("x y deg, Enter, or b")
    if text.lower() == "b":
        return None
    parts = (text or default).split()
    try:
        [float(p) for p in parts]
        assert len(parts) == 3
    except (ValueError, AssertionError):
        say("FAIL: need three numbers, for example: 0 0 0")
        return False
    ok = script("goto_test_v2.py", "init", *parts) == 0 and script("goto_test_v2.py", "where") == 0
    say("Is the MCL pose above where the car really is?  If you move the car by hand, do this step again.")
    return ok


def step_check(state):
    if not need_layout(state):
        return False
    say("Checks nodes, lidar, camera, battery, fork and the plan. Nothing moves.")
    return script("event3_preflight_v1.py", state["layout"]) == 0


def step_run(state):
    if not need_layout(state):
        return False
    if not state.get("checked"):
        say("Step 7 has not passed since the last start / pose.")
        if ask("type skip to run anyway, Enter = back") != "skip":
            return None
    say("DO FIRST: hands and feet out of the field. The car AND the fork will move.",
        "Ctrl+C stops the car at any time.",
        "Enter = the pick order saved in the layout. Or type green pair numbers, e.g. 7 3")
    text = ask("pairs, Enter, or b")
    if text.lower() == "b":
        return None
    pairs = ["--pairs", *text.split()] if text else []
    state["checked"] = False
    ok = script("event3_run_v5.py", state["layout"], *pairs) == 0
    if not ok:
        say("STOPPED. Read the [stop] line above.",
            "Box still on the fork? Set the pose again (step 6), then in a terminal:",
            f"  python3 {REPO}/event3_run_v5.py {state['layout']} --pairs N --carrying   (N = that pair)")
    return ok


def step_stop(state):
    stop_all()
    say("all nodes stopped. The fork keeps its torque (a box will not drop).")
    return True


ACTIONS = {"1": step_update, "2": step_fork, "3": step_map, "4": step_layout, "5": step_start,
           "6": step_pose, "7": step_check, "8": step_run, "9": step_stop}


def main():
    for d in (MAPS, WORK):
        os.makedirs(d, exist_ok=True)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    state = load_state()
    state["checked"] = False
    done, nxt = {}, "1"
    while True:
        print(f"\n==== Event 3 menu ====  version {commit()[:40]}")
        layout = state.get("layout")
        print(f"layout: {layout.replace(HOME, '~') if layout else '(none, step 4)'}")
        for k, name in STEPS.items():
            mark = {True: "[OK]  ", False: "[FAIL]", None: "      "}[done.get(k)]
            print(f"  {k}) {mark} {name}" + ("   <- next" if k == nxt else ""))
        print("Map already built? skip step 3. q = quit")
        try:
            choice = input(f"choose 1-9 (Enter = {nxt}): ").strip().lower() or nxt
            if choice == "q":
                return 0
            if choice not in ACTIONS:
                continue
            print(f"\n---- step {choice}: {STEPS[choice]} ----")
            result = ACTIONS[choice](state)
        except KeyboardInterrupt:
            print("\n   cancelled")
            continue
        except EOFError:
            return 0
        except Exception as e:
            print(f"   FAIL: {type(e).__name__}: {e}")
            result = False
        if result is None:
            continue
        done[choice] = result
        if choice == "7":
            state["checked"] = result
        elif choice in ("4", "5", "6"):
            state["checked"] = False
        if result:
            nxt = str(min(int(choice) + 1, 9))


if __name__ == "__main__":
    if not shutil.which("git"):
        print("git not found")
    raise SystemExit(main())
