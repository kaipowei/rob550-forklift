#!/usr/bin/env python3
"""
event3_menu_v5.py - one menu for the whole Event 3 day, on the robot. Every step says what to do.

    python3 ~/forklift/event3_menu_v5.py

v5: step 8 asks "Record camera video?" (v = yes). The video goes to ~/videos/ on the car (event3_record_v1.py).
    A recording problem never stops the run.
v4: step 4 always prints the laptop part first (to make a new layout or change one), not only when
    the newest map has no layout yet.
v3: after step 3 (and in step 4 when the newest map has no layout yet) it prints the whole laptop part:
    one line to paste in a laptop terminal and what to press there. The menu header shows the newest map
    and whether a layout for it is here.

v2: step 4 offers the newest layout of the newest map first; step 5 refuses a layout that does not belong
    to the newest map; step 8 shows order and time estimate, lets you change / skip pairs, and can continue
    with the remaining pairs after a stop; the laptop half is event3_laptop_v1.py.

Files made on the robot go to ~/event3/ (outside git, so "Update code" never conflicts):
    maps/   SLAM maps from step 3 (copy box layouts for those maps here too)
    work/   race.yaml + race_plan.yaml, written for the chosen layout
    state.json   chosen layout
"""
import glob
import json
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time

import yaml

from event3_versions_v1 import RUN_SCRIPT, PLANNER, NOTE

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


def newest_map():
    """The last map built in step 3 (map_MMDD_HHMM sorts by time), or None."""
    maps = sorted(glob.glob(os.path.join(MAPS, "map_*.yaml")))
    return os.path.basename(maps[-1]) if maps else None


def map_of(layout):
    return os.path.basename(str(yaml.safe_load(open(layout)).get("map")))


def layouts():
    """Layout files: the ones for the newest map first, newest file first; repo examples last."""
    found = []
    for path in glob.glob(os.path.join(MAPS, "*.yaml")) + glob.glob(os.path.join(REPO, "maps/*.yaml")):
        try:
            if "boxes" in yaml.safe_load(open(path)):
                found.append(path)
        except Exception:
            print(f"   (cannot read {path})")
    newest = newest_map()
    return sorted(found, key=lambda p: (map_of(p) == newest, p.startswith(MAPS), os.path.getmtime(p)), reverse=True)


def planner():
    sys.path.insert(0, REPO)
    return __import__(PLANNER)


def plan_report(layout, pairs=None):
    """Print order, path and time estimate. Returns the green pair numbers in order, or None."""
    try:
        plan = planner()
        steps, total, _ = plan.plan_order(plan.Layout(layout), None, pairs)
    except ValueError as e:
        say(f"FAIL: {e}")
        return None
    order = [s[0].box.pair for s in steps]
    seconds = 45 * len(order) + 8 * total            # rough, fitted on the simulator
    say(f"order: {'  '.join(f'{p}-{p + 1}' for p in order)}    path {total:.1f} m    "
        f"about {seconds / 60:.1f} min of 10 (rough)")
    if seconds > 540:
        say("WARNING: very close to 10 minutes. Consider skipping a pair.")
    return order


def progress(order, since):
    """Read the newest run log: (pairs not done yet, is a box on the fork?)."""
    logs = [f for f in glob.glob(os.path.join(HOME, "pipeline_logs/*/event3_v*/steps.txt")) if os.path.getmtime(f) >= since]
    if not logs:
        return order, False
    text = open(max(logs, key=os.path.getmtime)).read()
    left = [p for p in order if not re.search(rf"R{p} back\s+back out", text)]
    if not left:
        return [], False
    p = left[0]
    carrying = bool(re.search(rf"G{p} fork\s+carry", text)) and not re.search(rf"R{p} fork\s+release", text)
    if re.search(rf"R{p} fork\s+release", text):     # placed, only the back-out is missing
        left = left[1:]
    return left, carrying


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


LAPTOP_REPO = "~/GRAD/1st_Sem/ROB550/Botlab/code/rob550-forklift"     # v3: where the repo is on the laptop


def car_ip():
    return (subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split() or ["CAR_IP"])[0]


def laptop_steps(map_name):
    """v3: everything to do on the laptop to get a layout for map_name onto the car."""
    say(f"NEXT: make the box layout for {map_name} on the LAPTOP:",
        "  1. Open a terminal ON THE LAPTOP (not this car terminal) and paste this one line:",
        f"       cd {LAPTOP_REPO} && python3 event3_laptop_v1.py --car {car_ip()}",
        "     Type the car password if asked (it copies the map).",
        f"     Check it prints: map: {map_name}",
        "  2. In the web page that opens: place every box (position + turn), START, virtual walls, order.",
        "     Press Download layout.",
        "  3. Back in the laptop terminal:",
        "       ALL OK         -> Enter",
        "       s = simulate   -> Enter (skip)",
        "       press Enter to copy -> Enter, then the car password",
        "       done. NEXT ...  = the layout is on the car",
        "  4. Back HERE: step 4 and choose 1 (it should say NEWEST MAP).")


def map_status():
    """v3: one line for the menu header: newest map and whether a layout for it is here."""
    m = newest_map()
    if not m:
        return "newest map: none yet (step 3)"
    built = time.strftime("%m-%d %H:%M", time.localtime(os.path.getmtime(os.path.join(MAPS, m))))
    mine = [p for p in layouts() if map_of(p) == m and p.startswith(MAPS)]
    lay = (f"layout for it: {os.path.basename(mine[0])}" if mine
           else "NO layout for it yet (laptop part: step 4 shows how)")
    return f"newest map: {m} (built {built}); {lay}"


def step_map(state):
    say("DO FIRST: put the car on the mapping spot, facing forward.",
        "          This spot is the map origin (0 0). The run can start somewhere else.",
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
    say(f"map saved: {name}.yaml")
    laptop_steps(os.path.basename(name) + ".yaml")
    return True


def step_layout(state):
    found = layouts()
    newest = newest_map()
    if newest and not any(map_of(p) == newest and p.startswith(MAPS) for p in found):
        say(f"No layout for the newest map {newest} on the car yet.")
    if newest:                                  # v4: always show how to make or change a layout
        say("To make a NEW layout or CHANGE one (boxes, map), do this first:")
        laptop_steps(newest)
    if not found:
        return False
    say("Layout already right: pick it below. Just made one on the laptop: press b, then 4 again (to list it).")
    say("A layout says where the boxes are. 1 = the best guess (newest map, newest file).")
    for n, path in enumerate(found, 1):
        saved = time.strftime("%m-%d %H:%M", time.localtime(os.path.getmtime(path)))
        say(f"{n}) {path.replace(HOME, '~')}   (saved {saved}, map {map_of(path)}"
            f"{', NEWEST MAP' if map_of(path) == newest else ''})")
    pick = ask("Enter = 1, a number, or b") or "1"
    if not (pick.isdigit() and 1 <= int(pick) <= len(found)):
        return None
    path = found[int(pick) - 1]
    if subprocess.run([sys.executable, os.path.join(REPO, PLANNER + ".py"), path]).returncode != 0 \
            or plan_report(path) is None:
        say("FAIL: fix this layout on the laptop (or untick that pair).")
        return False
    state["layout"] = path
    state.pop("resume", None)
    save_state(state)
    say("Compare the order and faces above with the real field.", "Next: step 5 (start the nodes).")
    return True


def need_layout(state):
    if state.get("layout") and os.path.exists(state["layout"]):
        return True
    say("No layout chosen. FIX: do step 4 first.")
    return False


def step_start(state):
    if not need_layout(state):
        return False
    newest, used = newest_map(), map_of(state["layout"])
    if newest and used != newest:
        say(f"FAIL: this layout is for map {used}, but the newest map is {newest}.",
            "FIX: on the laptop make a layout for the new map, then step 4.")
        if ask("type old to use the old map anyway, Enter = back") != "old":
            return False
    elif not newest:
        say(f"Note: no map built on this car yet, using {used}.")
    say("DO FIRST: car on the floor, lidar free. This stops old nodes and starts new ones (30 s).")
    if not go():
        return None
    sys.path.insert(0, REPO)
    from event3_plan_v1 import write_work_maps       # map files are the same for every planner version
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
    say("DO FIRST: put the car on the run START spot (blue mark on the web page), front along the blue line.",
        "          Do not touch it after.",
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


def start_recording():
    """v5: record /camera/image_raw to ~/videos while the run goes. Returns (process, log) or None."""
    try:
        os.makedirs(os.path.join(HOME, "videos"), exist_ok=True)
        name = os.path.join(HOME, "videos", "event3_" + time.strftime("%Y%m%d_%H%M%S") + ".mp4")
        log = name[:-4] + ".log"
        p = background(f"python3 -u {shlex.quote(os.path.join(REPO, 'event3_record_v1.py'))} --out {shlex.quote(name)}", log)
        say(f"recording the camera to {name.replace(HOME, '~')}")
        return p, name, log
    except Exception as e:
        say(f"(video not started: {e}; the run goes on)")
        return None


def stop_recording(rec):
    """v5: close the video file (SIGINT) and say where it is."""
    if not rec:
        return
    p, name, log = rec
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=10)
    except Exception:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except Exception:
            pass
    tail = ""
    try:
        tail = open(log).read().strip().splitlines()[-1]
    except Exception:
        pass
    size = os.path.getsize(name) / 1e6 if os.path.exists(name) else 0.0
    say(f"video: {name.replace(HOME, '~')}  ({size:.1f} MB)   {tail}",
        "copy to the laptop:  scp mbot@<car ip>:" + name.replace(HOME, "~") + " ~/Videos/")


def step_run(state):
    if not need_layout(state):
        return False
    if not state.get("checked"):
        say("Step 7 has not passed since the last start / pose.")
        if ask("type skip to run anyway, Enter = back") != "skip":
            return None
    extra, order = [], None
    resume = state.get("resume")
    if resume:
        say(f"The last run stopped. Not done yet: {' '.join(map(str, resume['pairs']))}"
            + ("   (a box is ON THE FORK)" if resume["carrying"] else ""))
        say("Moved the car by hand? Do step 6 first.")
        choice = ask("c = continue with these, n = start a new full run, b = back").lower()
        if choice == "b":
            return None
        if choice == "c":
            order = resume["pairs"]
            if resume["carrying"]:
                say("Car still right in front of the box it picked? It must first drive straight back (21 cm).")
                back = ask("cm to drive straight back first, Enter = 0") or "0"
                extra = ["--carrying", "--back-first", str(float(back) / 100)]
    say(NOTE)
    say("DO FIRST: hands and feet out of the field. The car AND the fork will move.",
        "Ctrl+C stops the car at any time.")
    shown = plan_report(state["layout"], order)
    if shown is None:
        return False
    text = ask("Enter = run this order, or type other pair numbers (leave one out to skip it), b = back")
    if text.lower() == "b":
        return None
    if text:
        typed = [int(t) for t in text.split()]
        if "--carrying" in extra and typed[:1] != shown[:1]:
            say(f"The box on the fork belongs to pair {shown[0]}: it must stay first.")
            return None
        shown = plan_report(state["layout"], typed)
        if shown is None or ask("Enter = run, b = back").lower() == "b":
            return None
    since = time.time() - 1
    state["checked"] = False
    rec = start_recording() if ask("Record the camera video? v = yes, Enter = no").lower() == "v" else None
    try:
        ok = script(RUN_SCRIPT, state["layout"], "--pairs", *map(str, shown), *extra) == 0
    finally:
        stop_recording(rec)
    if ok:
        state.pop("resume", None)
    else:
        left, carrying = progress(shown, since)
        carrying = carrying or ("--carrying" in extra and left[:1] == shown[:1])
        if left:
            state["resume"] = {"pairs": left, "carrying": carrying}
        say("STOPPED. Read the [stop] line above.",
            "NEXT: fix the problem, step 6 if you moved the car, then step 8 and press c to continue.")
    save_state(state)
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
        print(map_status())
        print(f"chosen layout: {layout.replace(HOME, '~') if layout else '(none, step 4)'}")
        print(NOTE)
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
