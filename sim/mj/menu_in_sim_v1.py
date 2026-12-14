#!/usr/bin/env python3
"""
menu_in_sim_v1.py LAYOUT - practise the match menu (event3_menu_v2.py, not changed) at home on the MuJoCo sim.

    bash menu_in_sim_v1.sh ~/Downloads/my_layout.yaml        # a layout from the web page, or one in the repo
    SPEED=2 bash menu_in_sim_v1.sh LAYOUT                    # twice as fast

In the menu use steps 4 to 9 as on the match day. What is different from the car:
  steps 1, 2, 3   do nothing here (no git pull, the fork is fake, no map building)
  step 5          starts the sim + MCL + A* instead of the car's nodes; the car appears on the layout's start
  step 7          skips what only the car has: bringup, lidar driver, apriltag node, battery, camera, fork servo
Files go to ~/event3_sim/<time>/, the sim logs too.
"""
import os
import runpy
import shutil
import signal
import subprocess
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
HOME = os.path.expanduser("~")
sys.path.insert(0, REPO)

CAR_ONLY = ("battery", "camera")


def preflight(args):
    """Step 7: the real preflight with the car-only checks skipped."""
    fake = os.path.join(HERE, "shim", "forklift_v5.py")
    import importlib.util
    spec = importlib.util.spec_from_file_location("forklift_v5", fake)
    sys.modules["forklift_v5"] = mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    import event3_preflight_v1 as pf
    real_check = pf.check

    def check(name, ok, detail="", fix=""):
        if name in CAR_ONLY:
            print(f"  [skip] {name}: only on the car")
        else:
            real_check(name, ok, detail, fix)

    pf.check = check
    pf.check_nodes = lambda: print("  [skip] bringup, lidar driver, apriltag node: only on the car")
    pf.check_fork = lambda: print("  [skip] fork servo: only on the car")
    sys.argv = ["event3_preflight_v1.py"] + args
    return pf.main()


def stage(layout, run_dir):
    """Copy the layout and its map into the sim's own maps folder, the way they would be on the car."""
    maps = os.path.join(run_dir, "maps")
    os.makedirs(maps)
    d = yaml.safe_load(open(layout))
    src = os.path.join(os.path.dirname(layout), d["map"])
    if not os.path.exists(src):                       # a downloaded layout: the map is in the repo
        src = os.path.join(REPO, "maps", os.path.basename(d["map"]))
    base = os.path.splitext(os.path.abspath(src))[0]
    name = os.path.basename(base)
    info = yaml.safe_load(open(base + ".yaml"))
    for path in (base + ".yaml", base + "_align.yaml", os.path.join(os.path.dirname(base), info["image"])):
        if os.path.exists(path):
            shutil.copy(path, maps)
    d["map"] = name + ".yaml"
    out = os.path.join(maps, "sim_" + os.path.basename(layout))
    yaml.safe_dump(d, open(out, "w"), sort_keys=False)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--preflight":
        return preflight(sys.argv[2:])
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    layout = os.path.abspath(sys.argv[1])
    run_dir = os.path.join(HOME, "event3_sim", time.strftime("%m%d_%H%M%S"))
    stage(layout, run_dir)

    import event3_menu_v2 as m
    m.DATA = run_dir
    m.MAPS, m.WORK, m.STATE = os.path.join(run_dir, "maps"), os.path.join(run_dir, "work"), os.path.join(run_dir, "state.json")
    m.SOURCE = "source /opt/ros/jazzy/setup.bash && source ~/rob550_mj_ws/install/setup.bash"
    speed = float(os.environ.get("SPEED", 1))
    procs = []

    def stop_sim():
        if not procs:
            return
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        time.sleep(2)
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
        procs.clear()
        print("   ---- sim result ----")
        for line in open(os.path.join(run_dir, "sim.log")):
            if any(k in line for k in ("WALL", "wall contacts", "STACKED", "moved", "MCL error")):
                print("   " + line.rstrip())

    def background(log, cmd):
        with open(os.path.join(run_dir, log), "w") as f:
            procs.append(subprocess.Popen(["bash", "-c", f"{m.SOURCE} && {cmd}"], stdout=f,
                                          stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True))

    def start_sim():
        stop_sim()
        chosen = m.load_state()["layout"]
        start = yaml.safe_load(open(chosen)).get("start", [0.0, 0.0])
        x, y, deg = list(start[:2]) + [start[2] if len(start) > 2 else 0]
        args = [os.path.join(HOME, ".venvs/rob550_mujoco/bin/python"), os.path.join(HERE, "mj_sim_v1.py"), chosen,
                "--plan-layout", chosen, "--start", str(x), str(y), str(deg), "--speed", str(speed),
                "--truth-csv", os.path.join(run_dir, "truth.csv")]
        if os.environ.get("HEADLESS") == "1":
            args.append("--headless")
        background("sim.log", "exec " + " ".join(f"'{a}'" for a in args))
        atman = os.path.join(HOME, "rob550_atman_ws/install/setup.bash")
        loc = f"source {atman} && " if os.path.exists(atman) else ""
        background("localization.log", loc + "exec ros2 run mbot_slam localization_node --ros-args -p publish_tf:=true")
        background("navigation.log", "exec ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf -r /map:=/map_plan")
        time.sleep(4)
        return procs[0].poll() is None

    class Subprocess:
        """The menu's subprocess, except that the car's node scripts start the sim instead."""

        def __getattr__(self, name):
            return getattr(subprocess, name)

        def run(self, args, **kw):
            if args[0] == "bash" and args[1].endswith("start_nav_pipeline_v1.sh"):
                return subprocess.CompletedProcess(args, 0 if start_sim() else 1)
            return subprocess.run(args, **kw)

    def script(name, *args):
        if name == "forklift_v5.py":
            return 0
        if name == "event3_preflight_v1.py":
            return m.ros(sys.executable, "-u", os.path.abspath(__file__), "--preflight", *args)
        return m.ros(sys.executable, "-u", os.path.join(HERE, "run_in_sim_v1.py"), os.path.join(REPO, name), *args)

    def not_here(what):
        def step(state):
            m.say(f"SIM: {what}")
            return True
        return step

    m.subprocess, m.script, m.stop_all = Subprocess(), script, stop_sim
    m.ACTIONS.update({"1": not_here("no git pull here (you are on the laptop)."),
                      "2": not_here("the fork is fake, nothing to calibrate."),
                      "3": not_here("no map building in the sim; the map comes with the layout.")})
    print(f"SIM rehearsal. Files: {run_dir}\nDo steps 4 to 9 like on the match day.")
    try:
        return m.main()
    finally:
        stop_sim()


if __name__ == "__main__":
    os.environ.update(ROS_DOMAIN_ID=os.environ.get("ROS_ID", "57"), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                      FORK_PORT=os.environ.get("FORK_PORT", "47800"), MUJOCO_GL=os.environ.get("MUJOCO_GL", "egl"))
    sys.exit(main())
