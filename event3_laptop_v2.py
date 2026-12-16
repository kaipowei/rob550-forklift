#!/usr/bin/env python3
"""
event3_laptop_v2.py - the laptop half of match day, one command, step by step.

    python3 event3_laptop_v2.py --car 67.194.35.117     # first time; the IP is remembered
    python3 event3_laptop_v2.py                         # same car again
    python3 event3_laptop_v2.py --local                 # no car: use the maps already in maps/ (practice)

Steps: copy the newest map from the car (you type the password) -> layout editor with the map loaded ->
take the downloaded layout -> check every box with the planner -> optional rehearsal in sim/mj ->
copy the layout back to the car. The planner is the only judge of what can run; the web page is not.
"""
import argparse
import base64
import glob
import importlib
import json
import os
import shutil
import subprocess
import tempfile
import time

import yaml

from event3_plan_v1 import PAIRS
from event3_versions_v1 import RUN_SCRIPT, PLANNER, NOTE

plan = importlib.import_module("event3_plan_v4")      # v2: v4 = v3 + force (drive in at any cost)

REPO = os.path.dirname(os.path.abspath(__file__))
MAPS = os.path.join(REPO, "maps")
EDITOR = os.path.join(REPO, "layout_editor_v6.html")
CAR_FILE = os.path.expanduser("~/.event3_car.json")
CAR_USER = "mbot"


def title(n, text):
    print(f"\n==== laptop step {n}/5: {text} ====")


def say(*lines):
    for line in lines:
        print("   " + line)


def ask(prompt):
    return input(f"   {prompt}: ").strip()


def estimate(pairs, path_m):
    """Rough match time in s, fitted on the simulator (2 pairs, 12 m: about 190 s)."""
    return 45 * pairs + 8 * path_m


# ---------------------------------------------------------------- steps
def fetch_map(car):
    title(1, "copy the map from the car")
    say("DO FIRST: build the map on the car (menu step 3). Laptop and car on the same Wi-Fi.",
        "Type the car password when asked.")
    ask("press Enter to copy")
    ok = subprocess.run(["scp", f"{car}:event3/maps/map_*", MAPS + "/"]).returncode == 0
    if not ok:
        say("FAIL: copy failed. FIX: check the IP, the Wi-Fi and the password, then run this command again.")
    return ok


def newest_map(local):
    maps = sorted(glob.glob(os.path.join(MAPS, "map_*.yaml")))       # map_MMDD_HHMM: the name sorts by time
    if maps:
        return maps[-1]
    return os.path.join(MAPS, "event3_slam_v1.yaml") if local else None


def layout_of(path):
    """The layout in maps/ for this map (path), or None."""
    name = os.path.basename(path)
    found = []
    for f in glob.glob(os.path.join(MAPS, "*.yaml")):
        try:
            d = yaml.safe_load(open(f))
            if "boxes" in d and d.get("map") == name:
                found.append(f)
        except Exception:
            pass
    return max(found, key=os.path.getmtime) if found else None


def edit(map_yaml, old_layout, report=None):
    """Open the editor with the map (and old layout) loaded, return the downloaded layout in maps/ or None."""
    title(2, "place the boxes")
    meta = yaml.safe_load(open(map_yaml))
    files = [map_yaml, os.path.join(MAPS, meta["image"])] + ([old_layout] if old_layout else [])
    data = {os.path.basename(f): base64.b64encode(open(f, "rb").read()).decode() for f in files}
    page = open(EDITOR).read().replace(
        "/*PRELOAD*/", f"window.PRELOAD = {json.dumps(data)}; window.REPORT = {json.dumps(report or {})};")
    out = os.path.join(tempfile.mkdtemp(prefix="event3_"), "layout_editor.html")
    open(out, "w").write(page)
    t0 = time.time()
    subprocess.run(["xdg-open", out], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    say(f"The editor is open in the browser with {os.path.basename(map_yaml)} loaded.",
        "1. Add the boxes and drag them into place.  2. Virtual walls if needed.",
        "3. Set the order, untick pairs to skip.      4. Press Download layout.")
    if report:
        say(f"Look at the RED circles: {', '.join(report)}. Tick 'allow ... to scrape the wall' or change them.")
    while True:
        if ask("press Enter after Download (q = quit)").lower() == "q":
            return None
        got = [f for f in glob.glob(os.path.expanduser("~/Downloads/layout_*.yaml")) if os.path.getmtime(f) >= t0]
        if not got:
            say("No new layout_*.yaml in ~/Downloads yet. Press Download layout in the browser.")
            continue
        newest = max(got, key=os.path.getmtime)
        if yaml.safe_load(open(newest)).get("map") != os.path.basename(map_yaml):
            say(f"That layout belongs to another map. Open the editor's map again ({os.path.basename(map_yaml)}).")
            continue
        dest = os.path.join(MAPS, "layout_" + os.path.basename(map_yaml))
        shutil.copy(newest, dest)
        say(f"saved as maps/{os.path.basename(dest)}")
        return dest


def wall_report(lay, problems):
    """For the web page: what is wrong with each box, and would the wall risk mark help?"""
    report = {}
    for name, without in problems.items():
        b = lay.boxes[name]
        item = dict(x=b.x, y=b.y, yaw=round(b.yaw * 180 / 3.141592653589793, 2), possible=False,
                    text="no way in. Check its position, untick the pair, or drive this one by hand.")
        if hasattr(lay, "risk"):                           # planner v3: try it with the mark
            marked = set(lay.risk)
            lay.risk = marked | {name}
            good, _ = lay.entries(name, without)
            lay.risk = marked
            wall = getattr(good[0], "wall", None) if good else None
            if wall is not None:
                how = f"goes {-wall * 100:.1f} cm into the wall" if wall < 0 else f"passes {wall * 100:.1f} cm from the wall"
                item.update(possible=True, text=f"too close to a wall. With the risk allowed the car {how}.")
        report[name] = item
    return report


def check(path):
    """Print OK / REJECTED for every box in pick order. -> (True = the whole order can run, report for the page)"""
    title(3, "check every box with the planner")
    lay = plan.Layout(path)
    ready = [p for p in PAIRS if f"G{p}" in lay.boxes and f"R{p}" in lay.boxes]
    try:
        result, why = plan.plan_order(lay), None
    except ValueError as e:
        result, why = None, str(e).splitlines()[0]
    if lay.order:
        order = lay.order
    elif result:                                       # automatic: check in the order it will run
        order = [s[0].box.pair for s in result[0]]
        say("automatic order: " + " ".join(map(str, order)))
    else:
        order = [p for p in ready if p not in lay.skip]
        say("no order works; boxes below are checked in number order")
    gone, problems = frozenset(), {}
    every = frozenset(f"G{p}" for p in ready)
    free_order = not result and not lay.order           # no order known: give each box its best case
    for n, p in enumerate(order, 1):
        for name, without in ((f"G{p}", gone), (f"R{p}", gone | {f"G{p}"})):
            if name not in lay.boxes:
                say(f"#{n} {name}: REJECTED, not in the layout")
                continue
            if free_order:
                without = every - ({name} if name[0] == "G" else set())
            good, bad = lay.entries(name, without)
            if not good or any(getattr(e, "wall", None) is not None for e in good):
                problems[name] = without
            if good and name in problems:
                say(f"#{n} {name}: OK, WALL RISK ACCEPTED  ({good[0]})")
            elif good:
                say(f"#{n} {name}: OK  ({', '.join(f'tag {e.tag} at {e.d:.2f} m' for e in good)})")
            else:
                say(f"#{n} {name}: REJECTED")
                for why in bad:
                    say("      " + why)
        gone |= {f"G{p}"}
    skipped = [p for p in ready if p not in order]
    if skipped:
        say(f"skipped pairs: {', '.join(map(str, skipped))}")
    say(NOTE)
    if yaml.safe_load(open(path)).get("virtual_walls"):
        say("virtual walls: used by run v6 while driving, not by this check")
    report = wall_report(lay, problems)
    if not result:
        say(f"FAIL: {why}", "FIX: edit again: tick the wall risk on the page, move that box, untick that pair"
            + (", or press 'Back to automatic'." if lay.order else "."))
        return False, report
    steps, total, _ = result
    t = estimate(len(steps), total)
    say(f"ALL OK. order {[s[0].box.pair for s in steps]}, path {total:.1f} m, about {t / 60:.1f} min of 10 "
        f"(rough, from the simulator)")
    if t > 540:
        say("WARNING: very close to 10 minutes. Consider skipping a pair.")
    return True, report


def rehearse(path):
    title(4, "rehearsal in the 3D simulator (optional)")
    mj = os.path.join(REPO, "sim/mj")
    say(f"Runs {RUN_SCRIPT} on this layout at 2x speed. Takes a few minutes. Close it with Ctrl+C.")
    while ask("s = simulate, Enter = skip").lower() == "s":
        start = list(yaml.safe_load(open(path)).get("start") or [0, 0]) + [0]     # x, y, deg of the layout
        pose = " ".join(str(v) for v in start[:3])
        env = dict(os.environ, SPEED="2", LAYOUT=os.path.abspath(path), RUN=RUN_SCRIPT, SPAWN=pose, START=pose)
        try:
            subprocess.run(["bash", "run_v1.sh", "demo"], cwd=mj, env=env)
        except KeyboardInterrupt:
            say("simulation stopped")


def send(car, path):
    title(5, "copy the layout to the car")
    say("Type the car password when asked.")
    ask("press Enter to copy")
    if subprocess.run(["scp", path, f"{car}:event3/maps/"]).returncode != 0:
        say("FAIL. FIX: check the Wi-Fi, then run:", f"scp {path} {car}:event3/maps/")
        return False
    say("done. NEXT, on the car menu: 4 (choose layout), 5 (start), 6 (pose), 7 (check), 8 (run).")
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", help="car IP (remembered)")
    ap.add_argument("--local", action="store_true", help="no car: practice with the maps in maps/")
    a = ap.parse_args()
    car = None
    if not a.local:
        ip = a.car
        if not ip and os.path.exists(CAR_FILE):
            ip = json.load(open(CAR_FILE)).get("ip")
        if not ip:
            ap.error("first time: give --car IP (or --local)")
        json.dump({"ip": ip}, open(CAR_FILE, "w"))
        car = f"{CAR_USER}@{ip}"
        if not fetch_map(car):
            return 1
    map_yaml = newest_map(a.local)
    if not map_yaml:
        say("FAIL: no map_*.yaml in maps/. FIX: build a map on the car first (menu step 3).")
        return 1
    say(f"map: {os.path.basename(map_yaml)}  (check: is this the one you just built?)")
    layout, report = layout_of(map_yaml), None
    while True:
        new = edit(map_yaml, layout, report)
        if not new:
            return 1
        layout = new
        ok, report = check(layout)
        if ok:
            if ask("Enter = continue, e = edit again").lower() != "e":
                break
        else:
            ans = ask("Enter = edit again, c = continue anyway, q = quit").lower()
            if ans == "c":
                break
            if ans == "q":
                return 1
    rehearse(layout)
    if car:
        return 0 if send(car, layout) else 1
    say("--local: nothing copied to a car.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (KeyboardInterrupt, EOFError):
        print("\n   cancelled")
        raise SystemExit(1)
