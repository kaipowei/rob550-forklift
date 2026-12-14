#!/usr/bin/env python3
"""
batch_v1.py - test box layouts many times in the MuJoCo sim and print what failed.

    python3 batch_v1.py ../../maps/event3_layout_v5.yaml                      # 1 run, as written
    python3 batch_v1.py LAYOUT1 LAYOUT2 --trials 6 --jitter 3 8 --jobs 3      # boxes off by up to 3 cm / 8 deg

Every trial runs the real scripts (run_v1.sh demo). With --jitter the boxes in the sim are moved and
turned at random, the robot still believes the layout file (= your measurement error). Trial 1 of a
layout is never moved. A layout the planner cannot use is reported without running the sim.
Results: table on screen and <out>/results.csv; logs of each trial in <out>/<name>_t<k>/.
"""
import argparse
import csv
import math
import os
import queue
import random
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, REPO)
import importlib   # noqa: E402
plan = importlib.import_module(os.environ.get("PLAN", "event3_plan_v1"))   # PLAN=event3_plan_v2 RUN=event3_run_v6.py


def jittered(layout_path, out_path, cm, deg, rng):
    d = yaml.safe_load(open(layout_path))
    for b in d["boxes"]:
        b["x"] = round(b["x"] + rng.uniform(-cm, cm) / 100, 4)
        b["y"] = round(b["y"] + rng.uniform(-cm, cm) / 100, 4)
        b["yaw_deg"] = round(b["yaw_deg"] + rng.uniform(-deg, deg), 2)
    d["map"] = os.path.abspath(os.path.join(os.path.dirname(layout_path), d["map"]))
    yaml.safe_dump(d, open(out_path, "w"), sort_keys=False)


def result_of(text):
    """Pull the outcome of one trial out of run_v1.sh's output."""
    stacked = dict(re.findall(r"^([GR]\d): STACKED on [GR]\d, center offset ([\d.]+) cm", text, re.M))
    stop = re.search(r"\[stop\] (.+?)(?:\s+after [\d.]+ s)?$", text, re.M)
    done = re.search(r"done in ([\d.]+) s", text)
    hits = re.search(r"wall contacts: (\d+)", text)
    mcl = re.search(r"MCL error: .*max ([\d.]+) cm", text)
    return dict(stacked=" ".join(f"{k}:{v}cm" for k, v in sorted(stacked.items())), n=len(stacked),
                time_s=done.group(1) if done else "", wall_s=f"{int(hits.group(1)) / 10:.1f}" if hits else "",
                mcl_max_cm=mcl.group(1) if mcl else "", stop=stop.group(1)[:90] if stop else "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layouts", nargs="+")
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--jitter", nargs=2, type=float, default=(0.0, 0.0), metavar=("CM", "DEG"))
    ap.add_argument("--jobs", type=int, default=2, help="sims at the same time")
    ap.add_argument("--noise", type=float, default=1.0)
    ap.add_argument("--video", action="store_true", help="record every trial (use --jobs 1 or 2)")
    ap.add_argument("--timeout", type=float, default=600.0)
    ap.add_argument("--out", default=os.path.expanduser(f"~/pipeline_logs/mj_batch_{time.strftime('%m%d_%H%M%S')}"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rng = random.Random(1)
    rows, todo = [], queue.Queue()

    for path in map(os.path.abspath, a.layouts):
        name = os.path.splitext(os.path.basename(path))[0]
        try:
            lay = plan.Layout(path)
            pairs = len(plan.plan_order(lay)[0])
        except (ValueError, KeyError, OSError) as e:
            rows.append(dict(layout=name, trial=0, ok="NO PLAN", stacked="", time_s="", wall_s="",
                             mcl_max_cm="", stop=" ".join(str(e).split())[:150]))
            continue
        for k in range(1, a.trials + 1):
            trial = os.path.join(a.out, f"{name}_t{k}")
            os.makedirs(trial, exist_ok=True)
            truth = os.path.join(trial, "truth_layout.yaml")
            jittered(path, truth, *(a.jitter if k > 1 else (0.0, 0.0)), rng)
            todo.put((name, path, k, trial, truth, pairs))

    lock = threading.Lock()

    def worker(slot):
        while True:
            try:
                name, path, k, trial, truth, pairs = todo.get_nowait()
            except queue.Empty:
                return
            env = dict(os.environ, HEADLESS="1", LAYOUT=path, TRUTH=truth, LOGS=trial, SEED=str(k),
                       NOISE=str(a.noise), ROS_ID=str(80 + slot), FORK_PORT=str(47810 + slot))
            env.pop("VIDEO", None)
            if a.video:
                env["VIDEO"] = os.path.join(trial, "run.mp4")
            p = subprocess.Popen(["bash", os.path.join(HERE, "run_v1.sh"), "demo"], env=env, text=True,
                                 stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 start_new_session=True)
            try:
                text = p.communicate(timeout=a.timeout)[0]
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGINT)
                text = p.communicate(timeout=30)[0] + "\n[stop] trial timeout\n"
            open(os.path.join(trial, "output.txt"), "w").write(text)
            r = result_of(text)
            n = r.pop("n")
            row = dict(layout=name, trial=k, ok=f"{n}/{pairs}", **r)
            with lock:
                rows.append(row)
                print(f"{name} trial {k}: stacked {row['ok']}  {row['stacked']}  time {row['time_s'] or '-'} s  "
                      f"wall contact {row['wall_s'] or '-'} s  {row['stop']}", flush=True)

    threads = [threading.Thread(target=worker, args=(i,)) for i in range(max(1, min(a.jobs, 10)))]
    for t in threads:
        t.start()
        time.sleep(2)
    for t in threads:
        t.join()

    rows.sort(key=lambda r: (r["layout"], r["trial"]))
    with open(os.path.join(a.out, "results.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["layout", "trial", "ok", "stacked", "time_s", "wall_s", "mcl_max_cm", "stop"])
        w.writeheader()
        w.writerows(rows)
    print("\n==== summary")
    for name in sorted({r["layout"] for r in rows}):
        mine = [r for r in rows if r["layout"] == name]
        if mine[0]["ok"] == "NO PLAN":
            print(f"{name}: NO PLAN  {mine[0]['stop']}")
            continue
        got = sum(int(r["ok"].split("/")[0]) for r in mine)
        want = sum(int(r["ok"].split("/")[1]) for r in mine)
        print(f"{name}: {got}/{want} pairs stacked in {len(mine)} trials")
    print(f"results: {a.out}/results.csv")


if __name__ == "__main__":
    main()
