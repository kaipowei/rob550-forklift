#!/usr/bin/env python3
"""
stress_v1.py - the whole Event 3 run with things made WORSE than the real car, one thing at a time.

    python3 stress_v1.py                       # all cases on the two picture layouts
    python3 stress_v1.py --cases base gain6+   # only some cases
    python3 stress_v1.py --layouts my.yaml --jobs 4

What each case changes is in CASES below (see mj_sim_v1.py for the meaning). base = the normal sim.
Results: table on screen and <out>/results.csv; logs of every run in <out>/<case>_<layout>/.
"""
import argparse
import csv
import os
import queue
import signal
import subprocess
import threading
import time

from batch_v1 import HERE, result_of

CASES = {
    "base": {},
    "gain0.5+": {"GAIN_DIFF": "0.005"}, "gain0.5-": {"GAIN_DIFF": "-0.005"},
    "gain1+": {"GAIN_DIFF": "0.01"}, "gain1-": {"GAIN_DIFF": "-0.01"},
    "gyro0.05": {"GYRO_BIAS": "0.05"}, "gyro0.1": {"GYRO_BIAS": "0.1"},
    "gain3+": {"GAIN_DIFF": "0.03"}, "gain3-": {"GAIN_DIFF": "-0.03"},
    "gain6+": {"GAIN_DIFF": "0.06"}, "gain6-": {"GAIN_DIFF": "-0.06"},
    "delay100": {"CMD_DELAY": "0.1", "CMD_JITTER": "0.05"},
    "delay200": {"CMD_DELAY": "0.2", "CMD_JITTER": "0.05"},
    "gyro0.2": {"GYRO_BIAS": "0.2"}, "gyro0.5": {"GYRO_BIAS": "0.5"},
    "junk5": {"LIDAR_JUNK": "0.05"}, "junk20": {"LIDAR_JUNK": "0.2"},
    "start5cm": {"START": "0.05 0.05 10"}, "start15cm": {"START": "0.15 0.0 20"},
    "noise2x": {"NOISE": "2"},
    "all_mild": {"GAIN_DIFF": "0.03", "CMD_DELAY": "0.08", "CMD_JITTER": "0.04", "GYRO_BIAS": "0.1",
                 "LIDAR_JUNK": "0.03", "START": "0.03 0.03 5"},
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layouts", nargs="+", default=[os.path.join(HERE, "layouts/gate", n) for n in
                                                     ("fig_v1.yaml", "fig_v1_moved.yaml")])
    ap.add_argument("--cases", nargs="+", default=list(CASES), choices=list(CASES))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--speed", default="2")
    ap.add_argument("--timeout", type=float, default=600.0)
    ap.add_argument("--out", default=os.path.expanduser(f"~/pipeline_logs/mj_stress_{time.strftime('%m%d_%H%M%S')}"))
    a = ap.parse_args()
    todo, rows, lock = queue.Queue(), [], threading.Lock()
    for case in a.cases:
        for path in map(os.path.abspath, a.layouts):
            todo.put((case, path))

    def worker(slot):
        while True:
            try:
                case, path = todo.get_nowait()
            except queue.Empty:
                return
            name = os.path.splitext(os.path.basename(path))[0]
            logs = os.path.join(a.out, f"{case}_{name}")
            os.makedirs(logs, exist_ok=True)
            env = dict(os.environ, HEADLESS="1", LAYOUT=path, LOGS=logs, SPEED=a.speed, RUN="event3_run_v6.py",
                       ROS_ID=str(80 + slot), FORK_PORT=str(47810 + slot), **CASES[case])
            p = subprocess.Popen(["bash", os.path.join(HERE, "run_v1.sh"), "demo"], env=env, text=True,
                                 stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 start_new_session=True)
            try:
                text = p.communicate(timeout=a.timeout)[0]
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGINT)
                text = p.communicate(timeout=30)[0] + "\n[stop] trial timeout\n"
            open(os.path.join(logs, "output.txt"), "w").write(text)
            r = result_of(text)
            r["slow"] = "sim too slow" if "could not keep" in text else ""
            with lock:
                rows.append(dict(case=case, layout=name, **r))
                print(f"{case:<10} {name:<14} stacked {r['n']}  time {r['time_s'] or '-'} s  mcl max "
                      f"{r['mcl_max_cm'] or '-'} cm  wall {r['wall_s'] or '-'} s  {r['slow']}  {r['stop']}", flush=True)

    threads = [threading.Thread(target=worker, args=(i,)) for i in range(max(1, min(a.jobs, 10)))]
    for t in threads:
        t.start()
        time.sleep(3)
    for t in threads:
        t.join()

    rows.sort(key=lambda r: (a.cases.index(r["case"]), r["layout"]))
    with open(os.path.join(a.out, "results.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("\n==== summary (pairs stacked)")
    for case in a.cases:
        mine = [r for r in rows if r["case"] == case]
        print(f"{case:<10} " + "  ".join(f"{r['layout']}: {r['n']}" for r in mine))
    print(f"results: {a.out}/results.csv")


if __name__ == "__main__":
    main()
