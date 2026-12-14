#!/usr/bin/env python3
"""
compare_v1.py - the same numbers from real robot logs and from sim logs, side by side.

    python3 compare_v1.py                              # real data only
    python3 compare_v1.py NAME=file [file...] ...      # e.g. "sim=~/pipeline_logs/mj_batch_x/*/output.txt"
"""
import glob
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def stats(files):
    text = "".join(open(f, errors="ignore").read() for f in files)
    wp = np.array([[float(v) for v in m] for m in re.findall(
        r"segment +([\d.]+) cm \(heading off +(-?[\d.]+) deg.*?error +([\d.]+) cm +odom moved +[\d.]+ cm +([\d.]+) s", text)])
    first = [(abs(float(a)), abs(float(l)), float(d)) for a, l, d in
             re.findall(r"align 1 angle +(-?[\d.]+) deg +lateral +(-?[\d.]+) cm +D +([\d.]+)", text)]
    second = [abs(float(v)) for v in re.findall(r"align 2 angle +-?[\d.]+ deg +lateral +(-?[\d.]+) cm", text)]
    rounds = re.findall(r"align (\d) angle", text)
    n_align = rounds.count("1")
    return {
        "goto segments": f"{len(wp)}",
        "|heading off| mean / max (deg)": f"{np.abs(wp[:, 1]).mean():.1f} / {np.abs(wp[:, 1]).max():.1f}" if len(wp) else "-",
        "arrival error mean / max (cm)": f"{wp[:, 2].mean():.1f} / {wp[:, 2].max():.1f}" if len(wp) else "-",
        "speed, segment cm per s": f"{wp[:, 0].sum() / wp[:, 3].sum():.1f}" if len(wp) else "-",
        "alignments": f"{n_align}",
        "align rounds per box": f"{len(rounds) / n_align:.1f}" if n_align else "-",
        "round 2 |lateral| mean (cm)": f"{np.mean(second):.1f}" if second else "-",
    }


def main():
    groups = [("real", [os.path.join(HERE, "real_data_v1.txt")])]
    for arg in sys.argv[1:]:
        if "=" in arg:
            name, pattern = arg.split("=", 1)
            groups.append((name, glob.glob(os.path.expanduser(pattern))))
        else:
            groups[-1][1].append(arg)
    table = [(n, stats(f)) for n, f in groups if f]
    print(f"{'':34}" + "".join(f"{n:>14}" for n, _ in table))
    for key in table[0][1]:
        print(f"{key:34}" + "".join(f"{s[key]:>14}" for _, s in table))


if __name__ == "__main__":
    main()
