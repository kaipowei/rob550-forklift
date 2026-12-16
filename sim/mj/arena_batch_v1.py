#!/usr/bin/env python3
"""
arena_batch_v1.py - tomorrow's arena (TA picture) at different scales, random red-box turns, movable walls.

  python3 arena_batch_v1.py gen  N SEED OUTDIR          make N cases (map + layout + truth) in OUTDIR/caseNNN/
  python3 arena_batch_v1.py run  OUTDIR LANES [first last]   run the cases with event3_run_v20 (8 lanes at once)

Case = scale (post pitch P, 0.605 m in the real arena), 4 green boxes (positions and slot directions from the TA
picture, scaled with P), 4 red boxes (positions from the picture, random yaw that the A* planner can approach),
random pair numbers 1/3/5/7 on both colors, random run order, truth = layout + noise (2 cm, 4 deg).
"""
import json, math, os, subprocess, sys, time
import numpy as np, yaml, cv2

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, REPO)
ARENA = yaml.safe_load(open(os.path.join(REPO, "sim", "arena_v2.yaml")))
G = ARENA["grid"]
P0, POST, THICK = G["pitch"], G["post_size"], G["wall_thickness"]

RES, OX = 0.01, -0.4


def segs():
    out = set()
    for (i0, j0), (i1, j1) in ARENA["walls"]:
        n = max(abs(i1 - i0), abs(j1 - j0))
        for k in range(n):
            out.add(tuple((i0 + (i1 - i0) * m // n, j0 + (j1 - j0) * m // n) for m in (k, k + 1)))
    return sorted(out)


def make_map(d, P, rng):
    nodes = sorted({tuple(p) for p in ARENA["posts"]} | {p for s in segs() for p in s})
    pos = {n: np.array([n[0] * P, n[1] * P]) + np.clip(rng.normal(0, 0.012, 2), -0.03, 0.03) for n in nodes}
    N = int((4 * P + 0.8) / RES)
    img = np.full((N, N), 205, np.uint8)
    px = lambda p: (int(round((p[0] - OX) / RES)), int(round(N - 1 - (p[1] - OX) / RES)))
    img[px((4 * P, 4 * P))[1]:px((0, 0))[1] + 1, px((0, 0))[0]:px((4 * P, 4 * P))[0] + 1] = 254
    occ = np.zeros((N, N), np.uint8)
    for p, q in segs():
        cv2.line(occ, px(pos[p]), px(pos[q]), 255, 3)
    for n in map(tuple, ARENA["posts"]):
        c = pos[n]
        cv2.rectangle(occ, px(c - POST / 2), px(c + POST / 2), 255, -1)
    keep = rng.random(occ.shape) > 0.03                     # lidar speckle: a few wall cells missing
    occ = np.where((occ > 0) & keep, 255, 0).astype(np.uint8)
    img[occ > 0] = 0
    name = "map"
    with open(os.path.join(d, name + ".pgm"), "wb") as f:
        f.write(f"P5\n{N} {N}\n255\n".encode() + img.tobytes())
    yaml.safe_dump(dict(image=name + ".pgm", mode="trinary", resolution=RES, origin=[OX, OX, 0], negate=0,
                        occupied_thresh=0.65, free_thresh=0.25), open(os.path.join(d, name + ".yaml"), "w"))
    arena = yaml.safe_load(open(os.path.join(REPO, "sim", "arena_v2.yaml")))
    arena["grid"]["pitch"] = float(P)
    yaml.safe_dump(arena, open(os.path.join(d, "arena.yaml"), "w"))
    yaml.safe_dump(dict(slam_map=name + ".yaml", arena=os.path.join(d, "arena.yaml"),
                        arena_to_map=dict(x=0.0, y=0.0, yaw_deg=0.0)), open(os.path.join(d, name + "_align.yaml"), "w"))


def write_layout(path, start, order, boxes):
    lines = ["map: map.yaml", "box_size: 0.1", f"start: [{start[0]:.3f}, {start[1]:.3f}, {start[2]:.0f}]",
             f"order: {order}", "risk: [1, 3, 5, 7]", "boxes:"]
    for b in boxes:
        lines.append(f"  - {{color: {b['color']}, pair: {b['pair']}, x: {b['x']:.3f}, y: {b['y']:.3f}, yaw_deg: {b['yaw']:.1f}}}")
    open(path, "w").write("\n".join(lines) + "\n")


def gen_case(i, seed, outdir):
    import event3_plan_v3 as plan
    rng = np.random.default_rng(seed * 1000 + i)
    d = os.path.join(outdir, f"case{i:03d}"); os.makedirs(d, exist_ok=True)
    P = float(rng.uniform(0.57, 0.70)); s = P / P0
    make_map(d, P, rng)
    base = {c["name"]: c for c in ARENA["crates"]["list"]}
    gp, rp, order = [1, 3, 5, 7], [1, 3, 5, 7], [1, 3, 5, 7]
    rng.shuffle(gp); rng.shuffle(rp); rng.shuffle(order)
    start = (0.62 * P, 0.55 * P, 90)
    for attempt in range(60):
        boxes = []
        for k in range(1, 5):
            g, r = base[f"G{k}"], base[f"R{k}"]
            boxes.append(dict(color="green", pair=gp[k - 1], x=g["x"] * s + rng.normal(0, 0.01), y=g["y"] * s + rng.normal(0, 0.01),
                              yaw=g["yaw_deg"] + rng.normal(0, 4)))
            boxes.append(dict(color="red", pair=rp[k - 1], x=r["x"] * s + rng.normal(0, 0.02), y=r["y"] * s + rng.normal(0, 0.02),
                              yaw=float(rng.uniform(-180, 180))))
        write_layout(os.path.join(d, "layout.yaml"), start, order, boxes)
        lay = plan.Layout(os.path.join(d, "layout.yaml"))
        from scipy import ndimage
        wall = ndimage.binary_dilation(lay.slam_occ, iterations=1)
        bad = []
        for n, b in lay.boxes.items():
            if (lay.cells[n] & wall).any():
                bad.append(f"{n} touches a wall"); continue
            if n[0] == "R" and not lay.entries(n)[0]:
                bad.append(f"{n} has no usable face")
        if not bad:                                          # a green must be pickable when the earlier ones are gone
            for _ in range(40):
                o = [int(x) for x in rng.permutation([1, 3, 5, 7])]
                if all(lay.entries(f"G{p}", gone={f"G{q}" for q in o[:j]})[0] for j, p in enumerate(o)):
                    order = o
                    break
            else:
                bad.append("no pick order works")
        if not bad:
            break
    else:
        pass
    write_layout(os.path.join(d, "layout.yaml"), start, order, boxes)
    truth = []
    for b in boxes:
        t = dict(b); t["x"] += rng.normal(0, 0.02); t["y"] += rng.normal(0, 0.02); t["yaw"] += rng.normal(0, 4)
        truth.append(t)
    write_layout(os.path.join(d, "truth.yaml"), start, order, truth)
    info = dict(case=i, pitch=round(P, 3), order=order, red_yaw={f"R{b['pair']}": round(b["yaw"], 1) for b in boxes if b["color"] == "red"},
                green_pair_at={f"G{k + 1}": gp[k] for k in range(4)}, attempts=attempt + 1, unresolved=bad)
    json.dump(info, open(os.path.join(d, "case.json"), "w"), indent=1)
    return info


def run_case(d, lane, tmo=700):
    info = json.load(open(os.path.join(d, "case.json")))
    L = os.path.join(d, "logs"); os.makedirs(L, exist_ok=True)
    P = info["pitch"]; st = f"{0.62 * P:.3f} {0.55 * P:.3f} 90"
    rng = np.random.default_rng(info["case"] + 77)
    spawn = f"{0.62 * P + rng.normal(0, 0.01):.3f} {0.55 * P + rng.normal(0, 0.01):.3f} {90 + rng.normal(0, 3):.1f}"
    env = dict(os.environ, MOVABLE_WALLS="1", CAM_MAX_FACE_DEG="80", HEADLESS="1", SPEED="1", START=st, SPAWN=spawn, SEED=str(info["case"]),
               LAYOUT=os.path.join(d, "layout.yaml"), TRUTH=os.path.join(d, "truth.yaml"), RUN="event3_run_v20.py",
               ROS_ID=str(20 + lane), FORK_PORT=str(48700 + lane if lane < 8 else 30000 + lane), LOGS=L)
    t0 = time.time()
    for attempt in range(6):                               # start-up races (another lane's controller check, ports): try again
        with open(os.path.join(d, "output.txt"), "w") as out:
            _go(d, env, tmo, out, info)
        txt = open(os.path.join(d, "output.txt")).read()
        if "would fight" not in txt and "Address already in use" not in txt and "sim did not start" not in txt:
            break
        time.sleep(5 + 7 * attempt)
    return time.time() - t0


def _go(d, env, tmo, out, info):
    if True:
        subprocess.run(["timeout", "-s", "INT", str(tmo), "bash", os.path.join(HERE, "run_v1.sh"), "demo", "--pairs"] +
                       [str(p) for p in info["order"]] + ["--max-diff", "0.5"], env=env, stdout=out, stderr=subprocess.STDOUT)


def parse(d):
    info = json.load(open(os.path.join(d, "case.json")))
    txt = open(os.path.join(d, "output.txt")).read() if os.path.exists(os.path.join(d, "output.txt")) else ""
    sim = open(os.path.join(d, "logs", "sim.log")).read() if os.path.exists(os.path.join(d, "logs", "sim.log")) else ""
    import re
    ok = {}
    for k in info["order"]:
        m = re.search(rf"G{k}: STACKED on R(\d), center offset ([\d.]+) cm", sim)
        ok[k] = bool(m and int(m.group(1)) == k and float(m.group(2)) <= 3.0)
    t = re.search(r"done in ([\d.]+) s", txt)
    stops = re.findall(r"\[stop\][^\n]*", txt)
    mv = re.search(r"MOVABLE walls: (\d+) of (\d+) pieces moved more than 2 cm, farthest ([\d.]+) cm", sim)
    wc = re.search(r"wall contacts: (\d+) checks", sim)
    return dict(case=info["case"], pitch=info["pitch"], stacked=sum(ok.values()), ok=ok, time=float(t.group(1)) if t else None,
                stop=stops[0][:140] if stops else "", walls_moved=int(mv.group(1)) if mv else None,
                wall_far=float(mv.group(3)) if mv else None, wall_contacts=int(wc.group(1)) if wc else None,
                red_yaw=info["red_yaw"], order=info["order"], unresolved=info["unresolved"], v19=len(re.findall(r"\[v19\]", txt)),
                force=len(re.findall(r"\[force\]", txt)), crashed="Traceback" in txt + sim)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "gen":
        n, seed, out = int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
        for i in range(n):
            inf = gen_case(i, seed, out)
            print(i, inf["pitch"], inf["order"], "attempts", inf["attempts"], inf["unresolved"])
    else:
        from concurrent.futures import ThreadPoolExecutor
        import queue
        out, lanes = sys.argv[2], int(sys.argv[3])
        cases = sorted(x for x in os.listdir(out) if x.startswith("case"))
        lo, hi = (int(sys.argv[4]), int(sys.argv[5])) if len(sys.argv) > 5 else (0, len(cases))
        off = int(os.environ.get("LANE_OFF", "0")); free = queue.Queue(); [free.put(off + k) for k in range(lanes)]
        def job(c):
            lane = free.get()
            try:
                d = os.path.join(out, c)
                if os.path.exists(os.path.join(d, "result.json")):
                    return
                dt = run_case(d, lane)
                r = parse(d); r["wall_s"] = round(dt)
                json.dump(r, open(os.path.join(d, "result.json"), "w"))
                print(time.strftime("%T"), c, "pitch", r["pitch"], "stacked", r["stacked"], "/4 time", r["time"], r["stop"], flush=True)
            finally:
                free.put(lane)
        with ThreadPoolExecutor(lanes) as ex:
            list(ex.map(job, cases[lo:hi]))
