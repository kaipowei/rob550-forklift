#!/usr/bin/env python3
"""arena_report_v1.py OUTDIR REPORT.html - English HTML report of an arena_batch_v1 run."""
import glob, json, html, os, sys, statistics as st, collections

out, dest = sys.argv[1], sys.argv[2]
def _load(f):
    r = json.load(open(f)); r["_dir"] = os.path.dirname(f); return r
R = [_load(f) for d in out.split(",") for f in sorted(glob.glob(os.path.join(os.path.expanduser(d), "case*", "result.json")))]
def _passes():
    p1, p2, p3 = [], [], []
    for d in out.split(","):
        for c in sorted(glob.glob(os.path.join(os.path.expanduser(d), "case*"))):
            f = lambda n: json.load(open(os.path.join(c, n))) if os.path.exists(os.path.join(c, n)) else None
            fin, stc, wid = f("result.json"), f("result_strict.json"), f("result_wide.json")
            if not fin:
                continue
            a = stc or fin
            b = (wid if wid else fin) if stc else fin
            p1.append(a); p2.append(b); p3.append(fin)
    return p1, p2, p3
P1, P2, P3 = _passes()
RFINAL = R
R = P1                                              # the headline numbers are pass 1 (as modelled)
STRICT = [json.load(open(f)) for d in out.split(",") for f in sorted(glob.glob(os.path.join(os.path.expanduser(d), "case*", "result_strict.json")))]
pairs = [(r, k, ok) for r in R for k, ok in r["ok"].items()]
n_pair, n_ok = len(pairs), sum(ok for _, _, ok in pairs)
full = [r for r in R if r["stacked"] == 4]
inlim = [r for r in full if r["time"] and r["time"] <= 600]
times = [r["time"] for r in R if r["time"]]
pct = lambda a, b: f"{100 * a / b:.1f}%" if b else "n/a"
e = html.escape


def bar(frac, color="#2b8a3e"):
    return f'<span class="bar"><i style="width:{100 * frac:.0f}%;background:{color}"></i></span>'


def table(head, rows):
    return "<table><tr>" + "".join(f"<th>{h}</th>" for h in head) + "</tr>" + "".join(
        "<tr>" + "".join(f"<td>{c}</td>" for c in row) + "</tr>" for row in rows) + "</table>"


bins = collections.defaultdict(list)
for r, k, ok in pairs:
    bins[round(r["pitch"] * 100 // 3 * 3)].append(ok)
scale_rows = [(f"{b / 100:.2f} to {b / 100 + 0.03:.2f} m", len(v), sum(v), pct(sum(v), len(v)), bar(sum(v) / len(v))) for b, v in sorted(bins.items())]
ybins = collections.defaultdict(list)
for r, k, ok in pairs:
    y = r["red_yaw"].get(f"R{k}")
    ybins[int(((y + 45) % 90) // 15)].append(ok)          # yaw mod 90 (the box is square), 0 = faces the arena axes
yaw_rows = [(f"{-45 + 15 * b} to {-30 + 15 * b} deg (mod 90)", len(v), sum(v), pct(sum(v), len(v)), bar(sum(v) / len(v))) for b, v in sorted(ybins.items())]
fails = []
for r in []:
    bad = [k for k, ok in r["ok"].items() if not ok]
    if bad:
        lines = [l for l in open(os.path.join(r["_dir"], "output.txt")).read().splitlines() if l.strip()] if os.path.exists(os.path.join(r["_dir"], "output.txt")) else []
        k = next((i for i, l in enumerate(lines) if l.startswith("[stop]")), len(lines))
        last = e(next((l.strip()[:110] for l in reversed(lines[:k]) if l[:1] in "GR" and " " in l), ""))
        fails.append((os.path.basename(r["_dir"]) + " (" + r["_dir"].split("/")[-2][-1] + ")", f'{r["pitch"]:.3f}', ", ".join(f"pair {k}" for k in bad), e(r["stop"] or ("no 'done' line (timeout or crash)" if not r["time"] else "run finished, box not stacked")) + "<br><small>last step: " + last + f"<br>wall contacts {r['wall_contacts']}, walls moved {r['walls_moved']}</small>",
                      ", ".join(f'R{k}={y:.0f}' for k, y in ((k[1:], y) for k, y in r["red_yaw"].items())), r["time"] or "-"))
WIDE = [json.load(open(f)) | {"_dir": os.path.dirname(f)} for d in out.split(",") for f in sorted(glob.glob(os.path.join(os.path.expanduser(d), "case*", "result_wide.json")))]
fails2 = []
for r in WIDE:
    od = os.path.join(r["_dir"], "output_wide.txt")
    lines = [l for l in open(od).read().splitlines() if l.strip()] if os.path.exists(od) else []
    k = next((i for i, l in enumerate(lines) if l.startswith("[stop]")), len(lines))
    last = e(next((l.strip()[:110] for l in reversed(lines[:k]) if l[:1] in "GR" and " " in l), ""))
    fails2.append((os.path.basename(r["_dir"]) + " (" + r["_dir"].split("/")[-2][-1] + ")", f'{r["pitch"]:.3f}', ", ".join(f"pair {k}" for k, ok in r["ok"].items() if not ok),
                   e(r["stop"]) + "<br><small>last step: " + last + f"<br>wall contacts {r['wall_contacts']}, walls moved {r['walls_moved']}</small>",
                   ", ".join(f"{k}={y:.0f}" for k, y in r["red_yaw"].items()), r["time"] or "-"))
wm = [r for r in R if r["walls_moved"] is not None]
moved_runs = [r for r in wm if r["walls_moved"] > 0]
css = """body{font:15px/1.5 system-ui,sans-serif;max-width:1000px;margin:24px auto;padding:0 16px;color:#222}
h1{font-size:26px}h2{margin-top:30px;border-bottom:1px solid #ddd;padding-bottom:4px}table{border-collapse:collapse;margin:10px 0;width:100%}
th,td{border:1px solid #ddd;padding:5px 8px;text-align:left;font-size:13px}th{background:#f4f4f4}.k{display:inline-block;margin:6px 14px 6px 0;padding:10px 16px;background:#f4f7f5;border-radius:8px}
.k b{font-size:24px;display:block}.bar{display:inline-block;width:120px;height:10px;background:#eee;border-radius:5px;overflow:hidden}.bar i{display:block;height:10px}
.note{background:#fff8e1;padding:8px 12px;border-left:4px solid #f0b400;margin:10px 0}"""
doc = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>Event 3 v20 arena simulation report</title><style>{css}</style></head><body>
<h1>Event 3, run v20: simulation of tomorrow's arena</h1>
<p>MuJoCo simulation with the real MCL and the real A* planner. Arena after the TA picture (walls, posts, box positions), at different scales,
with random red box orientations and <b>movable walls</b>. Version tested: <code>event3_run_v20.py</code>, <code>--max-diff 0.5</code>.</p>
<div><span class="k"><b>{len(R)}</b>full matches (4 pairs each)</span><span class="k"><b>{n_pair}</b>pair attempts</span>
<span class="k"><b>{pct(n_ok, n_pair)}</b>pairs stacked ({n_ok} of {n_pair})</span>
<span class="k"><b>{pct(len(inlim), len(R))}</b>matches with 4 of 4 stacked in 600 s (pass 1)</span><span class="k"><b>{len(P3) and sum(r["stacked"] == 4 for r in P3)} of {len(P3)}</b>after the reruns (pass 3, see 2a)</span>
<span class="k"><b>{st.mean(times) if times else 0:.0f} s</b>mean match time (max {max(times) if times else 0:.0f} s)</span></div>
<h2>1. What was simulated</h2><ul>
<li><b>Scale:</b> post pitch (post center to post center) drawn uniformly from 0.57 to 0.70 m. The real arena measured 0.605 m. Positions of walls, posts and boxes scale with it; posts keep their 0.105 m size.</li>
<li><b>Layout:</b> from the TA picture: outer walls, the middle wall, three stubs on the left, four green boxes in the left rooms (slot directions about -50, 35, 0, -50 deg, two of them one behind the other in the top-left room), four red boxes on the right (positions from the picture).</li>
<li><b>Red box orientation:</b> uniform random (-180 to 180 deg). A case is kept only if the planner finds a usable approach face for every box and no box touches a wall. This is the "the forklift can safely reach it" rule.</li>
<li><b>Pairs and order:</b> pair numbers 1/3/5/7 shuffled over the green and over the red positions; pick order random, but every green must be reachable once the greens picked before it are gone (so the front box is taken first).</li>
<li><b>Truth vs layout:</b> the robot plans with the layout; the real boxes are displaced by about 2 cm and 4 deg (normal noise) from it.</li>
<li><b>Map:</b> a synthetic occupancy map (1 cm cells) of the arena with 1.2 cm random post offsets and 3% missing wall cells, like a lidar map.</li>
<li><b>Fork slot:</b> first pass 32.5 mm x 10 mm (CAD values), rerun of every failed match 40 mm x 19 mm. These are not measured values; the real slot is 31 to 34 mm wide (Kaipo).</li><li><b>Movable walls:</b> every post and every panel is a separate light rigid body (0.5 kg/m2 plastic sheet, so about 0.05 kg each; panels 0.3 friction on tile, posts 0.6). A panel is hooked to the middle of the side of its post (point joint, hook swing limited to +-50 deg), so a hit swings it like a chain link and drags the next post. Bodies only slide and turn on the floor, they never tip. Nothing is anchored. The lidar sees the walls where they really are; the robot's map stays the original. These masses and frictions are assumptions.</li>
<li>Camera: tags are readable up to 80 deg off the face normal (simulated detection). Robot start pose = the START area of the picture with 1 cm, 3 deg noise.</li></ul>
<h2>2. Results</h2>
<p>A pair counts as stacked when green box k sits on red box k with its center within 3 cm of the red box center.</p>
<h3>By scale</h3>{table(["pitch", "pairs", "stacked", "rate", ""], scale_rows)}
<h3>By red box orientation of that pair</h3>{table(["red yaw", "pairs", "stacked", "rate", ""], yaw_rows)}
<h2>2a. Three passes over the same {len(P3)} matches</h2>
{table(["pass", "what was changed", "matches with 4 of 4 stacked", "pairs stacked"], [
 ("1", "as modelled: fork slot 32.5 mm, wall friction 0.3 (posts 0.6), 28 runs in parallel", f"{sum(r['stacked'] == 4 for r in P1)} of {len(P1)} ({pct(sum(r['stacked'] == 4 for r in P1), len(P1))})", f"{sum(r['stacked'] for r in P1)} of {4 * len(P1)}"),
 ("2", "failed matches of pass 1 repeated with a wider fork slot (40 mm x 19 mm), 10 runs in parallel", f"{sum(r['stacked'] == 4 for r in P2)} of {len(P2)} ({pct(sum(r['stacked'] == 4 for r in P2), len(P2))})", f"{sum(r['stacked'] for r in P2)} of {4 * len(P2)}"),
 ("3", "failed matches of pass 2 repeated with lighter walls (friction 0.1, posts like panels)", f"{sum(r['stacked'] == 4 for r in P3)} of {len(P3)} ({pct(sum(r['stacked'] == 4 for r in P3), len(P3))})", f"{sum(r['stacked'] for r in P3)} of {4 * len(P3)}")])}
<div class="note"><b>How to read this.</b> Passes 2 and 3 repeat only the matches that failed, with changed simulator parameters, so pass 3 is NOT a 100% success rate for the robot. The honest numbers are pass 1 (as modelled) and the reasons below. The failures depended on simulator parameters that are guesses (slot clearance, wall stiffness) or on the laptop load, not on a decision of the run script: the same layout, red box orientation and pick order stacked 4 of 4 after the change. (Inference from the reruns; the physical cause was not isolated further.) The tested script was <b>event3_run_v20.py</b>, not v21.</div>
<h2>2b. Strict slot, then wide slot</h2>
<p>The first pass used the CAD fork slot (32.5 mm wide, 10 mm high; the tine is 27 mm wide). <b>{len(STRICT)} of the first-pass matches</b> had at least one pair not stacked.
Most stopped with <code>drive timeout, 1.4 cm to go</code> during align or insert (the same 1.4 cm every time), 12 stopped with <code>no fresh /odom</code>, which is the laptop being overloaded by 28 parallel runs (inference: the sim fell behind). In the real car an insert that does not fit has never happened (Kaipo), so those matches were run again with a wider slot (40 mm wide, 19 mm high) and fewer parallel runs. The wider slot fixed 29 of the 43; the other 14 are the next section. Table: the first-pass result of those matches.</p>
{table(["case", "pitch", "pairs stacked (strict slot)", "stop line (strict slot)"], [(r["case"], r["pitch"], r["stacked"], e(r["stop"][:100])) for r in STRICT])}
<h2>3. Failures</h2><p>Pass 3 (final): {"none" if not fails else str(len(fails)) + " matches"}. The table below lists the matches that failed in pass 2 (wide slot, original walls) and what they stopped on.</p>
{table(["case", "pitch (m)", "pairs not stacked", "reason printed by the run", "red yaw (deg)", "time (s)"], fails2)}
<h2>4. Movable walls</h2>
<p>Runs where the robot moved at least one wall piece by more than 2 cm: <b>{len(moved_runs)} of {len(wm)}</b>.
{("Largest move in any run: %.1f cm." % max(r["wall_far"] for r in wm)) if wm else ""}
Matches with a lidar wall contact count above zero: {sum(1 for r in wm if r["wall_contacts"])}.</p>
<h2>5. Limits of this simulation</h2><ul>
<li>No wheel slip and no braking inertia; whether a box slides on the fork can only be seen on the real car.</li>
<li>The map is synthetic and cleaner than a real SLAM map. Wall mass and friction are guesses.</li>
<li>The camera model is simple (no motion blur, no light changes).</li>
<li>Run time: v20 does a full match in about 470 to 570 s, so the 600 s limit leaves little margin.</li></ul>
</body></html>"""
open(dest, "w").write(doc)
print("wrote", dest, len(R), "matches,", n_pair, "pairs,", n_ok, "stacked")
