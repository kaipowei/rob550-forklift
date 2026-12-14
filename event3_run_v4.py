#!/usr/bin/env python3
"""
event3_run_v4.py - the whole Event 3 run on a known layout: odd tag = pick, even tag = place.

v4 (2026-12-13, robot run stopped by "read 132 failed 5 times" while lifting crate 5):
  fork servo communication errors never stop the run (Kaipo: ignore them, check the fork before the
  match instead). fork_go() sends the same move again up to FORK_RESENDS times, then goes on.
v3 (faster for testing, 2026-12-13): GOTO only (docking and exits unchanged):
  --v 0.20 (was 0.12), --kv 3.0 slow-down gain (stack_test K_V 1.5), --settle 0.2 s (was 0.5).
v2 (robot run 2026-12-13: pick 5 worked, then "no room to back up" next to crate 5):
  - EXIT first backs straight out along the insert line to RETRACE_D from the tag face (the robot just
    drove that line, so no map check), then searches the map for a turn point as in v1.
  - the picked crate is removed from the obstacles (it is on the forks).
  - --carrying: the robot already holds the first pair's crate (skip goto + pick, start with EXIT);
    --back-first D: then first drive D m straight back (the insert line is not known after a restart).
  - logs the camera's tag position in the MAP frame (to correct the layout file).
For every pair [pick, place] in the layout (maps/event3_layout_v3.yaml):
  GOTO  entry of the pick crate   A* (navigation_node) + our turn / straight driving (goto_test_v1.Nav)
  PICK  stack_test_v10_1: fork insert -> align on the tag -> insert -> fork carry
  EXIT  straight back, out of the room, to the first point with room to turn in place (see exit_back)
  GOTO  entry of the place crate
  PLACE stack_test_v10_1: fork stack -> align -> insert -> release -> back out 0.15
  EXIT
Only this script sends /cmd_vel (no controller_node). Needs start_nav_pipeline_v1.sh and apriltag,
and the MCL start pose set (goto_test_v1.py init X Y YAW_DEG).

    python3 event3_run_v4.py maps/event3_layout_v3.yaml                # real robot (fork + camera)
    python3 event3_run_v4.py maps/event3_layout_v3.yaml --sim          # with sim/map_sim_v1.py: no fork, no camera,
                                                                       # docking drives straight on the map pose
    python3 event3_run_v4.py maps/event3_layout_v3.yaml --pairs 7:4    # only some pairs, in this order

EXIT rule (v1): drive straight backward along the current heading. Take the first point at least
MIN_BACK back that has TURN_CLEAR clearance (robot center to the nearest wall / crate on /map_plan;
the robot + forks sweep a 0.20 m circle when turning in place). Stop searching where the line gets
closer than LINE_CLEAR to an obstacle. No point found: back to the point with the most clearance.
The next GOTO starts with a turn in place there.

Logs: ~/pipeline_logs/latest/event3_v4_<time>/steps.txt, waypoints.csv, run.csv
"""
import argparse
import math
import os
import subprocess
import time

import numpy as np
import yaml
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
import rclpy

import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out, wrap
from goto_test_v1 import Nav
from goto_test_v2 import wait_map

FORK_RESENDS = 3       # v4: fork move attempts on a servo communication error, then ignore it


def fork_go(fork, name, label):
    """v4: st.fork_to, but a servo communication error (read / write failed) never stops the run.
    The same goal is sent again (safe to repeat); after FORK_RESENDS tries we go on anyway."""
    for k in range(FORK_RESENDS):
        try:
            return st.fork_to(fork, name, label)
        except RuntimeError as e:
            if "failed" not in str(e):          # not a communication error (e.g. stuck, not calibrated)
                raise
            out(f"{label:<12} {name}: servo communication error ({e}), resend {k + 1}/{FORK_RESENDS}")
            time.sleep(0.3)
    out(f"{label:<12} {name}: [warn] no confirmation from the servo, going on (check the fork!)")
    time.sleep(1.5)                             # give the move time to finish

FACE = 0.05             # crate center -> tag face (m)
D_PICK = 0.086          # stack_test --d default: tag face -> robot center at the end of the insert
D_PLACE = 0.091         # stack_test --d-place default
BACK_PLACE = 0.15       # stack_test --back default
TURN_CLEAR = 0.22       # 0.20 swept radius (robot + forks + crate, from the dimension yaml) + 2 cm
LINE_CLEAR = 0.11       # half width 0.0965 + 1.5 cm, while backing
MIN_BACK = 0.10
MAX_BACK = 0.80
RETRACE_D = 0.30       # v2: back out along the insert line to this distance from the tag face (= stack_test d_stage)


class Layout:
    def __init__(self, path):
        d = yaml.safe_load(open(path))
        self.crates = {c["tag"]: c for c in d["crates"]}
        self.pairs = [tuple(p) for p in d["pairs"]]
        self.entry_d = {int(k): float(v) for k, v in d["entry_d"].items()}

    def face(self, tag):
        c = self.crates[tag]
        th = math.radians(c["yaw_deg"])
        return c["x"] + FACE * math.cos(th), c["y"] + FACE * math.sin(th), math.cos(th), math.sin(th)

    def entry(self, tag):
        fx, fy, nx, ny = self.face(tag)
        d = self.entry_d[tag]
        return fx + d * nx, fy + d * ny, math.atan2(-ny, -nx)


class Run(Nav):
    def __init__(self, out_dir):
        super().__init__(out_dir)
        self.d_stage = 0.30                         # stack_test --d-stage default (main() sets these there)
        self.slant = math.radians(30.0)             # stack_test --slant default
        self.occ_pts = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.n.create_subscription(OccupancyGrid, "/map_plan", self._on_map, qos)
        self.event_pub = self.n.create_publisher(String, "/sim/event", 10)

    def _on_map(self, m):
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        j, i = np.nonzero(g > 50)
        r = m.info.resolution
        self.occ_pts = np.stack([m.info.origin.position.x + (i + 0.5) * r,
                                 m.info.origin.position.y + (j + 0.5) * r], axis=1)
        self.dropped = np.zeros(len(self.occ_pts), bool)

    def event(self, text):
        self.event_pub.publish(String(data=text))

    def drop_crate(self, lay, tag):
        """v2: the crate is on the forks: remove its cells (layout position + 3 cm) from the obstacles."""
        c = lay.crates[tag]
        th = math.radians(c["yaw_deg"])
        dx, dy = self.occ_pts[:, 0] - c["x"], self.occ_pts[:, 1] - c["y"]
        u, v = dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th)
        half = 0.05 + 0.03
        self.dropped |= (np.abs(u) < half) & (np.abs(v) < half)

    def clearance(self, pts):
        """Distance from each point (N x 2) to the nearest occupied cell of /map_plan."""
        if self.occ_pts is None:
            raise Abort("no /map_plan received")
        occ = self.occ_pts[~self.dropped]
        d = np.full(len(pts), np.inf)
        for k in range(0, len(occ), 4000):
            c = occ[k:k + 4000]
            d = np.minimum(d, np.sqrt(((pts[:, None, :] - c[None, :, :]) ** 2).sum(-1)).min(axis=1))
        return d

    def goto(self, x, y, yaw, label, a, csv):
        t0 = time.time()
        mx, my, myaw = self.map_pose()
        path = self.plan(x, y, yaw)
        out(f"{label:<10} A* {len(path)} waypoints from ({mx:.2f}, {my:.2f}) to ({x:.2f}, {y:.2f}, "
            f"{math.degrees(yaw):.0f} deg)")
        kv_old, st.K_V = st.K_V, a.kv                 # v3: faster slow-down, GOTO only
        try:
            ax, ay, ayaw = self.follow(path, yaw, a.v, a.settle, csv)
        finally:
            st.K_V = kv_old
        out(f"{label:<10} arrived: error {math.hypot(x - ax, y - ay) * 100:.1f} cm, "
            f"{math.degrees(wrap(yaw - ayaw)):.1f} deg (MCL)  {time.time() - t0:.1f} s")

    def exit_back(self, label, otag=None):
        """v2: otag (odom tag from align) given: first straight back along the insert line to RETRACE_D."""
        t0 = time.time()
        if otag is not None:
            px, py, nx, ny = otag
            ox, oy, _ = self.pose()
            along = (ox - px) * nx + (oy - py) * ny
            if along < RETRACE_D:
                moved = self.drive(-(RETRACE_D - along), v_max=st.V_SLOT)
                out(f"{label:<10} retrace {-moved * 100:.1f} cm along the insert line (was {along:.3f} m from the tag)")
            time.sleep(self.settle)
        mx, my, myaw = self.map_pose()
        ux, uy = -math.cos(myaw), -math.sin(myaw)
        s = np.arange(0.0, MAX_BACK + 0.13, 0.01)
        c = self.clearance(np.stack([mx + s * ux, my + s * uy], axis=1))
        best, pick = None, None
        for k, sk in enumerate(s):
            if sk > MAX_BACK:
                break
            ahead = c[k:k + 13]                     # the rear reaches 0.125 m behind the center
            if sk > 0.03 and ahead.min() < LINE_CLEAR:
                break
            if sk >= MIN_BACK and (best is None or c[k] > c[best]):
                best = k
            if sk >= MIN_BACK and c[k] >= TURN_CLEAR:
                pick = k
                break
        k = pick if pick is not None else best
        if k is None:
            out(f"{label:<10} no turn point behind (clearance here {c[0] * 100:.1f} cm): turning here")
            return
        moved = self.drive(-float(s[k]))
        out(f"{label:<10} back {-moved * 100:.1f} cm to clearance {c[k] * 100:.1f} cm"
            + ("" if pick is not None else f" (best found, below {TURN_CLEAR * 100:.0f} cm)")
            + f"  {time.time() - t0:.1f} s")

    def log_tag_map(self, lay, tag, otag, label):
        """v2: camera tag position in the map frame vs the layout (to correct the layout file)."""
        px, py, nx, ny = otag
        ox, oy, oyaw = self.pose()
        mx, my, myaw = self.map_pose()
        dth = myaw - oyaw
        c, s_ = math.cos(dth), math.sin(dth)
        tx = mx + c * (px - ox) - s_ * (py - oy)
        ty = my + s_ * (px - ox) + c * (py - oy)
        tn = math.degrees(math.atan2(s_ * nx + c * ny, c * nx - s_ * ny))
        fx, fy, lnx, lny = lay.face(tag)
        out(f"{label:<10} tag {tag} face in map (camera + MCL): ({tx:.3f}, {ty:.3f}) normal {tn:.1f} deg;  "
            f"layout ({fx:.3f}, {fy:.3f}) {math.degrees(math.atan2(lny, lnx)):.1f} deg;  "
            f"diff {math.hypot(tx - fx, ty - fy) * 100:.1f} cm")

    def dock_sim(self, lay, tag, d_final, label):
        """--sim only: face the tag and drive straight until the robot center is d_final from the face."""
        t0 = time.time()
        fx, fy, nx, ny = lay.face(tag)
        self.event(f"dock {tag}")
        self.rotate_to(self.odom_yaw_for(math.atan2(-ny, -nx)))
        time.sleep(0.3)
        mx, my, _ = self.map_pose()
        along = (mx - fx) * nx + (my - fy) * ny
        lat = (-(mx - fx) * ny + (my - fy) * nx) * 100
        self.drive(along - d_final, v_max=st.V_SLOT)
        out(f"{label:<10} sim dock: started {along:.3f} m out, lateral {lat:.1f} cm  {time.time() - t0:.1f} s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--sim", action="store_true", help="with sim/map_sim_v1.py: no fork, no camera")
    ap.add_argument("--pairs", nargs="*", help="e.g. 5:8 7:4 (default: the layout's pairs)")
    ap.add_argument("--v", type=float, default=0.20)
    ap.add_argument("--kv", type=float, default=3.0, help="v3: GOTO slow-down gain (1/s)")
    ap.add_argument("--settle", type=float, default=0.2)
    ap.add_argument("--carrying", action="store_true", help="v2: already holding the first pick crate")
    ap.add_argument("--back-first", type=float, default=0.0,
                    help="v2, with --carrying: first drive straight back this far (m), e.g. 0.21 = out of the slot line")
    a = ap.parse_args()
    lay = Layout(a.layout)
    pairs = [tuple(int(t) for t in p.split(":")) for p in a.pairs] if a.pairs else lay.pairs
    for pick, place in pairs:
        if pick % 2 != 1 or place % 2 != 0:
            print(f"pair {pick}:{place}: pick must be an odd tag and place an even tag")
            return 1
        for t in (pick, place):
            if t not in lay.crates:
                print(f"tag {t} is not in the layout")
                return 1
    if subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode == 0:
        print("controller_node is running and would fight over /cmd_vel: stop it first")
        return 1
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/event3_v4_{'sim_' if a.sim else ''}{time.strftime('%H%M%S')}")
    os.makedirs(out_dir, exist_ok=True)
    st.STEPS = open(f"{out_dir}/steps.txt", "a")
    st.STEPS.write(f"# {' '.join(os.sys.argv)}\n")
    fork = None
    if not a.sim:
        from forklift_v5 import Forklift
        fork = Forklift()
    rclpy.init()
    r = Run(out_dir)
    r.settle = a.settle
    t_all = time.time()
    try:
        t0 = time.time()
        while r.odom is None or r.occ_pts is None:
            if time.time() - t0 > 20:
                raise Abort("no /odom or /map_plan after 20 s")
            time.sleep(0.1)
        wait_map(r)                                 # v4: was a fixed 1 s (too short sometimes)
        mx, my, myaw = r.map_pose()
        out(f"start ({mx:.3f}, {my:.3f}, {math.degrees(myaw):.0f} deg), pairs {pairs}. Logs: {out_dir}")
        input("Enter = run everything (Ctrl+C = stop) ")
        with open(f"{out_dir}/waypoints.csv", "w", buffering=1) as csv:
            csv.write("k,wx,wy,seg_m,heading_off_deg,mcl_x,mcl_y,mcl_yaw_deg,err_cm,odom_moved_m,time_s\n")
            for n_pair, (pick, place) in enumerate(pairs):
                out(f"==== pair {pick} -> {place}")
                otag = None
                if a.carrying and n_pair == 0:
                    out(f"{pick:<10} --carrying: crate {pick} is already on the forks")
                    if a.back_first > 0:
                        moved = r.drive(-a.back_first, v_max=st.V_SLOT)
                        out(f"{pick:<10} --back-first {-moved * 100:.1f} cm")
                    if a.sim:
                        r.event(f"attach {pick}")
                else:
                    if fork:
                        fork_go(fork, "insert", f"{pick} fork")
                    r.goto(*lay.entry(pick), f"{pick} goto", a, csv)
                    if a.sim:
                        r.dock_sim(lay, pick, D_PICK, f"{pick} pick")
                        r.event(f"attach {pick}")
                    else:
                        otag = r.align(pick, f"{pick} align")
                        r.log_tag_map(lay, pick, otag, f"{pick} tag")
                        r.insert(otag, D_PICK, f"{pick} ins")
                        fork_go(fork, "carry", f"{pick} fork")
                r.event("undock")
                r.drop_crate(lay, pick)
                r.exit_back(f"{pick} exit", otag)
                r.goto(*lay.entry(place), f"{place} goto", a, csv)
                if a.sim:
                    r.dock_sim(lay, place, D_PLACE, f"{place} place")
                    r.event(f"release {place}")
                else:
                    fork_go(fork, "stack", f"{place} fork")
                    otag = r.align(place, f"{place} align")
                    r.log_tag_map(lay, place, otag, f"{place} tag")
                    r.insert(otag, D_PLACE, f"{place} ins")
                    fork_go(fork, "release", f"{place} fork")
                moved = r.drive(-BACK_PLACE, v_max=st.V_SLOT)
                out(f"{str(place) + ' back':<10} back out {-moved * 100:.1f} cm")
                r.event("undock")
                r.exit_back(f"{place} exit", None if a.sim else otag)
        out(f"done in {time.time() - t_all:.1f} s. Logs: {out_dir}")
        return 0
    except (Abort, RuntimeError, KeyboardInterrupt, EOFError) as e:
        print()
        out(f"[stop] {'Ctrl+C' if isinstance(e, KeyboardInterrupt) else e}  after {time.time() - t_all:.1f} s")
        r.stop(0.5)
        return 1
    except Exception:
        r.stop(0.5)
        raise
    finally:
        if fork:
            fork.close()                            # torque stays on
        r.ex.shutdown(timeout_sec=1.0)
        r.spin_thread.join(timeout=2.0)
        r.run_csv.close()
        r.n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
