#!/usr/bin/env python3
"""
event3_run_v5.py - the whole Event 3 run on a layout in the new format (event3_plan_v1.py):
green pair k onto red pair k, faces and order chosen by the planner.

Driving, exit and fork handling are inherited from event3_run_v4 (Run, fork_go). New in v5:
  - layout format "boxes" (color, pair, x, y, yaw of a slot face); any face of the red box
  - at every entry, BEFORE moving in: measure the tag once and compare with the layout. Farther than
    --max-diff (default 0.20 m) = stop (two boxes carry the same tag numbers)
  - tag not visible: prints which tags the camera does see
  - pick order: --pairs, else "order" in the layout. After a pick the box is removed from /map_plan,
    so navigation_node can plan through where it stood

    python3 event3_run_v5.py maps/event3_layout_v5.yaml                 # real robot
    python3 event3_run_v5.py maps/event3_layout_v5.yaml --pairs 7 3     # this order
    python3 event3_run_v5.py maps/event3_layout_v5.yaml --sim           # sim/map_sim_v2.py, no fork / camera
    python3 event3_run_v5.py LAYOUT --pairs 3 --carrying --back-first 0.21   # box already on the forks

Needs start_nav_pipeline_v1.sh with TAGS=1 and the start pose set (goto_test_v2.py init X Y YAW).
Logs: ~/pipeline_logs/latest/event3_v5_<time>/steps.txt, waypoints.csv, run.csv
"""
import argparse
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid

import event3_plan_v1 as plan
import event3_run_v4 as v4
import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out
from goto_test_v2 import wait_map


class Run(v4.Run):
    def __init__(self, out_dir):
        super().__init__(out_dir)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.n.create_publisher(OccupancyGrid, "/map_plan", qos)

    def publish_map(self, lay, gone):
        """Send navigation_node (and our own exit check) the A* map without the boxes in gone."""
        occ, free = lay.grid(gone)
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.info.resolution = lay.res
        m.info.height, m.info.width = occ.shape
        m.info.origin.position.x, m.info.origin.position.y = lay.ox, lay.oy
        m.info.origin.orientation.w = 1.0
        m.data = np.where(occ, 100, np.where(free, 0, -1)).astype(np.int8).ravel().tolist()
        self.map_pub.publish(m)
        time.sleep(0.5)                              # let it arrive before the next A* request

    def seen_tags(self):
        """Tag numbers the camera saw in the last second."""
        seen = []
        for k in range(1, 9):
            try:
                tf = self.buf.lookup_transform("base_footprint", f"tagCustom48h12:{k}", Time())
            except Exception:
                continue
            if (self.n.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds < 1.0e9:
                seen.append(k)
        return seen

    def check_face(self, e, max_diff, label):
        """Robot stands at the entry: is the tag where the layout says? (Nothing has moved toward it yet.)"""
        self.frame = f"tagCustom48h12:{e.tag}"
        try:
            _, (px, py, nx, ny) = self.tag(timeout=10.0, samples=5)
        except Abort as err:
            raise Abort(f"{err}. Looking for tag {e.tag} ({e.box.name}), camera sees {self.seen_tags() or 'no tag'}")
        ox, oy, oyaw = self.pose()
        mx, my, myaw = self.map_pose()
        dth = myaw - oyaw
        c, s = math.cos(dth), math.sin(dth)
        tx, ty = mx + c * (px - ox) - s * (py - oy), my + s * (px - ox) + c * (py - oy)
        fx, fy, _, _ = e.box.face(e.side)
        diff = math.hypot(tx - fx, ty - fy)
        out(f"{label:<10} tag {e.tag} face in map ({tx:.3f}, {ty:.3f}), layout ({fx:.3f}, {fy:.3f}), "
            f"diff {diff * 100:.1f} cm")
        if diff > max_diff:
            raise Abort(f"tag {e.tag} is {diff * 100:.0f} cm from where {e.box.name} should be "
                        f"(limit {max_diff * 100:.0f} cm): wrong box or wrong layout, not inserting")

    def dock_sim(self, e, d_final, label):
        """--sim only: face the box and drive straight until the robot center is d_final from the face."""
        t0 = time.time()
        fx, fy, nx, ny = e.box.face(e.side)
        self.event(f"dock {e.box.name}")
        self.rotate_to(self.odom_yaw_for(math.atan2(-ny, -nx)))
        time.sleep(0.3)
        mx, my, _ = self.map_pose()
        along = (mx - fx) * nx + (my - fy) * ny
        self.drive(along - d_final, v_max=st.V_SLOT)
        out(f"{label:<10} sim dock: started {along:.3f} m out  {time.time() - t0:.1f} s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--sim", action="store_true", help="with sim/map_sim_v2.py: no fork, no camera")
    ap.add_argument("--pairs", nargs="*", type=int, help="green pair numbers in run order, e.g. 7 3")
    ap.add_argument("--max-diff", type=float, default=0.20, help="max tag distance from the layout (m)")
    ap.add_argument("--v", type=float, default=0.20)
    ap.add_argument("--kv", type=float, default=3.0)
    ap.add_argument("--settle", type=float, default=0.2)
    ap.add_argument("--carrying", action="store_true", help="already holding the first green box")
    ap.add_argument("--back-first", type=float, default=0.0, help="with --carrying: drive back this far first (m)")
    a = ap.parse_args()
    if a.carrying and not a.pairs:
        ap.error("--carrying needs --pairs (the first one is the box on the forks)")
    lay = plan.Layout(a.layout)
    if subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode == 0:
        print("controller_node is running and would fight over /cmd_vel: stop it first")
        return 1
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/event3_v5_{'sim_' if a.sim else ''}{time.strftime('%H%M%S')}")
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
        wait_map(r)
        mx, my, myaw = r.map_pose()
        try:
            steps, total, _ = plan.plan_order(lay, (mx, my), a.pairs)
        except ValueError as e:
            raise Abort(f"plan: {e}")
        out(f"start ({mx:.3f}, {my:.3f}, {math.degrees(myaw):.0f} deg). Logs: {out_dir}")
        for n, (g, red, _) in enumerate(steps, 1):
            out(f"step {n}: pick {g}")
            out(f"        place {red}")
        out(f"total path {total:.2f} m")
        input("Enter = run everything (Ctrl+C = stop) ")
        gone = set()                                 # green boxes no longer on the floor
        r.publish_map(lay, gone)
        with open(f"{out_dir}/waypoints.csv", "w", buffering=1) as csv:
            csv.write("k,wx,wy,seg_m,heading_off_deg,mcl_x,mcl_y,mcl_yaw_deg,err_cm,odom_moved_m,time_s\n")
            for n, (g, red, _) in enumerate(steps):
                G, R = g.box.name, red.box.name
                out(f"==== {G} -> {R}")
                otag = None
                if a.carrying and n == 0:
                    out(f"{G:<10} --carrying: already on the forks")
                    if a.back_first > 0:
                        moved = r.drive(-a.back_first, v_max=st.V_SLOT)
                        out(f"{G:<10} --back-first {-moved * 100:.1f} cm")
                    r.event(f"attach {G}")
                else:
                    if fork:
                        v4.fork_go(fork, "insert", f"{G} fork")
                    r.goto(g.x, g.y, g.yaw, f"{G} goto", a, csv)
                    if a.sim:
                        r.dock_sim(g, v4.D_PICK, f"{G} pick")
                        r.event(f"attach {G}")
                    else:
                        r.check_face(g, a.max_diff, f"{G} check")
                        r.event(f"dock {G}")
                        otag = r.align(g.tag, f"{G} align")
                        r.insert(otag, v4.D_PICK, f"{G} ins")
                        r.event(f"attach {G}")
                        v4.fork_go(fork, "carry", f"{G} fork")
                r.event("undock")
                gone.add(G)
                r.publish_map(lay, gone)
                r.exit_back(f"{G} exit", otag)
                r.goto(red.x, red.y, red.yaw, f"{R} goto", a, csv)
                if a.sim:
                    r.dock_sim(red, v4.D_PLACE, f"{R} place")
                    r.event(f"release {R}")
                else:
                    v4.fork_go(fork, "stack", f"{R} fork")
                    r.check_face(red, a.max_diff, f"{R} check")
                    r.event(f"dock {R}")
                    otag = r.align(red.tag, f"{R} align")
                    r.insert(otag, v4.D_PLACE, f"{R} ins")
                    v4.fork_go(fork, "release", f"{R} fork")
                    r.event(f"release {R}")
                moved = r.drive(-v4.BACK_PLACE, v_max=st.V_SLOT)
                out(f"{R + ' back':<10} back out {-moved * 100:.1f} cm")
                r.event("undock")
                r.exit_back(f"{R} exit", None if a.sim else otag)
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
