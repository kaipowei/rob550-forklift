#!/usr/bin/env python3
"""
event3_run_v14.py - event3_run_v13 plus two things (robot 12/15: the turn after placing R5 hit the R7 stack,
which the camera had measured 7.4 cm off the layout; the run stopped at R3 because that box showed tag 4):

  P2  Every time the camera measures a box at its entry, the box gets its measured place and turn in the A*
      map (/map_plan) and in our own exit checks. Farther than UPDATE_MAX from the layout: not used, warning.
      Only boxes the robot has visited are measured.
  P5  A box has tag k on its two slot faces and k+1 on the other two. Tag k not seen but k+1 seen = the box is
      turned 90 deg:
        red (place): stack from that face (a 90 deg turned stack is fine, Kaipo 12/15).
        green (pick): plan a slot face again and drive there with A*, then align as usual (once).
  ESC A* finds no path (robot left too close to a wall or box, e.g. G5 corner 12/15 on the robot and in the sim):
      look for the nearest spot (least turning among equally near ones) within ESC_R with ESC_CLEAR to every obstacle that a straight line reaches
      (the line may touch, not cross, a wall), turn and drive there (forward or backward, touching is allowed),
      plan again; at most ESC_TRIES times.
UNTESTED on the robot.

    python3 event3_run_v14.py LAYOUT           # same arguments as v13
"""
import math
import sys
import time

import numpy as np

import event3_run_v13 as v13
import event3_run_v10 as v10
import event3_run_v6 as v6
import event3_plan_v1 as P1
import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out

UPDATE_MAX = 0.15                               # m: farther than this from the layout = do not move the box
ESC_R = 0.45                                    # m: search radius for a free spot when A* fails
ESC_CLEAR = 0.24                                # m: robot center to the nearest obstacle there (A* needs 0.20)
ESC_TRIES = 3


class Run(v13.Run):
    swap = {}                                   # {tag k: tag k+1} for the box being placed now
    goto_args = None                            # (a, csv) of the last goto, to drive around a turned box

    def goto(self, x, y, yaw, label, a, csv):
        self.goto_args = (a, csv)
        return super().goto(x, y, yaw, label, a, csv)

    def plan(self, gx, gy, gyaw):
        """ESC: if A* finds no path, move to a free spot nearby and plan again."""
        for k in range(ESC_TRIES + 1):
            try:
                return super().plan(gx, gy, gyaw)
            except Abort as e:
                if "no path" not in str(e) or k == ESC_TRIES:
                    raise
                if not self.escape(k + 1):
                    raise

    def escape(self, n):
        mx, my, myaw = self.map_pose()
        here = float(self.clearance(np.array([[mx, my]]))[0])
        best = None
        for r in np.arange(0.05, ESC_R + 1e-6, 0.025):  # nearest ring first
            ring = []
            for a in np.radians(np.arange(0, 360, 10)):
                px, py = mx + r * math.cos(a), my + r * math.sin(a)
                c = float(self.clearance(np.array([[px, py]]))[0])
                if c < ESC_CLEAR:
                    continue
                t = np.linspace(0, 1, max(2, int(r / 0.01)))
                line = np.stack([mx + t * (px - mx), my + t * (py - my)], axis=1)
                if float(self.clearance(line).min()) < v13.INSIDE:
                    continue                    # the line runs into a wall or box
                d = abs(math.atan2(math.sin(a - myaw), math.cos(a - myaw)))
                ring.append((min(d, math.pi - d), r, px, py, c))   # turn needed: forward or backward
            if ring:
                best = min(ring)[1:]            # in this ring: the spot that needs the least turning
                break
        if not best:
            out(f"   [escape {n}] no path; no free spot within {ESC_R * 100:.0f} cm (clearance here {here * 100:.1f} cm)")
            return False
        r, px, py, c = best
        h = math.atan2(py - my, px - mx)
        back = abs(math.atan2(math.sin(h - myaw), math.cos(h - myaw))) > math.pi / 2
        out(f"   [escape {n}] no path (clearance here {here * 100:.1f} cm): {'back' if back else 'drive'} "
            f"{r * 100:.0f} cm to ({px:.2f}, {py:.2f}), clearance {c * 100:.1f} cm, then plan again")
        self.soft("   escape", "turn", self.rotate_to, self.odom_yaw_for(h + (math.pi if back else 0.0)))
        time.sleep(self.settle)
        self.soft("   escape", "drive", self.drive, -r if back else r, v_max=st.V_SLOT)
        time.sleep(self.settle)
        return True

    def align(self, tag, label):
        return super().align(self.swap.get(tag, tag), label)

    def measure_face(self, tag):
        """Tag face center and normal in the map frame (camera + MCL), 5 samples."""
        self.frame = f"tagCustom48h12:{tag}"
        _, (px, py, nx, ny) = self.tag(timeout=10.0, samples=5)
        ox, oy, oyaw = self.pose()
        mx, my, myaw = self.map_pose()
        dth = myaw - oyaw
        c, s = math.cos(dth), math.sin(dth)
        return (mx + c * (px - ox) - s * (py - oy), my + s * (px - ox) + c * (py - oy),
                c * nx - s * ny, s * nx + c * ny)

    def move_box(self, box, x, y, yaw, label):
        """P2: put the box at its measured place in the planner and send the new A* map."""
        lay, gone = self.sent
        moved = math.hypot(x - box.x, y - box.y)
        turn = math.degrees(math.atan2(math.sin(yaw - box.yaw), math.cos(yaw - box.yaw)))
        box.x, box.y, box.yaw = x, y, yaw
        lay.cells[box.name] = lay._box_cells(box, lay.slam_occ.shape)
        self.publish_map(lay, gone)
        out(f"{label:<10} map: {box.name} moved {moved * 100:.1f} cm, turned {turn:+.0f} deg to the measured place")

    def check_face(self, e, max_diff, label, around=False):
        self.swap = {}
        try:
            tx, ty, nx, ny = self.measure_face(e.tag)
        except Abort as err:
            other = e.tag + 1
            seen = self.seen_tags()
            if other not in seen:
                raise Abort(f"{err}. Looking for tag {e.tag} ({e.box.name}), camera sees {seen or 'no tag'}")
            return self.turned_box(e, other, max_diff, label, around)
        fx, fy, _, _ = e.box.face(e.side)
        diff = math.hypot(tx - fx, ty - fy)
        out(f"{label:<10} tag {e.tag} face in map ({tx:.3f}, {ty:.3f}), layout ({fx:.3f}, {fy:.3f}), "
            f"diff {diff * 100:.1f} cm")
        if diff > max_diff:
            raise Abort(f"tag {e.tag} is {diff * 100:.0f} cm from where {e.box.name} should be "
                        f"(limit {max_diff * 100:.0f} cm): wrong box or wrong layout, not inserting")
        if diff <= UPDATE_MAX:
            self.move_box(e.box, tx - P1.FACE * nx, ty - P1.FACE * ny,
                          math.atan2(ny, nx) - e.side * math.pi / 2, label)
        else:
            out(f"{label:<10} [warn] {diff * 100:.0f} cm off the layout: map NOT updated (limit {UPDATE_MAX * 100:.0f} cm)")

    def turned_box(self, e, other, max_diff, label, around):
        """P5: tag e.tag not seen, tag other (= e.tag + 1) seen: the box is turned 90 deg."""
        b = e.box
        tx, ty, nx, ny = self.measure_face(other)
        cx, cy = tx - P1.FACE * nx, ty - P1.FACE * ny
        diff = math.hypot(cx - b.x, cy - b.y)
        out(f"{label:<10} tag {e.tag} not seen but tag {other} is: {b.name} is turned 90 deg "
            f"(center {diff * 100:.1f} cm from the layout)")
        if diff > max_diff:
            raise Abort(f"tag {other} is {diff * 100:.0f} cm from where {b.name} should be: wrong box or wrong layout")
        self.move_box(b, cx, cy, math.atan2(ny, nx) - math.pi / 2, label)      # tag k+1 faces are sides 1, 3
        if b.color == "red":
            self.swap = {e.tag: other}
            out(f"{label:<10} stacking from the tag {other} face (the stack ends up turned 90 deg)")
            return
        if around:
            raise Abort(f"{b.name}: still no slot face after going around once")
        lay, gone = self.sent
        good, bad = lay.entries(b.name, gone)
        if not good:
            raise Abort(f"{b.name} is turned 90 deg and no slot face can be reached: {'; '.join(bad)}")
        mx, my, _ = self.map_pose()
        new = min(good, key=lambda n: math.hypot(n.x - mx, n.y - my))
        out(f"{label:<10} going around to a slot face: {new}")
        self.soft(label, "back-up before going around", self.drive, -0.10, v_max=st.V_SLOT)
        a, csv = self.goto_args
        self.goto(new.x, new.y, new.yaw, f"{b.name} goto", a, csv)
        return self.check_face(new, max_diff, label, around=True)


v6.Run = Run                                    # v6.main takes the class from this name

if __name__ == "__main__":
    if not any(a == "--v" or a.startswith("--v=") for a in sys.argv[1:]):
        sys.argv += ["--v", str(v10.V_GOTO)]
    sys.exit(v6.main())
