#!/usr/bin/env python3
"""
stack_test_v10_1.py - camera + odometry only (no lidar, no SLAM, no map, no RTR): pick a box, or place it on another.

v10_1: no start limits (distance and angle are only logged), to find how far / how turned it still works.
v10 (faster, constants only): no "tag after" check; 15 tag samples (was 30); fork 60 mm/s (was 30);
    align moves 0.12 m/s and 0.9 rad/s (was 0.08 / 0.6), insert and back-out stay at 0.08 (fork in a slot);
    settle after each stop 0.15 s (was 0.3).
v9: no leg along the normal after turning square: the robot stays on the normal (>= D_MIN_LINE 0.24,
    fork tips ~4 cm before the box) and measures there (backing to staging would hit the wall in a
    tight space; v7/v8 also had the sign wrong and drove FORWARD to 0.179 with the tips in the slot).
    Next round backs up straight only as much as needed. No turning in place closer than D_NO_TURN.
v8: start angle limit 25 -> 35 deg (the robot turns to the tag before measuring).
v7: align for a tight space: forward slanted (<= 30 deg) onto the tag normal (never closer than
    D_MIN_LINE, fork tips ~4 cm before the box), turn square, then straight BACK along the normal
    to the staging point. Only if there is no room ahead: a short straight back-up first.
    Before each measurement the robot turns to put the tag in the image center (v6 round 1 was
    measured at -24 deg; its normal was ~8 deg off). Each round logs the tag position / normal in odom.
    Final measurement after the last round says aligned or not (v6 always said NOT aligned).
v6: no controller_node. This script drives with /cmd_vel and /odom feedback itself:
    rotate_to(yaw)   turn in place to an odom heading (1 deg)
    drive(dist)      straight forward (+) or back (-), heading held (3 mm)
    align(tag)       up to ALIGN_ROUNDS rounds: measure the tag (30 samples); done if lateral < 5 mm
                     and angle < 3 deg; else turn -> straight -> turn square to a staging point on the
                     tag normal and measure again. Staging point: D_STAGE ahead if the slant is <= 30 deg,
                     else BEHIND the robot (reverse), far enough back for a 30 deg slant.
                     Not aligned after the last round: insert anyway (user choice B).
    insert(d)        straight along the tag normal to d (no lateral correction, no arc).
    v5 and older used RTR (it drove in slanted and turned inside the slot).
v5: pre-point. v4: full mode, --d-place, fork "stuck" tolerance. v3: place lifts before measuring.
v2: forklift_v5 (servo retry).

    ~/forklift/restart_cam_pipeline_v2.sh          # bringup + apriltag only (no controller!)
    python3 stack_test_v10_1.py pick 3                # fork insert -> align -> insert -> carry
    python3 stack_test_v10_1.py place 4               # (box on fork) fork stack -> align -> insert -> release -> back out
    python3 stack_test_v10_1.py full 3 4              # pick 3, then place on 4 in one run

    --d        pick: final tag face -> robot center (m), default 0.086
    --d-place  place: same for the lower box, default 0.091 (v3 place reached odom 0.081 and was ~1 cm too far)
    --d-stage  staging distance on the tag normal (m), default 0.30 (fork tips ~10 cm before the box)
    --slant    v7: max slant when driving onto the normal (deg), default 30. Bigger = less back-up, more turning
    --back     place: back out after release (m), default 0.15

Ctrl+C or any error: zero /cmd_vel. No controller, so no restart is needed between runs.
Logs: ~/pipeline_logs/latest/stack_v10_1_<mode>_<time>/steps.txt, run.csv (10 Hz).
"""
import argparse
import math
import os
import subprocess
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

from forklift_v5 import Forklift, HEIGHTS

# ---- measuring ----
SAMPLES = 15            # tag detections averaged per measurement (angle is noisy); v10: was 30
MAX_START_D = 0.60      # refuse if the tag is farther than this (m)
MAX_START_ANGLE = 35.0  # refuse if the heading is off the tag normal by more (deg); v8: was 25
# ---- align ----
ALIGN_ROUNDS = 3
ALIGN_LAT_CM = 0.5      # aligned if |lateral| below this ...
ALIGN_ANGLE = 3.0       # ... and |angle| below this (deg)
MAX_SLANT = math.radians(30)   # steepest slant when driving to the staging point
D_MIN_LINE = 0.24       # v7: closest point on the normal to drive to (m); fork tips at 0.198
D_NO_TURN = 0.22        # v9: robot center closer than this to the tag: fork tips may be in the slot, never turn
CENTER_TOL = math.radians(2.0)  # v7: turn to the tag first if it is more than this off the image center
MIN_MOVE = 0.005        # closer than this to the staging point: only turn square (m)
# ---- motion (/cmd_vel) ----
LOOP_DT = 0.02
V_MAX, V_MIN, K_V = 0.12, 0.02, 1.5        # m/s, m/s, 1/s; v10: V_MAX was 0.08
V_SLOT = 0.08                               # v10: insert and back-out (fork in a slot)
DIST_TOL = 0.003                            # m
W_MAX, W_MIN, K_W = 0.9, 0.15, 2.0          # rad/s, rad/s, 1/s; v10: W_MAX was 0.6
YAW_TOL = math.radians(1.0)
K_HOLD = 2.0                                # heading hold while driving (1/s)
ACCEL = 0.2                                 # m/s^2, ramp up only
MOVE_TIMEOUT = 10.0                         # s per motion
# ---- fork ----
FORK_SPEED = 60.0       # mm/s; v10: was 30
FORK_TOL_MM = 3.0       # a "stuck" fork move this close to the target counts as arrived


class Abort(Exception):
    pass


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Runner:
    def __init__(self, out_dir):
        self.frame = None
        self.n = rclpy.create_node("stack_test_v10_1")
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self.n)
        self.cmd_pub = self.n.create_publisher(Twist, "/cmd_vel", 10)
        self.odom = None                            # (x, y, yaw, wall time)
        self.n.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self.cmd = (0.0, 0.0)
        self.run_csv = open(f"{out_dir}/run.csv", "w", buffering=1)
        self.run_csv.write("t,odom_x,odom_y,odom_yaw_deg,cmd_vx,cmd_wz\n")
        self.t0 = time.time()
        self.n.create_timer(0.1, self._tick)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.n)
        self.spin_thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.spin_thread.start()

    # ---------- callbacks ----------
    def _on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation), time.time())

    def _tick(self):
        if self.odom is None:
            return
        x, y, yaw, _ = self.odom
        self.run_csv.write(f"{time.time() - self.t0:.2f},{x:.4f},{y:.4f},{math.degrees(yaw):.2f},"
                           f"{self.cmd[0]:.3f},{self.cmd[1]:.3f}\n")

    # ---------- measurements ----------
    def pose(self):
        """Latest /odom pose (x, y, yaw). Abort if /odom is older than 0.5 s."""
        if self.odom is None or time.time() - self.odom[3] > 0.5:
            raise Abort("no fresh /odom (bringup down?)")
        return self.odom[:3]

    def tag(self, timeout=10.0, samples=SAMPLES):
        """Average fresh detections in base_footprint, then move them into /odom with the current odom pose.
        Robot must stand still. Returns (report, odom_tag):
        report = (angle_deg, lateral_left_cm, D_cm) in the robot frame,
        odom_tag = (px, py, nx, ny) in odom, normal (unit) points from the tag toward the robot."""
        base, last, t_end = [], None, time.time() + timeout
        while len(base) < samples:
            if time.time() > t_end:
                raise Abort(f"tag not visible ({len(base)} samples in {timeout:.0f} s)")
            time.sleep(0.02)
            try:
                tb = self.buf.lookup_transform("base_footprint", self.frame, Time())
            except Exception:
                continue
            age = (self.n.get_clock().now() - Time.from_msg(tb.header.stamp)).nanoseconds / 1e9
            if tb.header.stamp == last or age > 1.0:
                continue
            last = tb.header.stamp
            q, t = tb.transform.rotation, tb.transform.translation
            base.append((t.x, t.y, 2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x)))
        x, y, nx, ny = [sum(c) / len(base) for c in zip(*base)]
        L = math.hypot(nx, ny)
        if L < 0.7:
            raise Abort("tag direction looks wrong")
        nx, ny = nx / L, ny / L
        th = math.atan2(-ny, -nx)                   # robot heading that faces the tag, robot frame
        report = (math.degrees(th), (x * math.sin(th) - y * math.cos(th)) * 100,
                  (x * math.cos(th) + y * math.sin(th)) * 100)
        ox, oy, oyaw = self.pose()
        c, s = math.cos(oyaw), math.sin(oyaw)
        odom_tag = (ox + c * x - s * y, oy + s * x + c * y, c * nx - s * ny, s * nx + c * ny)
        return report, odom_tag

    def try_tag(self, timeout=2.0):
        """For the log only: tag report, or None if not visible (close range)."""
        try:
            return self.tag(timeout=timeout, samples=3)[0]
        except Abort:
            return None

    # ---------- motion (v6) ----------
    def publish(self, v, w):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.cmd = (m.linear.x, m.angular.z)
        self.cmd_pub.publish(m)

    def stop(self, hold=0.15):                # v10: was 0.3
        t_end = time.time() + hold
        while time.time() < t_end:
            self.publish(0.0, 0.0)
            time.sleep(0.05)

    def rotate_to(self, yaw_goal, tries=3):
        """Turn in place to the odom heading yaw_goal. P control with a minimum speed; re-checks after stopping."""
        for _ in range(tries):
            t_end = time.time() + MOVE_TIMEOUT
            while True:
                err = wrap(yaw_goal - self.pose()[2])
                if abs(err) < YAW_TOL:
                    break
                if time.time() > t_end:
                    self.stop()
                    raise Abort(f"rotate timeout, error {math.degrees(err):.1f} deg")
                w = max(min(K_W * abs(err), W_MAX), W_MIN)
                self.publish(0.0, math.copysign(w, err))
                time.sleep(LOOP_DT)
            self.stop()
            if abs(wrap(yaw_goal - self.pose()[2])) < YAW_TOL:
                return
        err = math.degrees(wrap(yaw_goal - self.pose()[2]))
        out(f"   [warn] rotate ended {err:.1f} deg off")

    def drive(self, dist, yaw_hold=None, v_max=V_MAX):
        """Straight forward (dist > 0) or back (dist < 0) along the current heading, heading held.
        Distance is measured along the start heading; stops within DIST_TOL or when it passes the goal."""
        x0, y0, yaw0 = self.pose()
        hold = yaw0 if yaw_hold is None else yaw_hold
        ux, uy = math.cos(yaw0), math.sin(yaw0)
        t_end = time.time() + MOVE_TIMEOUT
        v_last = 0.0
        while True:
            x, y, yaw = self.pose()
            rem = dist - ((x - x0) * ux + (y - y0) * uy)    # signed distance still to go
            if abs(rem) < DIST_TOL or rem * dist < 0:
                break
            if time.time() > t_end:
                self.stop()
                raise Abort(f"drive timeout, {rem * 100:.1f} cm to go")
            v = math.copysign(max(min(K_V * abs(rem), v_max), V_MIN), rem)
            if abs(v) > abs(v_last) + ACCEL * LOOP_DT:                 # ramp up only
                v = math.copysign(abs(v_last) + ACCEL * LOOP_DT, v)
            v_last = v
            w = max(min(K_HOLD * wrap(hold - yaw), W_MAX), -W_MAX)
            self.publish(v, w)
            time.sleep(LOOP_DT)
        self.stop()
        x, y, _ = self.pose()
        return (x - x0) * ux + (y - y0) * uy

    # ---------- align / insert (v6) ----------
    def go_to_point(self, tx, ty):
        """v7: turn, then straight to (tx, ty) in odom: forward if it is ahead, backward if behind."""
        rx, ry, ryaw = self.pose()
        dx, dy = tx - rx, ty - ry
        L = math.hypot(dx, dy)
        if L < MIN_MOVE:
            return 0.0
        h = math.atan2(dy, dx)
        if abs(wrap(h - ryaw)) > math.pi / 2:      # behind: drive backward
            self.rotate_to(wrap(h + math.pi))
            return self.drive(-L)
        self.rotate_to(h)
        return self.drive(L)

    def measure_centered(self):
        """v7: put the tag in the image center (turn in place), then measure (SAMPLES)."""
        rep, _ = self.tag(samples=5)                # fresh detection, raises if not visible
        tb = self.buf.lookup_transform("base_footprint", self.frame, Time()).transform.translation
        bearing = math.atan2(tb.y, tb.x)
        if abs(bearing) > CENTER_TOL:
            if rep[2] < D_NO_TURN * 100:            # v9
                raise Abort(f"D {rep[2]:.1f} cm < {D_NO_TURN * 100:.0f} cm: fork may be in the slot, will not turn")
            self.rotate_to(wrap(self.pose()[2] + bearing))
        return self.tag()

    def log_tag(self, otag):
        px, py, nx, ny = otag
        out(f"{'':<12} tag in odom: x {px:.3f}  y {py:.3f}  normal {math.degrees(math.atan2(ny, nx)):6.1f} deg")

    def align(self, tag, label):
        """v7: up to ALIGN_ROUNDS: measure (centered); done if aligned; else forward slanted onto the
        tag normal, turn square, straight back (or forward) along the normal to the staging point.
        Returns the last odom_tag (used by insert)."""
        self.frame = f"tagCustom48h12:{tag}"
        for rnd in range(1, ALIGN_ROUNDS + 2):
            t0 = time.time()
            rep, otag = self.measure_centered()
            ok = abs(rep[1]) < ALIGN_LAT_CM and abs(rep[0]) < ALIGN_ANGLE
            if rnd > ALIGN_ROUNDS:                  # final check after the last round
                line(f"{label} align end", rep, t0, "  [aligned]" if ok else
                     f"  [NOT aligned after {ALIGN_ROUNDS} rounds, inserting anyway]")
                self.log_tag(otag)
                return otag
            line(f"{label} align {rnd}", rep, t0, "  [aligned]" if ok else "")
            self.log_tag(otag)
            if ok:
                return otag
            px, py, nx, ny = otag
            th_n = math.atan2(-ny, -nx)             # odom heading that faces the tag
            rx, ry, ryaw = self.pose()
            along = (rx - px) * nx + (ry - py) * ny
            lat = abs(-(rx - px) * ny + (ry - py) * nx)
            if along < D_NO_TURN:                   # v9
                raise Abort(f"along {along:.3f} m < {D_NO_TURN:.2f} m: fork may be in the slot, will not turn")
            need = lat / math.tan(self.slant)       # distance along the normal for the max slant
            backed = 0.0
            if along - need < D_MIN_LINE:           # no room ahead: short straight back-up first
                backed = self.drive(-(D_MIN_LINE - (along - need)))
                rx, ry, _ = self.pose()
                along = (rx - px) * nx + (ry - py) * ny
            t_along = max(min(self.d_stage, along - need), D_MIN_LINE)
            moved = self.go_to_point(px + t_along * nx, py + t_along * ny)
            self.rotate_to(th_n)                    # v9: stay here, no leg along the normal
            out(f"{'':<12} -> back-up {backed * 100:.1f} cm, onto normal at {t_along:.3f} m "
                f"(moved {moved * 100:.1f} cm)  {time.time() - t0:5.1f} s")

    def insert(self, otag, d, label):
        """Straight along the tag normal until the robot center is d from the tag face."""
        t0 = time.time()
        px, py, nx, ny = otag
        th_n = math.atan2(-ny, -nx)
        rx, ry, _ = self.pose()
        along = (rx - px) * nx + (ry - py) * ny
        self.rotate_to(th_n)
        self.drive(along - d, yaw_hold=th_n, v_max=V_SLOT)
        x, y, yaw = self.pose()
        d_now = (x - px) * nx + (y - py) * ny
        lat = (-(x - px) * ny + (y - py) * nx) * 100
        out(f"{label + ' insert':<12} odom: yaw err {math.degrees(wrap(yaw - th_n)):5.1f} deg  "
            f"lateral {lat:6.1f} cm  d {d_now:.3f} m  {time.time() - t0:5.1f} s")


STEPS = None     # steps.txt file, set in main()


def out(text):
    print(text, flush=True)
    if STEPS:
        STEPS.write(time.strftime("%H:%M:%S ") + text + "\n")
        STEPS.flush()


def line(name, report, t0, extra=""):
    if report is None:
        out(f"{name:<12} tag not visible  {time.time() - t0:5.1f} s{extra}")
        return
    a, lat, D = report
    out(f"{name:<12} angle {a:6.1f} deg  lateral {lat:6.1f} cm  D {D:5.1f} cm  {time.time() - t0:5.1f} s{extra}")


def fork_to(fork, name, label):
    """Move the fork; if move_to says stuck but the fork is within FORK_TOL_MM, warn and go on."""
    t0 = time.time()
    try:
        h = fork.move_to(name, speed_mm_s=FORK_SPEED)
        out(f"{label:<12} {name} {h:.1f} mm  {time.time() - t0:5.1f} s")
    except RuntimeError as e:
        if "stuck" not in str(e):
            raise
        h = fork.height_mm()
        if abs(h - HEIGHTS[name]) > FORK_TOL_MM:
            raise
        out(f"{label:<12} {name} {h:.1f} mm (target {HEIGHTS[name]:.1f}, stuck but within {FORK_TOL_MM:.0f} mm, "
            f"go on)  {time.time() - t0:5.1f} s")
    return h


def check_start(r, tag, label, t0):
    r.frame = f"tagCustom48h12:{tag}"
    rep, _ = r.tag(timeout=20, samples=10)
    line(label, rep, t0, f"  [tag {tag}]")
    # v10_1: no start limits, only a note (old limits: MAX_START_D, MAX_START_ANGLE)
    if rep[2] > MAX_START_D * 100 or abs(rep[0]) > MAX_START_ANGLE:
        out(f"{'':<12} note: past the old limits ({MAX_START_D * 100:.0f} cm, {MAX_START_ANGLE:.0f} deg), running anyway")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["pick", "place", "full"])
    ap.add_argument("tag", type=int, help="pick / full: green box tag; place: lower (red) box tag")
    ap.add_argument("tag2", type=int, nargs="?", help="full only: lower (red) box tag")
    ap.add_argument("--d", type=float, default=0.086, help="pick: final tag face -> robot center (m)")
    ap.add_argument("--d-place", type=float, default=0.091, help="place: final tag face -> robot center (m)")
    ap.add_argument("--d-stage", type=float, default=0.30, help="staging distance on the tag normal (m)")
    ap.add_argument("--slant", type=float, default=30.0, help="v7: max slant onto the normal (deg)")
    ap.add_argument("--back", type=float, default=0.15, help="place: back out distance (m)")
    a = ap.parse_args()
    if (a.mode == "full") != (a.tag2 is not None):
        ap.error("full needs two tags (green red); pick / place need one")
    do_pick = a.mode in ("pick", "full")
    do_place = a.mode in ("place", "full")
    place_tag = a.tag2 if a.mode == "full" else a.tag
    if subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode == 0:
        print("controller_node is running and would fight over /cmd_vel: run restart_cam_pipeline_v2.sh first")
        return 1
    global STEPS
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/stack_v10_1_{a.mode}_{time.strftime('%H%M%S')}")
    os.makedirs(out_dir, exist_ok=True)
    STEPS = open(f"{out_dir}/steps.txt", "a")
    STEPS.write(f"# {' '.join(os.sys.argv)}\n")
    fork = Forklift()                               # fails here if the servo is not reachable
    rclpy.init()
    r = Runner(out_dir)
    r.d_stage = a.d_stage
    r.slant = math.radians(a.slant)
    try:
        # ---- 0. wait for /odom and the first tag, check the start ----
        t0 = time.time()
        while r.odom is None:
            if time.time() - t0 > 20:
                raise Abort("no /odom after 20 s")
            time.sleep(0.1)
        if do_pick:
            check_start(r, a.tag, "0 start", t0)
        else:                                       # at carry the box blocks the camera
            input("Enter = lift fork to stack, then measure (Ctrl+C = stop) ")
            fork_to(fork, "stack", "0 fork")
            check_start(r, place_tag, "0 start", t0)
        plan = []
        if do_pick:
            plan.append(f"pick tag {a.tag}: insert height, align, d {a.d:.3f}, carry")
        if do_place:
            plan.append(f"place on tag {place_tag}: stack, align, d {a.d_place:.3f}, release, back {a.back:.2f}")
        out(" -> ".join(plan) + f" (staging {a.d_stage:.2f}). Logs: {out_dir}")
        input("Enter = run all steps (Ctrl+C = stop) ")

        # ---- P. pick ----
        if do_pick:
            fork_to(fork, "insert", "P1 fork")
            otag = r.align(a.tag, "P2")
            r.insert(otag, a.d, "P3")
            fork_to(fork, "carry", "P4 fork")

        # ---- Q. place ----
        if do_place:
            if do_pick:                             # full: lift above the camera first
                fork_to(fork, "stack", "Q0 fork")
            otag = r.align(place_tag, "Q2")
            r.insert(otag, a.d_place, "Q3")
            fork_to(fork, "release", "Q4 fork")
            t0 = time.time()
            moved = r.drive(-a.back, v_max=V_SLOT)
            out(f"{'Q5 back out':<12} {-moved * 100:.1f} cm  {time.time() - t0:5.1f} s")
        out(f"done. Logs: {out_dir}")
        return 0
    except (Abort, RuntimeError, KeyboardInterrupt, EOFError) as e:
        print()
        out(f"[stop] {'Ctrl+C' if isinstance(e, KeyboardInterrupt) else e}")
        r.stop(0.5)
        return 1
    except Exception:
        r.stop(0.5)
        raise
    finally:
        fork.close()                                # torque stays on: a box on the fork will not drop
        r.ex.shutdown(timeout_sec=1.0)
        r.spin_thread.join(timeout=2.0)
        r.run_csv.close()
        r.n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
