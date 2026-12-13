#!/usr/bin/env python3
"""
stack_test_v5.py - camera + odometry only (no lidar, no SLAM, no map): pick a box, or place it on another.

v5: two waypoints per drive: a pre-point on the tag normal at --d-pre (0.22: fork tips ~2 cm before
    the box), then the goal. RTR turns square at the pre-point, so the fork goes in straight and
    does not twist in the slot (v4 went in ~10.7 deg off and turned 10 deg inside the slot).
    If the robot starts closer than d-pre + 2 cm: one waypoint only, and stop if |lateral| > 1 cm.
v4: full mode (pick TAG, then place TAG2 in one run, no Enter in between); place uses --d-place
    (default 0.096: the fork plate pushes the green box to about 0.085, last place went ~1 cm too far);
    a "stuck" fork move within FORK_TOL_MM of the target is accepted with a warning (carry with a box).
v3: place lifts the fork to stack BEFORE measuring (at carry the green box blocks the camera).
v2: uses forklift_v5 (servo read / write retried; apriltag running made them fail).

The robot is already placed close in front of the box, facing it (small angle / lateral error).
The tag is measured ONCE while standing still, turned into an /odom goal, and the RTR
controller_node (odometry mode) drives there. No visual feedback while driving.

    ~/forklift/restart_cam_pipeline_v1.sh          # bringup + apriltag + controller (odom mode)
    python3 stack_test_v5.py pick 3                # fork to insert -> insert -> lift to carry
    python3 stack_test_v5.py place 4               # (box on fork) fork to stack -> drive -> release -> back out
    python3 stack_test_v5.py full 3 4              # pick 3, fork to stack, measure 4, place on it, back out

    --d        pick: final distance tag face -> robot center (m), default 0.086
    --d-place  place: same for the lower box, default 0.096 (v4, from the ~1 cm overshoot at 0.086)
    --comp  RTR stops ~2 cm short, the goal is sent at d - comp (default 0.02)
    --back  place only: back out this far after release (m), default 0.15

pick does not stop the controller, so place can follow right away (no restart needed).
place stops the controller before backing out (it sends zero /cmd_vel every 50 ms).
Ctrl+C or any error: controller is stopped and a zero /cmd_vel is sent.
Then restart the pipeline: restarting only the controller replays the last /waypoints.
Logs: ~/pipeline_logs/latest/stack_v5_<mode>_<time>/steps.txt, run.csv (10 Hz).
"""
import argparse
import math
import os
import subprocess
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
from mbot_interfaces.msg import Pose2DArray
from tf2_ros import Buffer, TransformListener

from forklift_v5 import Forklift, HEIGHTS

SAMPLES = 10            # tag detections averaged per measurement
MAX_START_D = 0.60      # refuse if the tag is farther than this (m)
MAX_START_ANGLE = 15.0  # refuse if the robot heading is off the tag normal by more (deg)
MAX_LATERAL_CM = 3.0    # abort the drive if the robot leaves the start->goal line by more
BACK_SPEED = 0.05       # place: back-out speed (m/s)
FORK_SPEED = 30.0       # mm/s
PRE_MARGIN = 0.02       # v5: need at least this much room before the pre-point (m)
MAX_LAT_NO_PRE_CM = 1.0 # v5: without a pre-point, refuse to drive with more lateral than this
FORK_TOL_MM = 3.0       # v4: a "stuck" fork move this close to the target counts as arrived


class Abort(Exception):
    pass


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Runner:
    def __init__(self, tag, out_dir):
        self.frame = f"tagCustom48h12:{tag}"
        self.n = rclpy.create_node("stack_test_v5")
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self.n)
        self.cmd_pub = self.n.create_publisher(Twist, "/cmd_vel", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.wp_pub = self.n.create_publisher(Pose2DArray, "/waypoints", latched)
        self.odom = None                            # (x, y, yaw, wall time)
        self.n.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self.cmd = (0.0, 0.0)
        self.last_move = 0.0                        # wall time of the last non-zero /cmd_vel
        self.n.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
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

    def _on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        if abs(msg.linear.x) > 1e-4 or abs(msg.angular.z) > 1e-4:
            self.last_move = time.time()

    def _tick(self):
        if self.odom is None:
            return
        x, y, yaw, _ = self.odom
        self.run_csv.write(f"{time.time() - self.t0:.2f},{x:.4f},{y:.4f},{math.degrees(yaw):.2f},"
                           f"{self.cmd[0]:.3f},{self.cmd[1]:.3f}\n")

    # ---------- measurements ----------
    def pose(self):
        """Latest /odom pose (x, y, yaw). Abort if /odom is older than 1 s."""
        if self.odom is None or time.time() - self.odom[3] > 1.0:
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

    # ---------- driving ----------
    def send_waypoint(self, gx, gy, gyaw):
        return self.send_waypoints([(gx, gy, gyaw)])

    def send_waypoints(self, goals):
        """v5: one Pose2DArray with these (x, y, theta) points straight to controller_node (no A*)."""
        t_end = time.time() + 3
        while self.wp_pub.get_subscription_count() < 1:
            if time.time() > t_end:
                raise Abort("controller_node does not subscribe to /waypoints")
            time.sleep(0.05)
        msg = Pose2DArray()
        for gx, gy, gyaw in goals:
            p = Pose2D()
            p.x, p.y, p.theta = gx, gy, gyaw
            msg.poses.append(p)
        t_send = time.time()
        self.wp_pub.publish(msg)
        return t_send

    def wait_done(self, goal, start, t_send, timeout=30):
        """Wait until RTR was moving and then sent zero /cmd_vel for 0.8 s.
        Abort if the robot leaves the start->goal line by MAX_LATERAL_CM or gets farther from the goal."""
        gx, gy, _ = goal
        ref = math.atan2(gy - start[1], gx - start[0])
        d0 = math.hypot(gx - start[0], gy - start[1]) * 100
        t_end = time.time() + timeout
        while True:
            time.sleep(0.05)
            x, y, _ = self.pose()
            dx, dy = gx - x, gy - y
            d = math.hypot(dx, dy) * 100
            lat = (-dx * math.sin(ref) + dy * math.cos(ref)) * 100
            if d > d0 + 5 or abs(lat) > MAX_LATERAL_CM:
                raise Abort(f"off course (distance to goal {d:.1f} cm, lateral {lat:.1f} cm)")
            moved = self.last_move > t_send
            if moved and time.time() - self.last_move > 0.8:
                return
            if not moved and time.time() - t_send > 3:
                raise Abort("controller did not move within 3 s after the waypoint")
            if time.time() > t_end:
                raise Abort(f"timeout {timeout} s")

    def stop_controller(self):
        subprocess.run(["pkill", "-INT", "-f", "lib/mbot_nav/controller_node"])
        t_end = time.time() + 0.5
        while time.time() < t_end:
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)

    def back_out(self, dist, timeout=8.0):
        """Controller must be stopped first. Straight back with /cmd_vel until odom moved dist."""
        x0, y0, _ = self.pose()
        back = Twist()
        back.linear.x = -BACK_SPEED
        t_end = time.time() + timeout
        try:
            while math.hypot(self.pose()[0] - x0, self.pose()[1] - y0) < dist:
                if time.time() > t_end:
                    raise Abort(f"back out timeout {timeout} s")
                self.cmd_pub.publish(back)
                time.sleep(0.05)
        finally:
            for _ in range(10):
                self.cmd_pub.publish(Twist())
                time.sleep(0.05)
        x, y, _ = self.pose()
        return math.hypot(x - x0, y - y0)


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


def goal_on_normal(odom_tag, dist):
    px, py, nx, ny = odom_tag
    return px + dist * nx, py + dist * ny, math.atan2(-ny, -nx)


def fork_to(fork, name, label):
    """v4: move the fork; if move_to says stuck but the fork is within FORK_TOL_MM, warn and go on."""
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
    rep, _ = r.tag(timeout=20)
    line(label, rep, t0, f"  [tag {tag}]")
    if rep[2] > MAX_START_D * 100 or abs(rep[0]) > MAX_START_ANGLE:
        raise Abort(f"tag {tag} too far or too turned (limits {MAX_START_D * 100:.0f} cm, {MAX_START_ANGLE:.0f} deg)")


def drive_to_tag(r, d_sent, label, d_pre):
    """Measure the current tag once, then RTR: pre-point on the normal at d_pre (v5), goal at d_sent.
    Wait, log the result."""
    t0 = time.time()
    rep, otag = r.tag()                             # fresh: the fork move may have shaken the robot
    g = goal_on_normal(otag, d_sent)
    start = r.pose()
    px, py, nx, ny = otag
    along = (start[0] - px) * nx + (start[1] - py) * ny    # robot distance from the tag face on the normal
    if along >= d_pre + PRE_MARGIN:
        pre = goal_on_normal(otag, d_pre)
        line(f"{label} measure", rep, t0, f"  [pre-point {d_pre:.2f}]")
        t_send = r.send_waypoints([pre, g])
    else:
        line(f"{label} measure", rep, t0, f"  [no pre-point: {along:.3f} m < {d_pre + PRE_MARGIN:.2f}]")
        if abs(rep[1]) > MAX_LAT_NO_PRE_CM:
            raise Abort(f"too close for a pre-point and lateral {rep[1]:.1f} cm > {MAX_LAT_NO_PRE_CM:.0f} cm")
        t_send = r.send_waypoint(*g)
    r.wait_done(g, start, t_send)
    time.sleep(0.3)
    x, y, yaw = r.pose()
    dx, dy = g[0] - x, g[1] - y
    short = dx * math.cos(g[2]) + dy * math.sin(g[2])
    left = -(-dx * math.sin(g[2]) + dy * math.cos(g[2])) * 100
    yerr = math.degrees(wrap(yaw - g[2]))
    out(f"{label + ' drive':<12} odom: yaw err {yerr:5.1f} deg  lateral {left:6.1f} cm  "
        f"d {d_sent + short:.3f} m  {time.time() - t0:5.1f} s")
    line(f"{label} tag after", r.try_tag(), t0)  # usually not visible this close: logged to learn the limit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["pick", "place", "full"])
    ap.add_argument("tag", type=int, help="pick / full: green box tag; place: lower (red) box tag")
    ap.add_argument("tag2", type=int, nargs="?", help="full only: lower (red) box tag")
    ap.add_argument("--d", type=float, default=0.086, help="pick: final tag face -> robot center (m)")
    ap.add_argument("--d-place", type=float, default=0.096, help="place: final tag face -> robot center (m)")
    ap.add_argument("--d-pre", type=float, default=0.22, help="pre-point on the tag normal (m), v5")
    ap.add_argument("--comp", type=float, default=0.02, help="RTR short-stop compensation (m)")
    ap.add_argument("--back", type=float, default=0.15, help="place: back out distance (m)")
    a = ap.parse_args()
    if (a.mode == "full") != (a.tag2 is not None):
        ap.error("full needs two tags (green red); pick / place need one")
    do_pick = a.mode in ("pick", "full")
    do_place = a.mode in ("place", "full")
    place_tag = a.tag2 if a.mode == "full" else a.tag
    global STEPS
    t_wait = time.time()
    while subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode != 0:
        if time.time() - t_wait > 20:
            print("controller_node not running after 20 s: run restart_cam_pipeline_v1.sh first")
            return 1
        time.sleep(0.5)
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/stack_v5_{a.mode}_{time.strftime('%H%M%S')}")
    os.makedirs(out_dir, exist_ok=True)
    STEPS = open(f"{out_dir}/steps.txt", "a")
    STEPS.write(f"# {' '.join(os.sys.argv)}\n")
    fork = Forklift()                               # fails here if the servo is not reachable
    rclpy.init()
    r = Runner(a.tag, out_dir)
    try:
        # ---- 0. wait for /odom and the first tag, check the start ----
        t0 = time.time()
        while r.odom is None:
            if time.time() - t0 > 20:
                raise Abort("no /odom after 20 s")
            time.sleep(0.1)
        if do_pick:
            check_start(r, a.tag, "0 start", t0)
        else:                                       # v3: at carry the box blocks the camera
            input("Enter = lift fork to stack, then measure (Ctrl+C = stop) ")
            fork_to(fork, "stack", "0 fork")
            check_start(r, place_tag, "0 start", t0)
        plan = []
        if do_pick:
            plan.append(f"pre-point {a.d_pre:.2f}")
            plan.append(f"pick tag {a.tag}: insert, d {a.d:.3f} (sent {a.d - a.comp:.3f}), carry")
        if do_place:
            plan.append(f"place on tag {place_tag}: stack, d {a.d_place:.3f} (sent {a.d_place - a.comp:.3f}), "
                        f"release, back {a.back:.2f}")
        out(" -> ".join(plan) + f". Logs: {out_dir}")
        input("Enter = run all steps (Ctrl+C = stop) ")

        # ---- P. pick ----
        if do_pick:
            fork_to(fork, "insert", "P1 fork")
            drive_to_tag(r, a.d - a.comp, "P2", a.d_pre)
            fork_to(fork, "carry", "P3 fork")

        # ---- Q. place (pick does not stop the controller, so a new waypoint just replaces the old plan) ----
        if do_place:
            t0 = time.time()
            if do_pick:                             # full: lift above the camera, then find the lower box
                fork_to(fork, "stack", "Q0 fork")
                check_start(r, place_tag, "Q0 start", t0)
            drive_to_tag(r, a.d_place - a.comp, "Q2", a.d_pre)
            fork_to(fork, "release", "Q3 fork")
            t0 = time.time()
            r.stop_controller()
            moved = r.back_out(a.back)
            out(f"{'Q4 back out':<12} {moved * 100:.1f} cm  {time.time() - t0:5.1f} s")
            out("controller stopped: restart the pipeline before the next run.")
        out(f"done. Logs: {out_dir}")
        return 0
    except (Abort, RuntimeError, KeyboardInterrupt, EOFError) as e:
        print()
        out(f"[stop] {'Ctrl+C' if isinstance(e, KeyboardInterrupt) else e}: stopping controller")
        r.stop_controller()
        print("controller stopped. Restart the pipeline before the next run (restart_cam_pipeline_v1.sh).")
        return 1
    except Exception:
        r.stop_controller()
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
