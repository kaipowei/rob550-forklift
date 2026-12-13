#!/usr/bin/env python3
"""
insert_test_v8.py - go_to_tag (40 cm) -> measure once -> insert, all in one process (fast).
v8: step 1 skips A* too when the straight line to the 40 cm goal has no occupied /map cell
    within 12 cm (A* refuses unknown cells, which fill the map right after a restart).
v7: the 4 cm off-course check during the insert measures the distance from the straight line
    start -> insert goal (the line RTR drives), not from the tag normal.
v6: no re-alignment loop; the 2a lateral fix is off by default (--lateral-fix turns it on).
    Each fix needed a big in-place turn and made the angle worse (5-10 deg is fine to insert).
v5: waits up to 20 s for controller/navigation; every step line is also saved to steps.txt.
v4: step 2b skips navigation/A*: one waypoint is published straight to /waypoints
    (depth 1, transient_local, like controller_node). --comp default 0. Clean exit (no core dump).
Pipeline must be running (restart_pipeline_v1.sh). Waits for TF / tag / navigation itself.

    python3 insert_test_v8.py 3 0.086            # tag 3, final distance tag face -> robot center
    python3 insert_test_v8.py 3 0.086 --comp 0.03

RTR stops ~2 cm short, so the insert goal is sent at d - comp.
Enter once to start. Ctrl+C or any error: controller is stopped and a zero /cmd_vel is sent.
Then restart the WHOLE pipeline: restarting only the controller replays the last path.
Prints one line per step: tag angle, lateral (+ = robot left of the tag normal), D, time.
Logs: ~/pipeline_logs/latest/insert_v8_<time>/run.csv (10 Hz), insert_lateral.csv (5 Hz).
"""
import argparse
import math
import os
import subprocess
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Pose2D, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from mbot_interfaces.msg import Pose2DArray
from tf2_ros import Buffer, TransformListener

GO_DIST = 0.40          # step 1 stop distance from the tag face (m)
SAMPLES = 10            # tag detections averaged per measurement
MAX_STEP1 = 1.5         # refuse a first drive longer than this (m)
CLEAR_M = 0.12          # v8: step 1 goes direct if no occupied cell this close to the line (m)


class Abort(Exception):
    pass


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Runner:
    def __init__(self, tag, out_dir):
        self.frame = f"tagCustom48h12:{tag}"
        self.n = rclpy.create_node("insert_test_v8")
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self.n)
        self.goal_pub = self.n.create_publisher(PoseStamped, "/goal_pose", 10)
        self.cmd_pub = self.n.create_publisher(Twist, "/cmd_vel", 10)
        self.wp_count = 0
        self.cmd = (0.0, 0.0)
        self.last_move = 0.0                       # wall time of the last non-zero /cmd_vel
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.n.create_subscription(Pose2DArray, "/waypoints", self._on_wp, latched)
        self.wp_pub = self.n.create_publisher(Pose2DArray, "/waypoints", latched)
        self.n.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        self.map = None
        self.n.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        os.makedirs(out_dir, exist_ok=True)
        self.run_csv = open(f"{out_dir}/run.csv", "w", buffering=1)
        self.run_csv.write("t,map_x,map_y,map_yaw_deg,cmd_vx,cmd_wz\n")
        self.lat_csv = open(f"{out_dir}/insert_lateral.csv", "w", buffering=1)
        self.lat_csv.write("t,map_x,map_y,map_yaw_deg,lateral_left_cm,dist_to_goal_cm\n")
        self.lat_goal = None
        self.t0 = time.time()
        self.tick_n = 0
        self.n.create_timer(0.1, self._tick)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.n)
        self.spin_thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.spin_thread.start()                                     # TF stays fresh while we wait

    # ---------- callbacks ----------
    def _on_wp(self, _msg):
        self.wp_count += 1

    def _on_map(self, msg):
        self.map = msg

    def line_clear(self, x0, y0, x1, y1):
        """v8: True if no occupied cell (>= 50) within CLEAR_M of the segment. Unknown is OK."""
        m = self.map
        if m is None:
            return False
        res, w, h = m.info.resolution, m.info.width, m.info.height
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        L = math.hypot(x1 - x0, y1 - y0)
        r = int(CLEAR_M / res) + 1
        for i in range(int(L / res) + 1):
            t = i * res / L if L > 0 else 0.0
            cx = int((x0 + t * (x1 - x0) - ox) / res)
            cy = int((y0 + t * (y1 - y0) - oy) / res)
            for gy in range(max(0, cy - r), min(h, cy + r + 1)):
                for gx in range(max(0, cx - r), min(w, cx + r + 1)):
                    if m.data[gy * w + gx] >= 50 and math.hypot(gx - cx, gy - cy) * res <= CLEAR_M:
                        return False
        return True

    def _on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        if abs(msg.linear.x) > 1e-4 or abs(msg.angular.z) > 1e-4:
            self.last_move = time.time()

    def _tick(self):
        p = self.pose(wait=0)
        if p is None:
            return
        x, y, yaw = p
        t = time.time() - self.t0
        self.run_csv.write(f"{t:.2f},{x:.3f},{y:.3f},{math.degrees(yaw):.1f},{self.cmd[0]:.3f},{self.cmd[1]:.3f}\n")
        self.tick_n += 1
        if self.lat_goal and self.tick_n % 2 == 0:
            gx, gy, gyaw = self.lat_goal
            dx, dy = x - gx, y - gy
            lat = -dx * math.sin(gyaw) + dy * math.cos(gyaw)
            along = -(dx * math.cos(gyaw) + dy * math.sin(gyaw))
            self.lat_csv.write(f"{t:.2f},{x:.3f},{y:.3f},{math.degrees(yaw):.1f},{lat * 100:.1f},{along * 100:.1f}\n")

    # ---------- measurements ----------
    def pose(self, wait=2.0):
        t_end = time.time() + wait
        while True:
            try:
                tf = self.buf.lookup_transform("map", "base_footprint", Time())
                t = tf.transform.translation
                return t.x, t.y, yaw_of(tf.transform.rotation)
            except Exception:
                if time.time() >= t_end:
                    return None
                time.sleep(0.05)

    def tag(self, timeout=10.0, samples=SAMPLES):
        """Average SAMPLES fresh detections. Returns (report, map_tag):
        report = (angle_deg, lateral_left_cm, D_cm) in the robot frame,
        map_tag = (px, py, nx, ny) in map, normal unit length."""
        base, mp, last, t_end = [], [], None, time.time() + timeout
        while len(base) < samples:
            if time.time() > t_end:
                raise Abort(f"tag not visible ({len(base)} samples in {timeout:.0f} s)")
            time.sleep(0.02)
            try:
                tb = self.buf.lookup_transform("base_footprint", self.frame, Time())
                tm = self.buf.lookup_transform("map", self.frame, Time())
            except Exception:
                continue
            age = (self.n.get_clock().now() - Time.from_msg(tb.header.stamp)).nanoseconds / 1e9
            if tb.header.stamp == last or age > 1.0:
                continue
            last = tb.header.stamp
            for tf, lst in ((tb, base), (tm, mp)):
                q, t = tf.transform.rotation, tf.transform.translation
                lst.append((t.x, t.y, 2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x)))
        x, y, nx, ny = [sum(c) / len(base) for c in zip(*base)]
        th = math.atan2(-ny, -nx)
        report = (math.degrees(th), (x * math.sin(th) - y * math.cos(th)) * 100,
                  (x * math.cos(th) + y * math.sin(th)) * 100)
        px, py, nx, ny = [sum(c) / len(mp) for c in zip(*mp)]
        L = math.hypot(nx, ny)
        if L < 0.7:
            raise Abort("tag direction looks wrong")
        return report, (px, py, nx / L, ny / L)

    # ---------- driving ----------
    def send(self, gx, gy, gyaw):
        t_end = time.time() + 3
        while self.goal_pub.get_subscription_count() == 0:
            if time.time() > t_end:
                raise Abort("nobody listens on /goal_pose (navigation_node down?)")
            time.sleep(0.05)
        c0 = self.wp_count
        m = PoseStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = gx, gy
        m.pose.orientation.z, m.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        t_send = time.time()
        self.goal_pub.publish(m)
        t_end = time.time() + 3
        while self.wp_count == c0:
            if time.time() > t_end:
                raise Abort("no path on /waypoints within 3 s (goal lost or A* failed, see 3_navigation.log)")
            time.sleep(0.02)
        return c0, t_send

    def send_waypoint(self, gx, gy, gyaw):
        """Skip navigation/A*: publish one waypoint straight to the controller."""
        t_end = time.time() + 3
        while self.wp_pub.get_subscription_count() < 2:          # controller_node + ourselves
            if time.time() > t_end:
                raise Abort("controller_node does not subscribe to /waypoints")
            time.sleep(0.05)
        msg = Pose2DArray()
        p = Pose2D()
        p.x, p.y, p.theta = gx, gy, gyaw
        msg.poses = [p]
        c0, t_send = self.wp_count, time.time()
        self.wp_pub.publish(msg)
        return c0, t_send

    def wait_done(self, goal, c0, t_send, max_dist_cm, max_lat_cm=None, timeout=40, must_move=False,
                  line_start=None):
        """line_start (x, y): measure lateral from the line line_start -> goal (v7), else from the goal heading."""
        gx, gy, gyaw = goal
        ref = math.atan2(gy - line_start[1], gx - line_start[0]) if line_start else gyaw
        t_end = time.time() + timeout
        while True:
            time.sleep(0.05)
            p = self.pose(wait=0.5)
            if p is None:
                raise Abort("lost map->base_footprint")
            dx, dy = gx - p[0], gy - p[1]
            d = math.hypot(dx, dy) * 100
            lat = (-dx * math.sin(ref) + dy * math.cos(ref)) * 100
            if d > max_dist_cm or (max_lat_cm is not None and abs(lat) > max_lat_cm):
                raise Abort(f"off course (distance to goal {d:.1f} cm, lateral {lat:.1f} cm)")
            moved = self.last_move > t_send
            if moved and time.time() - self.last_move > 0.8:
                break                                   # was moving, now zero /cmd_vel for 0.8 s
            if not moved and time.time() - t_send > 3:
                if must_move:
                    raise Abort("controller did not move within 3 s after the waypoint")
                break                                   # RTR found nothing to do (goal within 2 cm)
            if time.time() > t_end:
                raise Abort(f"timeout {timeout} s")
        paths = self.wp_count - c0
        return paths

    def stop_robot(self):
        subprocess.run(["pkill", "-INT", "-f", "lib/mbot_nav/controller_node"])
        t_end = time.time() + 0.5
        while time.time() < t_end:
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)


STEPS = None     # steps.txt file, set in main()


def out(text):
    print(text, flush=True)
    if STEPS:
        STEPS.write(time.strftime("%H:%M:%S ") + text + "\n")
        STEPS.flush()


def line(name, report, t0, extra=""):
    a, lat, D = report
    out(f"{name:<14} angle {a:6.1f} deg  lateral {lat:6.1f} cm  D {D:5.1f} cm  {time.time() - t0:5.1f} s{extra}")


def goal_on_normal(map_tag, dist):
    px, py, nx, ny = map_tag
    return px + dist * nx, py + dist * ny, math.atan2(-ny, -nx)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tag", type=int)
    ap.add_argument("d", type=float, nargs="?", default=0.086, help="final tag face -> robot center (m)")
    ap.add_argument("--comp", type=float, default=0.0, help="RTR short-stop compensation (m)")
    ap.add_argument("--lateral-fix", action="store_true", help="do the 2a lateral fix before inserting (off)")
    a = ap.parse_args()
    global STEPS
    t_wait = time.time()
    while subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode != 0:
        if time.time() - t_wait > 20:
            print("controller_node not running after 20 s: run restart_pipeline_v1.sh first")
            return 1
        time.sleep(0.5)
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/insert_v8_{time.strftime('%H%M%S')}")
    os.makedirs(out_dir, exist_ok=True)
    STEPS = open(f"{out_dir}/steps.txt", "a")
    STEPS.write(f"# {' '.join(os.sys.argv)}\n")
    rclpy.init()
    r = Runner(a.tag, out_dir)
    try:
        # ---- 0. wait for the pipeline, measure ----
        t0 = time.time()
        while r.pose(wait=0) is None or r.goal_pub.get_subscription_count() == 0:
            if time.time() - t0 > 30:
                raise Abort("no map->base_footprint or no navigation after 30 s")
            time.sleep(0.1)
        rep, mtag = r.tag(timeout=20)
        line("0 start", rep, t0)
        out(f"tag {a.tag}, final d {a.d:.3f} m (sent at {a.d - a.comp:.3f} m), lateral fix "
            f"{'on' if a.lateral_fix else 'off'}. Logs: {out_dir}")
        input("Enter = run all steps (Ctrl+C = stop) ")

        # ---- 1. go to 40 cm in front of the tag ----
        t0 = time.time()
        rep, mtag = r.tag()                              # fresh, in case the robot was touched
        px, py, nx, ny = mtag
        rx, ry, _ = r.pose()
        if (rx - px) * nx + (ry - py) * ny <= 0:
            raise Abort("robot is behind the tag plane, face the box to the camera")
        g = goal_on_normal(mtag, GO_DIST)
        dist0 = math.hypot(g[0] - rx, g[1] - ry)
        if dist0 > MAX_STEP1:
            raise Abort(f"first goal {dist0:.2f} m away, too far")
        direct = r.line_clear(rx, ry, g[0], g[1])          # v8: skip A* if the straight line is clear
        if direct:
            c0, ts = r.send_waypoint(*g)
        else:
            c0, ts = r.send(*g)
        paths = r.wait_done(g, c0, ts, dist0 * 100 + 15)
        rep, mtag = r.tag()
        line("1 go_to_tag", rep, t0, ("  [direct]" if direct else "  [A*]")
             + ("" if paths == 1 else f"  [paths {paths}]"))

        # ---- 2a. optional lateral fix (v6: off by default) ----
        gi = goal_on_normal(mtag, a.d - a.comp)           # insert goal from the measurement after step 1
        if a.lateral_fix:
            t0 = time.time()
            rx, ry, _ = r.pose()
            along = (gi[0] - rx) * math.cos(gi[2]) + (gi[1] - ry) * math.sin(gi[2])
            g1 = (gi[0] - along * math.cos(gi[2]), gi[1] - along * math.sin(gi[2]), gi[2])
            c0, ts = r.send(*g1)
            paths = r.wait_done(g1, c0, ts, 15)
            rep, _ = r.tag()
            line("2a lateral fix", rep, t0, "" if paths == 1 else f"  [paths {paths}]")

        # ---- 2b. insert ----
        t0 = time.time()
        r.lat_goal = gi
        sx, sy, _ = r.pose()                              # v7: off-course check from this start point
        c0, ts = r.send_waypoint(*gi)                     # v4: no /goal_pose, no A*
        paths = r.wait_done(gi, c0, ts, 50, max_lat_cm=4, must_move=True, line_start=(sx, sy))
        time.sleep(0.3)
        x, y, yaw = r.pose()
        dx, dy = gi[0] - x, gi[1] - y
        short = dx * math.cos(gi[2]) + dy * math.sin(gi[2])
        left = -(-dx * math.sin(gi[2]) + dy * math.cos(gi[2])) * 100
        yerr = math.degrees(math.atan2(math.sin(yaw - gi[2]), math.cos(yaw - gi[2])))
        out(f"{'2b insert':<14} map: yaw err {yerr:5.1f} deg  lateral {left:6.1f} cm  "
              f"d {a.d - a.comp + short:.3f} m  {time.time() - t0:5.1f} s"
              + ("" if paths == 1 else f"  [waypoint msgs {paths}]"))
        out(f"done. Logs: {out_dir}")
        return 0
    except (Abort, KeyboardInterrupt, EOFError) as e:
        print()
        out(f"[stop] {e if isinstance(e, Abort) else 'Ctrl+C'}: stopping controller")
        r.stop_robot()
        print("controller stopped. Restart the WHOLE pipeline before the next run (rerun8).")
        return 1
    except Exception:
        r.stop_robot()
        raise
    finally:
        r.ex.shutdown(timeout_sec=1.0)          # v4: stop the spin thread before rclpy shutdown
        r.spin_thread.join(timeout=2.0)
        r.run_csv.close()
        r.lat_csv.close()
        r.n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
