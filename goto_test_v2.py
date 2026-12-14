#!/usr/bin/env python3
"""
goto_test_v2.py - drive to a map pose: A* path from navigation_node, our own driving (no controller_node).
v2 (2026-12-14): wait up to 10 s for TF map -> base_footprint (wait_map) instead of a fixed 1 s;
    event3_run_v4 imports wait_map from here.

Question this answers: is "MCL + A* + our turn / straight driving" good enough for normal driving,
not only for docking? Every waypoint logs where MCL says we arrived and how long it took.

Needs start_nav_pipeline_v1.sh running (bringup, map servers, localization_node, navigation_node).

    python3 goto_test_v2.py init X Y YAW_DEG        # set the MCL start pose (map frame), robot standing still
    python3 goto_test_v2.py where                   # print the MCL pose and the odom pose
    python3 goto_test_v2.py go X Y YAW_DEG --plan-only   # ask A* only, print the waypoints, do NOT move
    python3 goto_test_v2.py go X Y YAW_DEG          # plan, then drive (Enter to start, Ctrl+C to stop)

Driving, per waypoint: read the MCL pose -> turn in place toward the waypoint -> read the MCL pose again
-> drive straight that distance with the heading held (odom). The next segment starts from the new
MCL pose, so odometry drift does not add up between waypoints. At the end: turn to YAW_DEG.
Motion code is stack_test_v10_1.Runner (rotate_to: 1 deg, drive: 3 mm, heading hold).
The path is planned once (no replanning while driving).

--v       straight speed (m/s), default 0.12 (stack_test_v10 align speed)
--settle  wait after each stop before reading the MCL pose (s), default 0.5 (MCL updates per scan, ~10 Hz)

Logs: ~/pipeline_logs/latest/goto_v2_<time>/steps.txt, waypoints.csv, run.csv (odom, 10 Hz).
MCL errors here are MCL's own estimate, not the truth: check the end pose with a tape measure.
"""
import argparse
import math
import os
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from mbot_interfaces.msg import Pose2DArray

import stack_test_v10_1 as st
from stack_test_v10_1 import Abort, out, wrap, yaw_of

st.MOVE_TIMEOUT = 40.0          # one A* segment can be 1-2 m (stack_test used 10 s for short moves)
MIN_SEG = 0.02                  # skip a waypoint closer than this (m)
PLAN_TIMEOUT = 5.0              # s to wait for /waypoints after /goal_pose



def wait_map(r, timeout=10.0):
    """Wait until TF map -> base_footprint exists (MCL found on the network), at most timeout s.
    A fixed 1 s wait was sometimes too short on the robot (2026-12-14: "map does not exist")."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if r.buf.can_transform("map", "base_footprint", Time()):
            return True
        time.sleep(0.2)
    return False


class Nav(st.Runner):
    def __init__(self, out_dir):
        super().__init__(out_dir)
        self.goal_pub = self.n.create_publisher(PoseStamped, "/goal_pose", 10)
        self.init_pub = self.n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.path, self.path_t = None, 0.0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.n.create_subscription(Pose2DArray, "/waypoints", self._on_path, qos)

    def _on_path(self, msg):
        self.path = [(p.x, p.y, p.theta) for p in msg.poses]
        self.path_t = time.time()

    def map_pose(self, max_age=1.0):
        """MCL pose: TF map -> base_footprint. Abort if missing or older than max_age."""
        try:
            tf = self.buf.lookup_transform("map", "base_footprint", Time())
        except Exception as e:
            raise Abort(f"no TF map -> base_footprint (MCL running? start pose set?): {e}")
        age = (self.n.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        if age > max_age:
            raise Abort(f"MCL pose is {age:.1f} s old")
        t = tf.transform.translation
        return t.x, t.y, yaw_of(tf.transform.rotation)

    def odom_yaw_for(self, map_yaw):
        """Odom heading that equals map_yaw now (map and odom differ by the MCL correction)."""
        _, _, myaw = self.map_pose()
        return wrap(map_yaw - myaw + self.pose()[2])

    def set_initial(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for _ in range(3):                           # the first may be lost while discovery runs
            m.header.stamp = self.n.get_clock().now().to_msg()
            self.init_pub.publish(m)
            time.sleep(0.5)

    def plan(self, gx, gy, gyaw):
        m = PoseStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = float(gx), float(gy)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        time.sleep(0.5)                              # let the old transient_local path arrive first
        t_sent = time.time()
        self.goal_pub.publish(m)
        while True:                                  # a path that ends at THIS goal (navigation_node may
            if time.time() - t_sent > PLAN_TIMEOUT:  # still be replanning the old goal once per second)
                raise Abort("no path from navigation_node in 5 s (A* failed? see 6_navigation.log)")
            if self.path_t > t_sent and self.path and \
                    math.hypot(self.path[-1][0] - gx, self.path[-1][1] - gy) < 0.05:
                return list(self.path)
            time.sleep(0.05)

    def follow(self, path, gyaw, v, settle, csv):
        t_all = time.time()
        for k, (wx, wy, _) in enumerate(path):
            t0 = time.time()
            mx, my, _ = self.map_pose()
            if math.hypot(wx - mx, wy - my) < MIN_SEG:
                continue
            self.rotate_to(self.odom_yaw_for(math.atan2(wy - my, wx - mx)))
            time.sleep(settle)
            mx, my, myaw = self.map_pose()
            L = math.hypot(wx - mx, wy - my)
            dyaw = math.degrees(wrap(math.atan2(wy - my, wx - mx) - myaw))
            moved = self.drive(L, v_max=v)
            time.sleep(settle)
            ax, ay, ayaw = self.map_pose()
            err = math.hypot(wx - ax, wy - ay) * 100
            out(f"wp {k:2d}  target ({wx:6.3f}, {wy:6.3f})  segment {L * 100:5.1f} cm (heading off {dyaw:4.1f} deg "
                f"after turn)  arrived ({ax:6.3f}, {ay:6.3f})  error {err:4.1f} cm  odom moved {moved * 100:5.1f} cm  "
                f"{time.time() - t0:4.1f} s")
            csv.write(f"{k},{wx:.4f},{wy:.4f},{L:.4f},{dyaw:.2f},{ax:.4f},{ay:.4f},{math.degrees(ayaw):.2f},"
                      f"{err:.2f},{moved:.4f},{time.time() - t0:.2f}\n")
        t0 = time.time()
        self.rotate_to(self.odom_yaw_for(gyaw))
        time.sleep(settle)
        ax, ay, ayaw = self.map_pose()
        out(f"final turn {time.time() - t0:4.1f} s.  MCL end pose ({ax:.3f}, {ay:.3f}, {math.degrees(ayaw):.1f} deg)  "
            f"total {time.time() - t_all:.1f} s")
        return ax, ay, ayaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["init", "where", "go"])
    ap.add_argument("xyz", nargs="*", type=float, help="X Y YAW_DEG (init, go)")
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--v", type=float, default=0.12)
    ap.add_argument("--settle", type=float, default=0.5)
    a = ap.parse_args()
    if a.cmd in ("init", "go") and len(a.xyz) != 3:
        ap.error(f"{a.cmd} needs X Y YAW_DEG")
    if a.cmd == "go" and not a.plan_only and subprocess.run(       # list, no shell: pgrep must not match itself
            ["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode == 0:
        print("controller_node is running and would fight over /cmd_vel: stop it first")
        return 1
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/goto_v2_{a.cmd}_{time.strftime('%H%M%S')}")
    os.makedirs(out_dir, exist_ok=True)
    st.STEPS = open(f"{out_dir}/steps.txt", "a")
    st.STEPS.write(f"# {' '.join(os.sys.argv)}\n")
    rclpy.init()
    r = Nav(out_dir)
    try:
        t0 = time.time()
        while r.odom is None:
            if time.time() - t0 > 20:
                raise Abort("no /odom after 20 s")
            time.sleep(0.1)
        if a.cmd == "init":
            time.sleep(1.0)                         # TF odom -> base_footprint
            x, y, yd = a.xyz
            r.set_initial(x, y, math.radians(yd))
            wait_map(r)                             # v2: MCL publishes map only after the start pose
            try:
                mx, my, myaw = r.map_pose(max_age=1e9)
                out(f"start pose sent. MCL now: ({mx:.3f}, {my:.3f}, {math.degrees(myaw):.1f} deg). "
                    f"It updates after the robot moves a little (action model threshold).")
            except Abort as e:
                out(f"start pose sent, but {e}")
            return 0
        wait_map(r)                                 # v2: was a fixed 1 s
        if a.cmd == "where":
            mx, my, myaw = r.map_pose(max_age=1e9)
            ox, oy, oyaw = r.pose()
            out(f"MCL  ({mx:.3f}, {my:.3f}, {math.degrees(myaw):.1f} deg)   odom ({ox:.3f}, {oy:.3f}, "
                f"{math.degrees(oyaw):.1f} deg)")
            return 0
        gx, gy, gyd = a.xyz
        mx, my, myaw = r.map_pose(max_age=1e9)
        out(f"start MCL ({mx:.3f}, {my:.3f}, {math.degrees(myaw):.1f} deg) -> goal ({gx:.3f}, {gy:.3f}, {gyd:.1f} deg)")
        path = r.plan(gx, gy, math.radians(gyd))
        length = sum(math.hypot(b[0] - a_[0], b[1] - a_[1]) for a_, b in zip([(mx, my, 0)] + path, path))
        out(f"A*: {len(path)} waypoints, {length:.2f} m: " +
            "  ".join(f"({p[0]:.2f},{p[1]:.2f})" for p in path))
        if a.plan_only:
            return 0
        input("Enter = drive (Ctrl+C = stop) ")
        with open(f"{out_dir}/waypoints.csv", "w", buffering=1) as csv:
            csv.write("k,wx,wy,seg_m,heading_off_deg,mcl_x,mcl_y,mcl_yaw_deg,err_cm,odom_moved_m,time_s\n")
            ax, ay, ayaw = r.follow(path, math.radians(gyd), a.v, a.settle, csv)
        out(f"goal error (MCL): {math.hypot(gx - ax, gy - ay) * 100:.1f} cm, "
            f"{math.degrees(wrap(math.radians(gyd) - ayaw)):.1f} deg.  Logs: {out_dir}")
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
        r.ex.shutdown(timeout_sec=1.0)
        r.spin_thread.join(timeout=2.0)
        r.run_csv.close()
        r.n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
