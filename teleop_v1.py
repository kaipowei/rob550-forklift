#!/usr/bin/env python3
"""
teleop_v1.py - Manual keyboard remote for the MBot + forklift, to watch how a box shakes.

On the car (bringup running, no controller_node):
    python3 forklift_v5.py calibrate      # once after every power-up
    python3 teleop_v1.py

Drive (HOLD the key, release = slow down with the same acceleration):
    w / s  forward / back          a / d  turn left / right (in place)
    space  stop NOW                q      stop and quit
Settings:
    r / f  speed +/- 0.05 m/s      t / g  turn speed +/- 0.2 rad/s
    y / h  acceleration +/- 0.05 m/s^2
Fork (only while the car stands still):
    i / k  up / down 5 mm          o / l  fork speed +/- 10 mm/s
    0 bottom   1 insert   2 carry   3 stack   4 release

"Hold" is detected from the keyboard auto-repeat (a terminal has no key-release event):
--first-hold covers the pause before the repeat starts, --hold the gap between repeats.
Log: ~/pipeline_logs/latest/teleop_v1_HHMMSS/run.csv
"""
import argparse
import math
import os
import select
import signal
import subprocess
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

LOOP_DT = 0.02
V_STEP, V_LO, V_HI, V_START = 0.05, 0.05, 0.5, 0.10    # m/s
W_STEP, W_LO, W_HI, W_START = 0.2, 0.2, 2.0, 0.6       # rad/s
A_STEP, A_LO, A_HI, A_START = 0.05, 0.05, 1.0, 0.20    # m/s^2
W_ACCEL = 2.0                                          # rad/s^2, fixed
FORK_STEP = 5.0                                        # mm
FS_STEP, FS_LO, FS_HI, FS_START = 10.0, 10.0, 110.0, 30.0   # mm/s
DRIVE = {"w": (1, 0), "s": (-1, 0), "a": (0, 1), "d": (0, -1)}
FORK_NAMES = {"0": "bottom", "1": "insert", "2": "carry", "3": "stack", "4": "release"}


def clamp(x, lo, hi):
    return min(max(x, lo), hi)


def ramp(cur, goal, step):
    """Move cur toward goal by at most step."""
    return cur + clamp(goal - cur, -step, step)


class Teleop:
    def __init__(self, out_dir):
        self.n = rclpy.create_node("teleop_v1")
        self.pub = self.n.create_publisher(Twist, "/cmd_vel", 10)
        self.odom = None                    # (x, y, yaw_deg, v, wz)
        self.n.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.n)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()
        self.csv = open(f"{out_dir}/run.csv", "w", buffering=1)
        self.csv.write("t,clock,key,cmd_vx,cmd_wz,accel,odom_x,odom_y,odom_yaw_deg,odom_vx,odom_wz,fork_mm\n")

    def _on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, math.degrees(yaw), msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def publish(self, v, w):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.pub.publish(m)

    def stop(self):
        for _ in range(5):
            self.publish(0.0, 0.0)
            time.sleep(0.02)

    def close(self):
        self.ex.shutdown()
        self.thread.join(timeout=1.0)
        self.csv.close()


def open_fork():
    """Return (fork, heights), or (None, {}) so that driving still works without the fork."""
    try:
        from forklift_v5 import Forklift, HEIGHTS
        fork = Forklift()
        print(f"fork at {fork.height_mm():.1f} mm" if fork.cal else "fork NOT calibrated")
        return fork, HEIGHTS
    except Exception as e:
        print(f"[warn] no fork ({e}), driving only")
        return None, {}


def fork_key(fork, heights, key, speed):
    """Do one fork move (blocks until it arrives). Returns the height in mm, or None."""
    try:
        if key in FORK_NAMES:
            target = FORK_NAMES[key]
        else:
            target = fork.height_mm() + (FORK_STEP if key == "i" else -FORK_STEP)
        h = fork.move_to(target, speed_mm_s=speed)
        print(f"fork {h:.1f} mm")
        return h
    except Exception as e:           # not calibrated, stuck, servo comm: keep driving
        print(f"[fork] {e}")
        return None


def main():
    ap = argparse.ArgumentParser(description="keyboard remote for MBot + forklift")
    ap.add_argument("--first-hold", type=float, default=0.6, help="s, wait for the key repeat to start")
    ap.add_argument("--hold", type=float, default=0.2, help="s, key released if no repeat for this long")
    a = ap.parse_args()
    if subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode == 0:
        print("controller_node is running and would fight over /cmd_vel: run restart_cam_pipeline_v2.sh first")
        return 1
    if not sys.stdin.isatty():
        print("run this in a real terminal")
        return 1
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/teleop_v1_{time.strftime('%H%M%S')}")
    os.makedirs(out_dir, exist_ok=True)

    fork, heights = open_fork()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # we stop the car ourselves
    car = Teleop(out_dir)

    def quit_signal(*_):             # SSH window closed / kill
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, quit_signal)
    signal.signal(signal.SIGTERM, quit_signal)

    v_max, w_max, accel, fork_speed = V_START, W_START, A_START, FS_START
    v = w = 0.0
    key, until = None, 0.0           # held drive key and when it counts as released
    fork_mm = fork.height_mm() if fork and fork.cal else None

    def show():
        print(f"speed {v_max:.2f} m/s | turn {w_max:.1f} rad/s | accel {accel:.2f} m/s^2 | "
              f"fork speed {fork_speed:.0f} mm/s")

    print(__doc__[__doc__.index("Drive ("):__doc__.index('"Hold"')])
    show()
    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    t0 = last = time.time()
    try:
        tty.setcbreak(fd)
        while True:
            chars = ""
            if select.select([fd], [], [], LOOP_DT)[0]:
                chars = os.read(fd, 1024).decode(errors="ignore")
            now = time.time()
            for c in chars:
                if c in DRIVE:
                    repeating = c == key and now < until
                    key, until = c, now + (a.hold if repeating else a.first_hold)
                elif c == " ":
                    key, v, w = None, 0.0, 0.0
                    car.publish(0.0, 0.0)
                elif c == "q":
                    return 0
                elif c in "rf":
                    v_max = clamp(v_max + (V_STEP if c == "r" else -V_STEP), V_LO, V_HI)
                    show()
                elif c in "tg":
                    w_max = clamp(w_max + (W_STEP if c == "t" else -W_STEP), W_LO, W_HI)
                    show()
                elif c in "yh":
                    accel = clamp(accel + (A_STEP if c == "y" else -A_STEP), A_LO, A_HI)
                    show()
                elif c in "ol":
                    fork_speed = clamp(fork_speed + (FS_STEP if c == "o" else -FS_STEP), FS_LO, FS_HI)
                    show()
                elif c in "ik" or c in FORK_NAMES:
                    if fork is None:
                        print("no fork")
                    elif v or w:
                        print("stop the car first, then move the fork")
                    else:
                        car.stop()
                        h = fork_key(fork, heights, c, fork_speed)
                        fork_mm = fork_mm if h is None else h
                        termios.tcflush(fd, termios.TCIFLUSH)   # drop keys pressed while the fork moved
                        key, now = None, time.time()
                        last = now
                        break

            if key and now >= until:
                key = None
            goal_v, goal_w = DRIVE.get(key, (0, 0))
            dt = min(now - last, 0.1)
            last = now
            v = ramp(v, goal_v * v_max, accel * dt)
            w = ramp(w, goal_w * w_max, W_ACCEL * dt)
            car.publish(v, w)
            odom = car.odom or ("",) * 5
            car.csv.write(",".join(map(str, [
                f"{now - t0:.2f}", time.strftime("%H:%M:%S"), key or "", f"{v:.3f}", f"{w:.3f}", f"{accel:.2f}",
                *[f"{x:.4f}" if x != "" else "" for x in odom],
                "" if fork_mm is None else f"{fork_mm:.1f}"])) + "\n")
    except KeyboardInterrupt:
        return 0
    finally:
        car.stop()                   # first: the car must stop even if the terminal is gone
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
            print(f"\nstopped. log: {out_dir}/run.csv")
            if fork:
                print("fork torque stays ON. To release: python3 forklift_v5.py off")
        except (OSError, termios.error):
            pass
        if fork:
            fork.close()
        car.close()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
