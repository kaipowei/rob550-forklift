#!/usr/bin/env python3
"""
emergency_manual_control_v1.py - the run is stuck: drive by hand, but pick up and stack stay automatic.

Use it after an Event 3 run stopped ([stop] line) or when the car is stuck. It is teleop_v1.py plus two
automatic keys. Pick and stack are the same programs as in the run (stack_test_v10_1.py pick / place).

Start (same as teleop: bringup + apriltag running, NO controller_node; the run script must be stopped):
    cd ~/forklift && python3 forklift_v5.py calibrate      # only if the fork was powered off
    python3 emergency_manual_control_v1.py

Drive (HOLD the key):                    Automatic (press the key, then the SAME key again within 3 s to confirm):
    w / s  forward / back                    p  PICK UP the green box in front (insert, align, insert, lift, carry)
    a / d  turn left / right in place        x  STACK the box on the fork onto the box in front (lift, align, insert,
    space  stop NOW      q  quit                 release, back out)
Settings: r / f speed +/- 0.05 m/s   t / g turn speed   y / h acceleration
Fork by hand (car standing still): i / k up / down 5 mm,  0 bottom  1 insert  2 carry  3 stack  4 release
Tag choice: p and x use the tag the camera sees now (nearest; pick takes an ODD tag = slot face).
    n then a digit 1 to 8 forces a tag number, n then 0 goes back to automatic.
How to use it: drive until the box is in front, about 20 to 40 cm away and the tag in view, then p (pick) or x (stack).
    While p or x runs, Ctrl+C stops it and you get the keys back.
Log: ~/pipeline_logs/latest/emergency_manual_v1_HHMMSS/run.csv
UNTESTED on the car (12/15).
"""
import argparse
import math
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

import teleop_v1 as T

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIRM_S = 3.0


class Car(T.Teleop):
    def __init__(self, out_dir):
        super().__init__(out_dir)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self.n)

    def visible_tags(self, max_age=1.0):
        """{tag: distance m} of the tags seen in the last max_age s."""
        now, seen = self.n.get_clock().now(), {}
        for k in range(1, 9):
            try:
                tf = self.buf.lookup_transform("base_footprint", f"tagCustom48h12:{k}", Time())
            except Exception:
                continue
            if (now - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9 <= max_age:
                seen[k] = math.hypot(tf.transform.translation.x, tf.transform.translation.y)
        return seen


def choose_tag(car, mode, forced):
    """-> (tag, text). tag None = nothing usable."""
    seen = car.visible_tags()
    if forced:
        return forced, f"tag {forced} (forced)"
    if not seen:
        return None, "no tag in view: drive so the box tag is in front of the camera"
    if mode == "pick":
        odd = {k: d for k, d in seen.items() if k % 2 == 1}
        if not odd:
            return None, f"camera sees {sorted(seen)}: only even tags (no slot face). Go around to an odd tag face"
        seen = odd
    k = min(seen, key=seen.get)
    return k, f"tag {k} at {seen[k] * 100:.0f} cm (camera sees {sorted(seen)})"


def run_auto(mode, tag, car, fork, fd, old_term):
    """Hand the car to stack_test_v10_1.py pick / place. Returns the new fork object."""
    car.stop()
    if fork:
        fork.close()                                   # the servo port is needed by stack_test
    termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
    cmd = [sys.executable, os.path.join(HERE, "stack_test_v10_1.py"), mode, str(tag)]
    print(f"\n>>> {' '.join(cmd[1:])}   (Ctrl+C = stop it)")
    p = subprocess.Popen(cmd, cwd=HERE, stdin=subprocess.PIPE if mode == "place" else None)
    if mode == "place":                               # "Enter = lift fork to stack, then measure"
        try:
            p.stdin.write(b"\n")
            p.stdin.flush()
        except OSError:
            pass
    try:
        p.wait()
    except KeyboardInterrupt:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
    car.stop()
    print(f"<<< finished with code {p.returncode}. You have the keys back.\n")
    tty.setcbreak(fd)
    termios.tcflush(fd, termios.TCIFLUSH)
    return T.open_fork()[0]


def main():
    ap = argparse.ArgumentParser(description="manual drive + automatic pick / stack")
    ap.add_argument("--first-hold", type=float, default=0.6)
    ap.add_argument("--hold", type=float, default=0.2)
    a = ap.parse_args()
    if subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode == 0:
        print("controller_node is running and would fight over /cmd_vel: run restart_cam_pipeline_v2.sh first")
        return 1
    if subprocess.run(["pgrep", "-f", "event3_run_v"], capture_output=True).returncode == 0:
        print("an event3_run script is still running: stop it first (Ctrl+C in its terminal)")
        return 1
    if not sys.stdin.isatty():
        print("run this in a real terminal")
        return 1
    out_dir = os.path.expanduser(f"~/pipeline_logs/latest/emergency_manual_v1_{time.strftime('%H%M%S')}")
    os.makedirs(out_dir, exist_ok=True)
    fork, heights = T.open_fork()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    car = Car(out_dir)

    def quit_signal(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, quit_signal)
    signal.signal(signal.SIGTERM, quit_signal)

    v_max, w_max, accel, fork_speed = T.V_START, T.W_START, T.A_START, T.FS_START
    v = w = 0.0
    key, until = None, 0.0
    pending = None                                     # (mode, tag, deadline) waiting for the second press
    forced, want_digit = 0, False
    fork_mm = fork.height_mm() if fork and fork.cal else None
    print(__doc__[__doc__.index("Drive ("):__doc__.index("Log:")])
    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    t0 = last = time.time()
    try:
        tty.setcbreak(fd)
        while True:
            chars = ""
            if select.select([fd], [], [], T.LOOP_DT)[0]:
                chars = os.read(fd, 1024).decode(errors="ignore")
            now = time.time()
            for c in chars:
                if want_digit:
                    want_digit = False
                    if c.isdigit():
                        forced = int(c) if 1 <= int(c) <= 8 else 0
                        print(f"tag choice: {'automatic' if not forced else forced}")
                    continue
                if c in T.DRIVE:
                    repeating = c == key and now < until
                    key, until = c, now + (a.hold if repeating else a.first_hold)
                    pending = None
                elif c == " ":
                    key, v, w, pending = None, 0.0, 0.0, None
                    car.publish(0.0, 0.0)
                elif c == "q":
                    return 0
                elif c == "n":
                    want_digit = True
                    print("tag number 1 to 8 (0 = automatic)?")
                elif c in "px":
                    mode = "pick" if c == "p" else "place"
                    if v or w:
                        print("stop the car first (space), then press it again")
                        continue
                    if pending and pending[0] == mode and now < pending[2]:
                        tag = pending[1]
                        pending = None
                        fork = run_auto(mode, tag, car, fork, fd, old_term)
                        fork_mm = fork.height_mm() if fork and fork.cal else None
                        key, last = None, time.time()
                        break
                    tag, text = choose_tag(car, mode, forced)
                    if tag is None:
                        print(f"[{mode}] {text}")
                    else:
                        pending = (mode, tag, now + CONFIRM_S)
                        print(f"[{mode}] {text}. Press {c} again within {CONFIRM_S:.0f} s to start")
                elif c in "rf":
                    v_max = T.clamp(v_max + (T.V_STEP if c == "r" else -T.V_STEP), T.V_LO, T.V_HI)
                    print(f"speed {v_max:.2f} m/s")
                elif c in "tg":
                    w_max = T.clamp(w_max + (T.W_STEP if c == "t" else -T.W_STEP), T.W_LO, T.W_HI)
                    print(f"turn {w_max:.1f} rad/s")
                elif c in "yh":
                    accel = T.clamp(accel + (T.A_STEP if c == "y" else -T.A_STEP), T.A_LO, T.A_HI)
                    print(f"accel {accel:.2f} m/s^2")
                elif c in "ik" or c in T.FORK_NAMES:
                    if fork is None:
                        print("no fork")
                    elif v or w:
                        print("stop the car first, then move the fork")
                    else:
                        car.stop()
                        h = T.fork_key(fork, heights, c, fork_speed)
                        fork_mm = fork_mm if h is None else h
                        termios.tcflush(fd, termios.TCIFLUSH)
                        key, now = None, time.time()
                        last = now
                        break
            if pending and now >= pending[2]:
                print("[auto] not confirmed, cancelled")
                pending = None
            if key and now >= until:
                key = None
            goal_v, goal_w = T.DRIVE.get(key, (0, 0))
            dt = min(now - last, 0.1)
            last = now
            v = T.ramp(v, goal_v * v_max, accel * dt)
            w = T.ramp(w, goal_w * w_max, T.W_ACCEL * dt)
            car.publish(v, w)
            odom = car.odom or ("",) * 5
            car.csv.write(",".join(map(str, [
                f"{now - t0:.2f}", time.strftime("%H:%M:%S"), key or "", f"{v:.3f}", f"{w:.3f}", f"{accel:.2f}",
                *[f"{x:.4f}" if x != "" else "" for x in odom],
                "" if fork_mm is None else f"{fork_mm:.1f}"])) + "\n")
    except KeyboardInterrupt:
        return 0
    finally:
        car.stop()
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
