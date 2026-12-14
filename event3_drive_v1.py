#!/usr/bin/env python3
"""
event3_drive_v1.py - simple keyboard driving for mapping. HOLD a key to move, release to stop.

    w / Up     forward          a / Left    turn left
    s / Down   back             d / Right   turn right
    space      stop now         m  done (exit 0)     q  abort (exit 2)

Fixed speed 0.2 m/s, turn 0.6 rad/s. Needs bringup running and no controller_node.
A terminal cannot see a key release, so "hold" = keyboard auto-repeat: the first press moves for
FIRST_HOLD s (the pause before the repeat starts), each repeat extends by HOLD s.
"""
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
from geometry_msgs.msg import Twist

V, W = 0.20, 0.6                     # m/s, rad/s (fixed)
UP, DOWN = 0.5, 1.5                  # m/s^2: speed up gently, stop quickly
W_ACC = 4.0                          # rad/s^2
FIRST_HOLD, HOLD, DT = 0.55, 0.25, 0.02
KEYS = {"w": (1, 0), "s": (-1, 0), "a": (0, 1), "d": (0, -1)}
ARROWS = {"\x1b[A": "w", "\x1b[B": "s", "\x1b[D": "a", "\x1b[C": "d"}
NAMES = {"w": "FORWARD", "s": "BACK", "a": "LEFT", "d": "RIGHT", None: "stopped"}


def ramp(cur, goal, up, down):
    """Move cur toward goal; faster when slowing down."""
    step = (down if abs(goal) < abs(cur) else up) * DT
    return cur + max(min(goal - cur, step), -step)


def main():
    if subprocess.run(["pgrep", "-f", "lib/mbot_nav/controller_node"], capture_output=True).returncode == 0:
        print("controller_node is running and would fight over /cmd_vel: use Stop all first")
        return 1
    if not sys.stdin.isatty():
        print("run this in a real terminal")
        return 1
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # we stop the car ourselves
    node = rclpy.create_node("event3_drive_v1")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)

    def publish(v, w):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        pub.publish(m)

    def hangup(*_):                  # SSH window closed / kill
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, hangup)
    signal.signal(signal.SIGTERM, hangup)

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    key, until, v, w, shown = None, 0.0, 0.0, 0.0, ""
    print("HOLD: w/Up forward  s/Down back  a/Left turn left  d/Right turn right")
    print("space = stop   m = done (save the map)   q = abort")
    try:
        tty.setcbreak(fd)
        while True:
            chars = os.read(fd, 1024).decode(errors="ignore") if select.select([fd], [], [], DT)[0] else ""
            for seq, k in ARROWS.items():
                chars = chars.replace(seq, k)
            now = time.time()
            for c in chars:
                if c in KEYS:
                    until = now + (HOLD if c == key and now < until else FIRST_HOLD)
                    key = c
                elif c == " ":
                    key, v, w = None, 0.0, 0.0
                elif c == "m":
                    return 0
                elif c == "q":
                    return 2
            if key and now >= until:
                key = None
            fwd, turn = KEYS.get(key, (0, 0))
            v, w = ramp(v, fwd * V, UP, DOWN), ramp(w, turn * W, W_ACC, W_ACC)
            publish(v, w)
            if NAMES[key] != shown:
                shown = NAMES[key]
                print(f"\r> {shown:<10}", end="", flush=True)
    except KeyboardInterrupt:
        return 2
    finally:
        for _ in range(5):           # first: the car must stop
            publish(0.0, 0.0)
            time.sleep(0.02)
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            print()
        except (OSError, termios.error):
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
