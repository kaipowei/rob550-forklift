#!/usr/bin/env python3
"""
event3_preflight_v1.py LAYOUT - checks before a run. Prints OK / FAIL and how to fix each one.
Run it with the nodes up (menu: Start robot) and the start pose set. Nothing moves.
Exit code 0 = everything OK.
"""
import argparse
import importlib
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, CameraInfo
from tf2_ros import Buffer, TransformListener
from mbot_interfaces.msg import BatteryADC

import event3_versions_v1 as versions

plan = importlib.import_module(versions.PLANNER)

MIN_BATTERY = 11.0       # V, ASSUMPTION (12 V pack); the value is always printed
FORK_READS, FORK_MAX_FAIL = 20, 10
RESTART = "menu: Stop all, then Start robot"
results = []


def check(name, ok, detail="", fix=""):
    results.append(ok)
    print(f"  [{'OK' if ok else 'FAIL'}] {name}: {detail}" + ("" if ok or not fix else f"\n         fix: {fix}"))


def count(pattern):
    r = subprocess.run(["pgrep", "-fc", pattern], capture_output=True, text=True)
    return int(r.stdout.strip() or 0)


def check_nodes():
    for name, pattern in (("bringup", "ros2 launch mbot_bringup"), ("lidar driver", "sllidar_node"),
                          ("localization", "lib/mbot_slam/localization_node"),
                          ("A* planner", "lib/mbot_nav/navigation_node"), ("apriltag", "lib/apriltag_ros/apriltag_node")):
        n = count(pattern)
        check(name, n == 1, f"{n} running", RESTART)
    n = count("lib/mbot_nav/controller_node")
    check("no controller_node", n == 0, f"{n} running", "menu: Stop all (it would fight over /cmd_vel)")


def check_topics(layout):
    n = rclpy.create_node("event3_preflight")
    got = {"scan": 0, "odom": 0, "camera": 0}
    last = {}

    def on(key):
        def f(msg):
            got[key] = got.get(key, 0) + 1
            last[key] = msg
        return f

    n.create_subscription(LaserScan, "/scan", on("scan"), qos_profile_sensor_data)
    n.create_subscription(Odometry, "/odom", on("odom"), qos_profile_sensor_data)
    n.create_subscription(CameraInfo, "/camera/camera_info", on("camera"), qos_profile_sensor_data)
    n.create_subscription(BatteryADC, "/battery_adc", on("battery"), qos_profile_sensor_data)
    n.create_subscription(OccupancyGrid, "/map_plan", on("map"),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    buf = Buffer()
    TransformListener(buf, n)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(3.0)                                  # discovery
    before = dict(got)
    time.sleep(3.0)
    hz = {k: (got.get(k, 0) - before.get(k, 0)) / 3.0 for k in got}

    check("lidar /scan", hz["scan"] > 5, f"{hz['scan']:.1f} Hz", RESTART + " (if again: unplug the lidar USB, charge)")
    check("odometry /odom", hz["odom"] > 10, f"{hz['odom']:.0f} Hz", RESTART)
    check("camera", hz["camera"] > 2, f"{hz['camera']:.1f} Hz", RESTART)
    if "battery" in last:
        v = last["battery"].volts[3]
        check("battery", v >= MIN_BATTERY, f"{v:.2f} V (limit {MIN_BATTERY})", "charge or change the battery")
    else:
        check("battery", False, "no /battery_adc message", RESTART)

    if "map" in last:
        m = last["map"]
        g = np.array(m.data).reshape(m.info.height, m.info.width)
        r, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        missing = [name for name, b in layout.boxes.items()
                   if not (0 <= int((b.y - oy) / r) < g.shape[0] and 0 <= int((b.x - ox) / r) < g.shape[1]
                           and g[int((b.y - oy) / r), int((b.x - ox) / r)] > 50)]
        check("A* map has the boxes", not missing, "all there" if not missing else f"missing {missing}",
              "layout changed after Start robot: Stop all, choose the layout, Start robot")
    else:
        check("A* map /map_plan", False, "no message", RESTART)

    try:
        t = buf.lookup_transform("map", "base_footprint", Time()).transform.translation
        check("start pose (MCL)", True, f"car at ({t.x:.2f}, {t.y:.2f}) m. Is that right?")
        try:
            steps, total, _ = plan.plan_order(layout, (t.x, t.y))
            check("A* plan from here", True, f"{total:.1f} m, order {[s[0].box.pair for s in steps]}")
        except ValueError as e:
            check("A* plan from here", False, str(e), "check the start pose and the box positions")
    except Exception:
        check("start pose (MCL)", False, "no map -> base_footprint", "menu: Set start pose (car standing still)")
    ex.shutdown(timeout_sec=1.0)
    n.destroy_node()


def check_fork():
    try:
        from forklift_v5 import Forklift, ADDR_LED, ADDR_PRESENT_POS, ADDR_VOLTAGE, COMM_SUCCESS
        fork = Forklift()
    except Exception as e:
        check("fork servo", False, str(e), "check the servo cable and power")
        return
    try:
        try:
            fork._check_cal()
            check("fork calibrated", True, f"height {fork.height_mm():.1f} mm, servo {fork._read(ADDR_VOLTAGE) / 10} V")
        except RuntimeError as e:
            check("fork calibrated", False, str(e), "menu: Fork (calibrate)")
        fails = 0
        for _ in range(FORK_READS):                  # raw reads, no retry, no motion
            _, result, _ = fork.pkt.read4ByteTxRx(fork.port, fork.id, ADDR_PRESENT_POS[0])
            fails += result != COMM_SUCCESS
            time.sleep(0.02)
        check("fork communication", fails <= FORK_MAX_FAIL, f"{fails}/{FORK_READS} raw reads failed",
              "check the servo cable (the run retries 5 x 3 times and goes on)")
    except RuntimeError as e:
        check("fork", False, str(e), "check the servo cable and power")
    finally:
        fork.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    a = ap.parse_args()
    try:
        layout = plan.Layout(a.layout)
    except Exception as e:
        print(f"  [FAIL] layout {a.layout}: {e}")
        return 1
    print("boxes in the layout (compare with the field):")
    for name, b in sorted(layout.boxes.items()):
        print(f"    {b.color:<5} {b.pair}-{b.pair + 1}  at ({b.x:.2f}, {b.y:.2f})")
    check_nodes()
    rclpy.init()
    try:
        check_topics(layout)
    finally:
        rclpy.try_shutdown()
    check_fork()
    bad = results.count(False)
    print("\nALL OK" if not bad else f"\n{bad} FAIL")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
