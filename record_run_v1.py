#!/usr/bin/env python3
"""
record_run_v1.py - log robot pose and /cmd_vel at 10 Hz to a CSV. Read only, sends nothing.

    python3 record_run_v1.py ~/pipeline_logs/latest/run.csv     (Ctrl+C to stop)

Columns: t, map x/y/yaw (map->base_footprint), odom x/y/yaw (odom->base_footprint),
cmd_vel vx/wz, cmd_age (s since the last /cmd_vel message).
"""
import math
import sys
import time

import rclpy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener, TransformException


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "run.csv"
    rclpy.init()
    node = rclpy.create_node("record_run")
    buf = Buffer()
    TransformListener(buf, node)
    cmd = {"vx": 0.0, "wz": 0.0, "t": None}

    def on_cmd(msg):
        cmd.update(vx=msg.linear.x, wz=msg.angular.z, t=time.time())

    node.create_subscription(Twist, "/cmd_vel", on_cmd, 10)
    f = open(path, "w", buffering=1)
    f.write("t,map_x,map_y,map_yaw_deg,odom_x,odom_y,odom_yaw_deg,cmd_vx,cmd_wz,cmd_age\n")
    t0 = time.time()

    def pose(parent):
        try:
            tf = buf.lookup_transform(parent, "base_footprint", Time())
        except TransformException:
            return ["", "", ""]
        t = tf.transform.translation
        return [f"{t.x:.3f}", f"{t.y:.3f}", f"{math.degrees(yaw_of(tf.transform.rotation)):.1f}"]

    def tick():
        age = "" if cmd["t"] is None else f"{time.time() - cmd['t']:.2f}"
        row = [f"{time.time() - t0:.2f}", *pose("map"), *pose("odom"),
               f"{cmd['vx']:.3f}", f"{cmd['wz']:.3f}", age]
        f.write(",".join(row) + "\n")

    node.create_timer(0.1, tick)
    print(f"recording to {path}, Ctrl+C to stop")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        f.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
