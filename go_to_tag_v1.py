#!/usr/bin/env python3
"""
go_to_tag_v1.py - Drive to a point straight in front of an AprilTag.

Needs running: mbot_bringup, slam_toolbox, apriltag.launch.py,
navigation_node (pose_source:=tf), controller_node (use_localization:=true).

    source ~/mbot_ws/install/setup.bash
    python3 go_to_tag_v1.py 3              # stop 40 cm in front of tag 3
    python3 go_to_tag_v1.py 3 --dist 0.35

It shows the goal and asks before driving. To stop the robot: Ctrl+C the controller_node.
"""

import argparse
import math
import time

import rclpy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException

ROBOT_FRAME = "base_footprint"
MAX_TAG_AGE_S = 1.0     # older detections are ignored (tag not visible now)
SAMPLES = 10            # average this many detections to reduce noise
MAX_DRIVE_M = 1.5       # refuse goals farther than this


def tag_normal_xy(q):
    """Direction the tag face points, in the map plane (third column of the rotation)."""
    nx = 2 * (q.x * q.z + q.w * q.y)
    ny = 2 * (q.y * q.z - q.w * q.x)
    return nx, ny


def goal_from_tag(px, py, nx, ny, dist):
    """Point `dist` m out from the tag face, heading back toward the tag."""
    length = math.hypot(nx, ny)
    nx, ny = nx / length, ny / length
    return px + dist * nx, py + dist * ny, math.atan2(-ny, -nx)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def lookup(buf, child):
    try:
        return buf.lookup_transform("map", child, Time())
    except TransformException:
        return None


def read_tag(node, buf, frame, timeout_s=10.0):
    """Average fresh detections. Returns (x, y, nx, ny)."""
    got, last_stamp, t0 = [], None, time.time()
    while len(got) < SAMPLES:
        if time.time() - t0 > timeout_s:
            raise RuntimeError(f"tag not visible ({len(got)} samples in {timeout_s:.0f} s)")
        rclpy.spin_once(node, timeout_sec=0.1)
        tf = lookup(buf, frame)
        if tf is None:
            continue
        stamp = Time.from_msg(tf.header.stamp, clock_type=node.get_clock().clock_type)
        age = (node.get_clock().now() - stamp).nanoseconds / 1e9
        if age > MAX_TAG_AGE_S or tf.header.stamp == last_stamp:
            continue
        last_stamp = tf.header.stamp
        t = tf.transform.translation
        got.append((t.x, t.y, *tag_normal_xy(tf.transform.rotation)))
    return [sum(c) / len(got) for c in zip(*got)]


def robot_pose(buf):
    tf = lookup(buf, ROBOT_FRAME)
    if tf is None:
        raise RuntimeError("no map->base_footprint: is slam_toolbox running?")
    t = tf.transform.translation
    return t.x, t.y, yaw_of(tf.transform.rotation)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tag", type=int, help="AprilTag id")
    ap.add_argument("--dist", type=float, default=0.40,
                    help="m from tag face to robot center, default 0.40")
    args = ap.parse_args()
    if not 0.25 <= args.dist <= 1.0:
        ap.error("--dist must be 0.25 to 1.0")

    rclpy.init()
    node = rclpy.create_node("go_to_tag")
    buf = Buffer()
    TransformListener(buf, node)
    pub = node.create_publisher(PoseStamped, "/goal_pose", 10)
    try:
        px, py, nx, ny = read_tag(node, buf, f"tagCustom48h12:{args.tag}")
        rx, ry, ryaw = robot_pose(buf)
        if math.hypot(nx, ny) < 0.7 or (rx - px) * nx + (ry - py) * ny <= 0:
            raise RuntimeError("tag direction looks wrong, face the box to the camera and retry")
        gx, gy, gyaw = goal_from_tag(px, py, nx, ny, args.dist)
        drive = math.hypot(gx - rx, gy - ry)
        print(f"robot ({rx:.2f}, {ry:.2f}) {math.degrees(ryaw):.0f} deg")
        print(f"tag   ({px:.2f}, {py:.2f})")
        print(f"goal  ({gx:.2f}, {gy:.2f}) {math.degrees(gyaw):.0f} deg, {drive * 100:.0f} cm away")
        if drive > MAX_DRIVE_M:
            raise RuntimeError("goal is too far, something is wrong")
        if input("Enter = drive, n = cancel: ").strip().lower() == "n":
            return

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x, goal.pose.position.y = gx, gy
        goal.pose.orientation.z = math.sin(gyaw / 2)
        goal.pose.orientation.w = math.cos(gyaw / 2)
        t0 = time.time()
        while pub.get_subscription_count() == 0:
            if time.time() - t0 > 3:
                raise RuntimeError("nobody listens on /goal_pose: is navigation_node running?")
            rclpy.spin_once(node, timeout_sec=0.1)
        pub.publish(goal)

        t0 = last_print = time.time()
        while time.time() - t0 < 30:
            rclpy.spin_once(node, timeout_sec=0.1)
            rx, ry, ryaw = robot_pose(buf)
            err = math.hypot(gx - rx, gy - ry)
            yaw_err = math.degrees(math.atan2(math.sin(gyaw - ryaw), math.cos(gyaw - ryaw)))
            if err < 0.03 and abs(yaw_err) < 5:
                print(f"arrived: {err * 100:.1f} cm, {yaw_err:.1f} deg off")
                return
            if time.time() - last_print > 1:
                print(f"  {err * 100:.0f} cm, {yaw_err:.0f} deg to go")
                last_print = time.time()
        print("not there after 30 s")
    except RuntimeError as e:
        print(f"[error] {e}")
    except KeyboardInterrupt:
        print("\nstopped watching. The robot may still move: Ctrl+C the controller_node.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
