#!/usr/bin/env python3
"""
insert_helpers_v1.py - helpers for insert_test_v1.sh. Only `send` publishes (one /goal_pose).

  tag   TAG N              average N fresh detections; prints "angle lateral D" (deg, cm, cm)
  goals TAG D COMP DIR     measure tag (30 samples) and write DIR/insert.json (d = D-COMP on the
                           tag normal, facing the tag) and DIR/lateral.json (on the normal, at the
                           robot's current distance)
  send  JSON               publish the goal once to /goal_pose
  final JSON D COMP        robot vs insert goal from TF: "d lateral yaw_err" (m, cm, deg)
  latlog JSON CSV          5 Hz CSV of lateral offset from the goal line until killed

Sign: lateral > 0 means the robot is LEFT of the tag normal line (seen from the robot).
"""
import json, math, sys, time
import rclpy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def node_and_tf(name):
    rclpy.init()
    n = rclpy.create_node(name)
    b = Buffer()
    TransformListener(b, n)
    return n, b


def lookup(n, b, parent, child, max_age=None, timeout=5.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.05)
        try:
            tf = b.lookup_transform(parent, child, Time())
        except Exception:
            continue
        if max_age is not None:
            age = (n.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
            if age > max_age:
                continue
        return tf
    return None


def samples(n, b, parent, frame, count, timeout=15.0):
    """Fresh tag detections in `parent`: list of (x, y, nx, ny)."""
    got, last, t0 = [], None, time.time()
    while len(got) < count and time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.05)
        try:
            tf = b.lookup_transform(parent, frame, Time())
        except Exception:
            continue
        age = (n.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        if tf.header.stamp == last or age > 1.0:
            continue
        last = tf.header.stamp
        q, t = tf.transform.rotation, tf.transform.translation
        got.append((t.x, t.y, 2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x)))
    return got


def cmd_tag(tag, count):
    n, b = node_and_tf("ins_tag")
    s = samples(n, b, "base_footprint", f"tagCustom48h12:{tag}", int(count))
    if len(s) < int(count):
        print("not_visible")
        return 1
    x, y, nx, ny = [sum(c) / len(s) for c in zip(*s)]
    th = math.atan2(-ny, -nx)                         # heading that faces the tag squarely
    print(f"{math.degrees(th):.1f} {(x * math.sin(th) - y * math.cos(th)) * 100:.1f} "
          f"{(x * math.cos(th) + y * math.sin(th)) * 100:.1f}")
    return 0


def cmd_goals(tag, d, comp, out_dir):
    n, b = node_and_tf("ins_goals")
    s = samples(n, b, "map", f"tagCustom48h12:{tag}", 30)
    rb = lookup(n, b, "map", "base_footprint")
    if len(s) < 30 or rb is None:
        print("error: tag or robot pose not available")
        return 1
    px, py, nx, ny = [sum(c) / len(s) for c in zip(*s)]
    L = math.hypot(nx, ny)
    nx, ny = nx / L, ny / L
    yaw = math.atan2(-ny, -nx)
    dg = float(d) - float(comp)
    g = {"x": px + dg * nx, "y": py + dg * ny, "yaw": yaw}
    rx, ry = rb.transform.translation.x, rb.transform.translation.y
    along = (g["x"] - rx) * math.cos(yaw) + (g["y"] - ry) * math.sin(yaw)
    g1 = {"x": g["x"] - along * math.cos(yaw), "y": g["y"] - along * math.sin(yaw), "yaw": yaw}
    json.dump(g, open(f"{out_dir}/insert.json", "w"))
    json.dump(g1, open(f"{out_dir}/lateral.json", "w"))
    print(f"insert goal ({g['x']:.3f}, {g['y']:.3f}) {math.degrees(yaw):.1f} deg, d sent {dg:.3f}")
    return 0


def cmd_send(path):
    g = json.load(open(path))
    rclpy.init()
    n = rclpy.create_node("ins_send")
    pub = n.create_publisher(PoseStamped, "/goal_pose", 10)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 3:
        rclpy.spin_once(n, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print("error: nobody listens on /goal_pose")
        return 1
    t1 = time.time()
    while time.time() - t1 < 0.7:                     # let discovery finish, else the goal can be lost
        rclpy.spin_once(n, timeout_sec=0.1)
    m = PoseStamped()
    m.header.frame_id = "map"
    m.header.stamp = n.get_clock().now().to_msg()
    m.pose.position.x, m.pose.position.y = g["x"], g["y"]
    m.pose.orientation.z, m.pose.orientation.w = math.sin(g["yaw"] / 2), math.cos(g["yaw"] / 2)
    pub.publish(m)
    t1 = time.time()
    while time.time() - t1 < 1.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    return 0


def cmd_final(path, d, comp):
    g = json.load(open(path))
    n, b = node_and_tf("ins_final")
    rb = lookup(n, b, "map", "base_footprint")
    if rb is None:
        print("error: no robot pose")
        return 1
    a = g["yaw"]
    dx, dy = g["x"] - rb.transform.translation.x, g["y"] - rb.transform.translation.y
    short = dx * math.cos(a) + dy * math.sin(a)
    left = -(-dx * math.sin(a) + dy * math.cos(a))
    yaw_err = math.degrees(math.atan2(math.sin(yaw_of(rb.transform.rotation) - a),
                                      math.cos(yaw_of(rb.transform.rotation) - a)))
    print(f"{float(d) - float(comp) + short:.3f} {left * 100:.1f} {yaw_err:.1f}")
    return 0


def cmd_latlog(path, csv_path):
    g = json.load(open(path))
    n, b = node_and_tf("ins_latlog")
    out = open(csv_path, "w", buffering=1)
    out.write("t,map_x,map_y,map_yaw_deg,lateral_left_cm,dist_to_goal_cm\n")
    c, s, t0 = math.cos(g["yaw"]), math.sin(g["yaw"]), time.time()

    def tick():
        try:
            r = b.lookup_transform("map", "base_footprint", Time())
        except Exception:
            return
        x, y = r.transform.translation.x, r.transform.translation.y
        dx, dy = x - g["x"], y - g["y"]
        out.write(f"{time.time() - t0:.2f},{x:.3f},{y:.3f},{math.degrees(yaw_of(r.transform.rotation)):.1f},"
                  f"{(-dx * s + dy * c) * 100:.1f},{-(dx * c + dy * s) * 100:.1f}\n")

    n.create_timer(0.2, tick)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    cmds = {"tag": cmd_tag, "goals": cmd_goals, "send": cmd_send, "final": cmd_final, "latlog": cmd_latlog}
    try:
        sys.exit(cmds[sys.argv[1]](*sys.argv[2:]))
    except (KeyError, IndexError, TypeError):
        print(__doc__)
        sys.exit(2)
