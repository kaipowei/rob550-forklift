#!/usr/bin/env python3
"""
tag_diag_v1.py - why is a tag "not visible"? Read only: never moves the robot (12/15).

Every second prints one line:
  img N/s age A     camera images per second (/camera/image_raw), and how old the newest one was
  tag k: N/s age A  tag TF updates per second (what stack_test uses), and how old they were when they came in
The run code only uses tag data younger than 1.0 s ("age"); older ones are thrown away.

    python3 tag_diag_v1.py                 # until Ctrl+C
    python3 tag_diag_v1.py --csv FILE      # also write every message (time, what, id, age) to FILE
"""
import argparse
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

PREFIX = "tagCustom48h12:"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv")
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = rclpy.create_node("tag_diag_v1")
    f = open(a.csv, "w", buffering=1) if a.csv else None
    if f:
        f.write("t,what,id,age_s\n")
    img, tags = [], {}                              # this second: image ages; {id: [ages]}

    def age(stamp):
        return (n.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9

    def on_img(m):
        g = age(m.header.stamp)
        img.append(g)
        if f:
            f.write(f"{time.time():.3f},img,,{g:.3f}\n")

    def on_tf(m):
        for t in m.transforms:
            if t.child_frame_id.startswith(PREFIX):
                k = t.child_frame_id[len(PREFIX):]
                g = age(t.header.stamp)
                tags.setdefault(k, []).append(g)
                if f:
                    f.write(f"{time.time():.3f},tag,{k},{g:.3f}\n")

    n.create_subscription(Image, "/camera/image_raw", on_img, qos_profile_sensor_data)
    n.create_subscription(TFMessage, "/tf", on_tf, 100)
    print("tag_diag_v1: one line per second (Ctrl+C to stop). age > 1.0 s = the run code throws it away")
    t_next = time.time() + 1.0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            if time.time() < t_next:
                continue
            t_next += 1.0
            line = f"{time.strftime('%H:%M:%S')}  img {len(img):2d}/s age {max(img) if img else float('nan'):5.2f}"
            if tags:
                line += "  " + "  ".join(f"tag {k}: {len(v):2d}/s age {sum(v) / len(v):5.2f}"
                                         + (" OLD" if min(v) > 1.0 else "") for k, v in sorted(tags.items()))
            else:
                line += "  no tag"
            print(line, flush=True)
            img.clear()
            tags.clear()
    except KeyboardInterrupt:
        pass
    finally:
        if f:
            f.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
