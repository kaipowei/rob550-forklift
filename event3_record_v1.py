#!/usr/bin/env python3
"""
event3_record_v1.py - record the camera (/camera/image_raw) to an mp4 on the car.

    python3 event3_record_v1.py                       # ~/videos/event3_YYYYmmdd_HHMMSS.mp4
    python3 event3_record_v1.py --out /tmp/test.mp4 --fps 10

One frame every 1/fps s (the newest image), so the video plays at real speed whatever the camera rate is.
The time (HH:MM:SS) is printed in the top left corner, to line the video up with steps.txt.
Stops on Ctrl+C or SIGTERM and closes the file. If cv2 is missing it prints one line and exits 0
(the run must never depend on the recording).
"""
import argparse
import os
import signal
import sys
import time

try:
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
except ImportError as e:
    print(f"[record] NOT recording: {e}", flush=True)
    sys.exit(0)

TOPIC = "/camera/image_raw"


def to_bgr(msg):
    """Image message -> BGR array (no cv_bridge). None if the encoding is not handled."""
    h, w, enc = msg.height, msg.width, msg.encoding
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("rgb8", "bgr8"):
        img = raw.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        return img[:, :, ::-1] if enc == "rgb8" else img
    if enc == "mono8":
        return cv2.cvtColor(raw.reshape(h, msg.step)[:, :w], cv2.COLOR_GRAY2BGR)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.expanduser(f"~/videos/event3_{time.strftime('%Y%m%d_%H%M%S')}.mp4"))
    ap.add_argument("--fps", type=float, default=10.0)
    a = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)

    rclpy.init()
    node = rclpy.create_node("event3_record")
    last = [None]
    node.create_subscription(Image, TOPIC, lambda m: last.__setitem__(0, m), qos_profile_sensor_data)
    stop = [False]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.__setitem__(0, True))

    out, frames, warned, t_next = None, 0, False, time.time()
    print(f"[record] waiting for {TOPIC} ... file: {a.out}", flush=True)
    while not stop[0]:
        rclpy.spin_once(node, timeout_sec=0.02)
        if time.time() < t_next or last[0] is None:
            continue
        t_next += 1.0 / a.fps
        if t_next < time.time():
            t_next = time.time() + 1.0 / a.fps
        img = to_bgr(last[0])
        if img is None:
            if not warned:
                print(f"[record] image encoding {last[0].encoding} not handled", flush=True)
                warned = True
            continue
        img = np.ascontiguousarray(img)
        if out is None:
            out = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"mp4v"), a.fps, (img.shape[1], img.shape[0]))
            if not out.isOpened():
                print("[record] cannot open the video file, NOT recording", flush=True)
                break
            print(f"[record] recording {img.shape[1]}x{img.shape[0]} at {a.fps:g} fps", flush=True)
        cv2.putText(img, time.strftime("%H:%M:%S"), (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
        out.write(img)
        frames += 1
    if out is not None:
        out.release()
    node.destroy_node()
    rclpy.shutdown()
    print(f"[record] saved {frames} frames ({frames / a.fps:.0f} s): {a.out}", flush=True)


if __name__ == "__main__":
    main()
