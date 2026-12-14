"""
Fake forklift_v5 for the MuJoCo sim: same Forklift interface, talks to mj_sim_v1.py over UDP.
run_in_sim_v1.py puts it in place of the real driver, which is never imported on the laptop.
HEIGHTS = the first guess values of the real driver (the robot has its own taught values).
"""
import os
import socket
import time

HEIGHTS = {"bottom": 0.0, "insert": 6.0, "carry": 25.0, "stack": 140.0, "release": 125.0, "top": None}
TRAVEL_MM = 147.0
ADDR = ("127.0.0.1", int(os.environ.get("FORK_PORT", 47800)))


class Forklift:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(2.0)
        self.height_mm()                       # fails here if the sim is not running

    def _ask(self, text):
        self.s.sendto(text.encode(), ADDR)
        try:
            return float(self.s.recvfrom(64)[0])
        except (socket.timeout, ConnectionError):
            raise RuntimeError("fork sim not answering: read failed (is mj_sim_v1 running?)")

    def height_mm(self):
        return self._ask("get")

    def travel_mm(self):
        return TRAVEL_MM

    def move_to(self, target, speed_mm_s=50.0):
        h = HEIGHTS[target] if isinstance(target, str) else float(target)
        h = TRAVEL_MM if h is None else min(max(h, 0.0), TRAVEL_MM)
        self._ask(f"go {h} {speed_mm_s}")
        t_end = time.time() + 2 * TRAVEL_MM / speed_mm_s + 2
        while abs(self.height_mm() - h) > 1.0:
            if time.time() > t_end:
                raise RuntimeError(f"stuck: did not reach {h:.0f} mm")
            time.sleep(0.02)
        return self.height_mm()

    def close(self, torque_off=False):
        self.s.close()
