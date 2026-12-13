#!/usr/bin/env python3
"""
forklift_v5.py - Forklift driver for the MBot (Dynamixel XL330-M288-T, rack and pinion).

Use it from the command line:
    python3 forklift_v5.py calibrate          # once after every power-up
    python3 forklift_v5.py teach              # once: the 4 heights, saved to forklift_heights.json
    python3 forklift_v5.py move carry --speed 50
    python3 forklift_v5.py move 30            # 30 mm above the bottom point
    python3 forklift_v5.py status
    python3 forklift_v5.py off                # torque off (fork can drop!)

Or from task code (same folder):
    from forklift_v5 import Forklift
    fork = Forklift()
    fork.move_to("insert")
    fork.move_to("carry", speed_mm_s=30)
    fork.close()

v5: every servo read / write is retried up to COMM_TRIES times (10 ms apart). With the camera +
    apriltag running, about 7 of 10 commands failed with "Incorrect status packet" (2026-12-12).

Height = mm ABOVE THE BOTTOM POINT (the one you set in calibrate).
Motor direction: position value goes UP when the fork goes DOWN.
"""

import argparse
import json
import sys
import time
from pathlib import Path

from dynamixel_sdk import PortHandler, COMM_SUCCESS
from mbot_servo_library import initialize_GPIO, close_GPIO, GPIOPacketHandler
from mbot_servo_library.xseries_wrapper import BAUDRATE

# ---------------------------------------------------------------- settings --
SERVO_ID = 1
PORT_NAME = "/dev/ttyAMA0"
CAL_FILE = Path(__file__).with_name("forklift_cal.json")          # top/bottom, every power-up
HEIGHTS_FILE = Path(__file__).with_name("forklift_heights.json")  # taught heights, kept

# Named heights, mm above the bottom point (fork touching the floor). "top" is filled in from calibration.
# Values below are first guesses from the box CAD. Heights saved by "teach"
# in HEIGHTS_FILE replace them.
HEIGHTS = {
    "bottom": 0.0,
    "insert": 6.0,     # fork slides into the slot (slot is 5 to 15 mm above floor)
    "carry": 25.0,     # box lifted about 10 mm off the floor
    "stack": 140.0,    # box bottom higher than the 120 mm red box
    "release": 125.0,  # green box sits on red box, fork free inside the slot
    "top": None,
}
TEACHABLE = ("insert", "carry", "stack", "release")
if HEIGHTS_FILE.exists():
    HEIGHTS.update(json.loads(HEIGHTS_FILE.read_text()))

STEPS_PER_MM = 4096 / 66.0            # pinion: 14 teeth, module 1.5 -> 66 mm per turn
MM_S_PER_VEL_UNIT = 0.229 / 60 * 66.0  # 1 Profile Velocity unit = 0.229 rpm = 0.25 mm/s
DEFAULT_SPEED_MM_S = 50.0
MIN_SPEED_MM_S, MAX_SPEED_MM_S = 5.0, 110.0
GOAL_PWM = 885                         # 100 %
ARRIVE_TOL_STEPS = 20
COMM_TRIES = 5                         # v5: tries per servo read / write
EXPECTED_TRAVEL_MM = 147.0             # CAD estimate, only used for a warning
MAX_VOLTAGE = 7.0
MAX_TEMP_C = 60

# XL330-M288 control table (address, bytes)
ADDR_MODEL = (0, 2)
ADDR_MODE = (11, 1)                    # 4 = extended position (multi-turn)
ADDR_TORQUE = (64, 1)
ADDR_LED = (65, 1)                     # RAM: back to 0 after power loss
ADDR_HW_ERROR = (70, 1)
ADDR_GOAL_PWM = (100, 2)
ADDR_PROFILE_VEL = (112, 4)
ADDR_GOAL_POS = (116, 4)
ADDR_PRESENT_POS = (132, 4)
ADDR_VOLTAGE = (144, 2)                # 0.1 V
ADDR_TEMP = (146, 1)


class Forklift:
    def __init__(self, servo_id=SERVO_ID):
        self.id = servo_id
        self.port = PortHandler(PORT_NAME)
        self.pkt = GPIOPacketHandler()
        initialize_GPIO()
        if not self.port.openPort() or not self.port.setBaudRate(BAUDRATE):
            raise RuntimeError(f"cannot open {PORT_NAME}")
        self.cal = json.loads(CAL_FILE.read_text()) if CAL_FILE.exists() else None
        self._safety_check()

    # ------------------------------------------------------------ low level --
    def _read(self, addr):
        address, size = addr
        fn = {1: self.pkt.read1ByteTxRx, 2: self.pkt.read2ByteTxRx,
              4: self.pkt.read4ByteTxRx}[size]
        for i in range(COMM_TRIES):                      # v5: retry
            value, result, _ = fn(self.port, self.id, address)
            if result == COMM_SUCCESS:
                break
            print(f"[retry] read {address} try {i + 1}: {self.pkt.getTxRxResult(result)}")
            time.sleep(0.01)
        else:
            raise RuntimeError(f"read {address} failed {COMM_TRIES} times")
        if value >= 1 << (size * 8 - 1):   # signed
            value -= 1 << (size * 8)
        return value

    def _write(self, addr, value):
        address, size = addr
        fn = {1: self.pkt.write1ByteTxRx, 2: self.pkt.write2ByteTxRx,
              4: self.pkt.write4ByteTxRx}[size]
        if value < 0:
            value += 1 << (size * 8)
        for i in range(COMM_TRIES):                      # v5: retry (writes set a value, safe to repeat)
            result, error = fn(self.port, self.id, address, value)
            if result == COMM_SUCCESS and error == 0:
                break
            print(f"[retry] write {address} try {i + 1}: result {result}, error {error}")
            time.sleep(0.01)
        else:
            raise RuntimeError(f"write {address} failed {COMM_TRIES} times")

    def _safety_check(self):
        model, volt = self._read(ADDR_MODEL), self._read(ADDR_VOLTAGE) / 10
        temp, err = self._read(ADDR_TEMP), self._read(ADDR_HW_ERROR)
        if model != 1200:
            raise RuntimeError(f"model {model} is not XL330-M288 (1200)")
        if volt > MAX_VOLTAGE or temp > MAX_TEMP_C or err:
            raise RuntimeError(f"unsafe: {volt} V, {temp} C, hw error {err}")

    def position(self):
        return self._read(ADDR_PRESENT_POS)

    def torque_off(self):
        self._write(ADDR_TORQUE, 0)

    def _torque_on(self, speed_mm_s):
        speed = min(max(speed_mm_s, MIN_SPEED_MM_S), MAX_SPEED_MM_S)
        self._write(ADDR_TORQUE, 0)
        self._write(ADDR_MODE, 4)
        self._write(ADDR_PROFILE_VEL, max(1, round(speed / MM_S_PER_VEL_UNIT)))
        self._write(ADDR_GOAL_PWM, GOAL_PWM)
        self._write(ADDR_GOAL_POS, self.position())  # no jump at torque on
        self._write(ADDR_TORQUE, 1)
        return speed

    # ------------------------------------------------------------ calibrate --
    def calibrate(self):
        """Torque off, pull the fork by hand to the top and bottom, press Enter."""
        self._write(ADDR_TORQUE, 0)
        self._write(ADDR_MODE, 4)
        input("Pull the fork by hand to the TOP point, then press Enter ")
        top = self.position()
        input("Pull the fork by hand to the BOTTOM point, then press Enter ")
        bottom = self.position()
        travel_mm = (bottom - top) / STEPS_PER_MM
        if travel_mm <= 10:
            raise RuntimeError(f"travel {travel_mm:.0f} mm is too small, try again")
        if abs(travel_mm - EXPECTED_TRAVEL_MM) > 20:
            print(f"[warn] travel {travel_mm:.0f} mm, CAD says about {EXPECTED_TRAVEL_MM:.0f} mm")
        self.cal = {"top": top, "bottom": bottom}
        CAL_FILE.write_text(json.dumps(self.cal))
        self._write(ADDR_LED, 1)  # LED on = calibration valid since power-up
        print(f"Saved {CAL_FILE.name}: top {top}, bottom {bottom}, travel {travel_mm:.0f} mm")

    def teach(self):
        """Torque off. For each of the 4 heights: pull the fork by hand, press Enter.
        Type s + Enter to skip one (keeps its old value). Saved for good."""
        self._check_cal()
        self.torque_off()
        saved = json.loads(HEIGHTS_FILE.read_text()) if HEIGHTS_FILE.exists() else {}
        for name in TEACHABLE:
            ans = input(f"Pull the fork to the '{name}' height (now {HEIGHTS[name]} mm), "
                        "press Enter (s = skip) ")
            if ans.strip().lower() == "s":
                continue
            h = self.height_mm()
            if not -5 <= h <= self.travel_mm() + 5:
                print(f"  {h:.1f} mm is outside the calibrated range, not saved")
                continue
            saved[name] = HEIGHTS[name] = round(h, 1)
            HEIGHTS_FILE.write_text(json.dumps(saved))  # save after each one
            print(f"  {name} = {saved[name]} mm")
        print(f"Heights: {HEIGHTS}")

    # ----------------------------------------------------------------- move --
    def travel_mm(self):
        return (self.cal["bottom"] - self.cal["top"]) / STEPS_PER_MM

    def height_mm(self):
        return (self.cal["bottom"] - self.position()) / STEPS_PER_MM

    def _check_cal(self):
        if self.cal is None or self._read(ADDR_LED) != 1:
            raise RuntimeError("not calibrated since power-up, run: calibrate")

    def move_to(self, target, speed_mm_s=DEFAULT_SPEED_MM_S):
        """target: a name in HEIGHTS, or a number in mm above the bottom point.
        Blocks until the fork arrives. Torque stays on so a box will not drop."""
        self._check_cal()
        if isinstance(target, str):
            h = HEIGHTS[target]
            h = self.travel_mm() if h is None else h
        else:
            h = float(target)
        h = min(max(h, 0.0), self.travel_mm())  # never past the calibrated ends
        goal = round(self.cal["bottom"] - h * STEPS_PER_MM)
        start = self.position()
        speed = self._torque_on(speed_mm_s)
        self._write(ADDR_GOAL_POS, goal)
        timeout = 2 * abs(goal - start) / STEPS_PER_MM / speed + 2
        t0 = time.time()
        while abs(goal - self.position()) > ARRIVE_TOL_STEPS:
            if time.time() - t0 > timeout:
                self._write(ADDR_GOAL_POS, self.position())  # stop pushing
                raise RuntimeError(f"stuck: did not reach {h:.0f} mm in {timeout:.1f} s")
            time.sleep(0.02)
        return self.height_mm()

    def close(self, torque_off=False):
        if torque_off:
            self.torque_off()
        self.port.closePort()
        close_GPIO()


def main():
    ap = argparse.ArgumentParser(description="MBot forklift driver")
    ap.add_argument("action", choices=["calibrate", "teach", "move", "status", "off"])
    ap.add_argument("target", nargs="?", help="height name or mm, for move")
    ap.add_argument("--speed", type=float, default=DEFAULT_SPEED_MM_S, help="mm/s, 5 to 110")
    args = ap.parse_args()

    fork = Forklift()
    torque_off = True
    try:
        if args.action == "calibrate":
            fork.calibrate()
        elif args.action == "teach":
            fork.teach()
        elif args.action == "move":
            if args.target is None:
                sys.exit(f"give a target: {list(HEIGHTS)} or a number in mm")
            target = args.target if args.target in HEIGHTS else float(args.target)
            print(f"at {fork.move_to(target, args.speed):.1f} mm")
            torque_off = False
            print("torque stays ON. To release: python3 forklift_v5.py off")
        elif args.action == "status":
            torque_off = False
            if fork.cal:
                print(f"height {fork.height_mm():.1f} mm of {fork.travel_mm():.0f} mm, "
                      f"calibration valid: {fork._read(ADDR_LED) == 1}")
            print(f"position {fork.position()}, heights {HEIGHTS}")
    except KeyboardInterrupt:
        print("\nstopped by user")
    except Exception as e:
        print(f"[error] {e}")
    finally:
        fork.close(torque_off=torque_off)
        if torque_off:
            print("torque off")


if __name__ == "__main__":
    main()
