#!/usr/bin/env python3
"""
forklift_v1.py - 叉車控制: 校正 (calibrate)、上 (up)、下 (down)、放鬆 (off)

用法:
    python3 forklift_v1.py --max-voltage 7.0 calibrate
    python3 forklift_v1.py --max-voltage 7.0 up --speed 50
    python3 forklift_v1.py --max-voltage 7.0 down --speed 25
    python3 forklift_v1.py off

方向: 位置數值增加 = 叉子往下。
第一次 calibrate 要記頂 (t) 和底 (b)。之後每次斷電重開,只要記底。
"""

import argparse
import json
import sys
from pathlib import Path

import test_servo_v1 as base
from test_full_travel_v1 import set_speed, read_pos, move_and_wait

CAL_FILE = Path(__file__).with_name("forklift_cal.json")

# LED 在 RAM 區,斷電或 reboot 會回到 0。用它判斷校正後有沒有斷過電。
ADDR_LED = (65, 1)

STEPS_PER_MM = 4096 / 66.0             # 小齒輪一圈 66 mm (CAD 計算)
MM_S_PER_UNIT = 0.229 / 60 * 66.0      # Profile Velocity 1 單位約 0.25 mm/s

JOG_VELOCITY = 50                      # 校正時的慢速
JOG_PWM = 300                          # 校正時出力小,頂到東西比較安全
JOG_TIMEOUT_S = 5.0
MOVE_PWM = 885                         # 100%,和 test_full_travel_v3 相同
DEFAULT_SPEED_MM_S = 50.0


def start_torque(bus, velocity, pwm):
    """切到 Extended Position Mode 並上力,目標先設成目前位置,避免跳動。"""
    bus.write(base.ADDR_TORQUE_ENABLE, 0)
    bus.write(base.ADDR_OPERATING_MODE, 4)
    set_speed(bus, velocity, pwm)
    bus.write(base.ADDR_GOAL_POSITION, read_pos(bus))
    bus.write(base.ADDR_TORQUE_ENABLE, 1)


def load_cal():
    return json.loads(CAL_FILE.read_text()) if CAL_FILE.exists() else {}


def calibrate(bus):
    old_travel = load_cal().get("travel")
    top = bottom = None
    start_torque(bus, JOG_VELOCITY, JOG_PWM)
    print("指令: s=下 1 mm, s10=下 10 mm, w=上 1 mm, w10=上 10 mm")
    print("      t=這裡是頂, b=這裡是底, done=存檔, q=不存檔離開")
    while True:
        cmd = input(f"[pos={read_pos(bus)}] > ").strip().lower()
        if cmd == "q":
            return
        elif cmd == "t":
            top = read_pos(bus)
            print(f"  頂 = {top}")
        elif cmd == "b":
            bottom = read_pos(bus)
            print(f"  底 = {bottom}")
        elif cmd == "done":
            if bottom is None:
                print("  還沒記底 (b)")
                continue
            travel = bottom - top if top is not None else old_travel
            if travel is None:
                print("  第一次校正要記頂 (t) 和底 (b)")
                continue
            if travel <= 0:
                print(f"  頂要比底的數值小,現在行程 = {travel},請重新記")
                continue
            cal = {"top": bottom - travel, "bottom": bottom, "travel": travel}
            CAL_FILE.write_text(json.dumps(cal))
            bus.write(ADDR_LED, 1)
            print(f"  已存檔 {cal} (行程約 {travel / STEPS_PER_MM:.0f} mm)")
            return
        elif cmd[:1] in ("s", "w"):
            try:
                mm = float(cmd[1:] or 1)
            except ValueError:
                print("  看不懂,例如 s10")
                continue
            sign = 1 if cmd[0] == "s" else -1
            try:
                move_and_wait(bus, read_pos(bus) + round(sign * mm * STEPS_PER_MM), JOG_TIMEOUT_S)
            except RuntimeError as e:
                bus.write(base.ADDR_GOAL_POSITION, read_pos(bus))  # 停止繼續推
                print(f"  [停住] {e}")
        else:
            print("  看不懂的指令")


def move_to(bus, target, speed_mm_s):
    """target 是 "top" 或 "bottom"。"""
    cal = load_cal()
    if not cal or bus.read(ADDR_LED) != 1:
        raise RuntimeError("沒有有效的校正 (沒校正過,或斷過電),請先 calibrate")
    pos = read_pos(bus)
    if not cal["top"] - 500 <= pos <= cal["bottom"] + 500:
        raise RuntimeError(f"目前位置 {pos} 超出校正範圍,請重新 calibrate")
    goal = cal[target]
    velocity = max(1, round(speed_mm_s / MM_S_PER_UNIT))  # 0 代表不限速,所以最小給 1
    start_torque(bus, velocity, MOVE_PWM)
    timeout_s = 2 * abs(goal - pos) / STEPS_PER_MM / speed_mm_s + 2
    move_and_wait(bus, goal, timeout_s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["calibrate", "up", "down", "off"])
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--speed", type=float, default=DEFAULT_SPEED_MM_S, help="mm/s,5 到 110")
    ap.add_argument("--max-voltage", type=float, default=base.MAX_SAFE_VOLTAGE)
    args = ap.parse_args()
    if not 5 <= args.speed <= 110:
        sys.exit("--speed 要在 5 到 110 之間")

    bus = base.Bus(args.id)
    bus.open()
    exit_code = 0
    hold = False  # True = 結束後保持出力 (叉子停在上面,箱子不會掉)
    try:
        if args.action != "off":
            problems = base.safety_problems(base.read_status(bus), args.max_voltage)
            if problems:
                raise RuntimeError("; ".join(problems))
        if args.action == "calibrate":
            calibrate(bus)
        elif args.action == "up":
            move_to(bus, "top", args.speed)
            hold = True
        elif args.action == "down":
            move_to(bus, "bottom", args.speed)
    except KeyboardInterrupt:
        print("\n使用者中斷")
        exit_code = 130
    except Exception as e:
        print(f"[錯誤] {e}")
        exit_code = 1
    finally:
        if hold:
            print("torque 保持開啟,要放鬆請執行: python3 forklift_v1.py off")
        else:
            try:
                bus.write(base.ADDR_TORQUE_ENABLE, 0)
                print("torque off")
            except Exception as e:
                print(f"[!!] torque off 失敗: {e},請直接關電源!")
        bus.close()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
