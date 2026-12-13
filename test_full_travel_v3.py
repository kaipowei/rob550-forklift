#!/usr/bin/env python3
"""
test_full_travel_v3.py - 叉車全速行程測試 (比例可調) (XL330-M288-T)

v1 的「慢速找底」行不通 (沒有實體擋塊,馬達一路空轉 12000 步)。
v2 改用 2026-12-10 這次開機實際量到的位置:
    頂 = 967, 往下走過頭的終點 = 12963 → 行程 11996 步
注意: 位置數值只在同一次開機有效,斷電後要重新量。

流程: 全速 上 -> 下 (85% 行程) -> 上,結束 torque off。
方向: 位置數值增加 = 叉子往下。

用法:
    python3 test_full_travel_v3.py --id 1 --max-voltage 7.0 --yes --fraction 0.75
"""

import argparse
import sys
import time

import test_servo_v1 as base
from test_full_travel_v1 import set_speed, read_pos, move_and_wait

# ── 設定 (這次開機實測) ──
TOP_POS = 0
MEASURED_END_POS = 14000
DEFAULT_TRAVEL_FRACTION = 0.75         # v2 的 0.85 往下太多
TOP_MARGIN_STEPS = 300                 # 頂端不硬撞

UPPER_GOAL = TOP_POS + TOP_MARGIN_STEPS  # 1267

FULL_PROFILE_VELOCITY = 500            # 約 114.5 rpm
FULL_GOAL_PWM = 885                    # 100% (使用者要求不限)
MOVE_TIMEOUT_S = 6.0
PAUSE_S = 1.0


def run_test(bus, travel_fraction):
    lower_goal = UPPER_GOAL + round((MEASURED_END_POS - TOP_POS) * travel_fraction)
    pos = read_pos(bus)
    if not (TOP_POS - 500 <= pos <= MEASURED_END_POS + 1500):
        raise RuntimeError(f"目前位置 {pos} 不在預期範圍,可能斷過電,位置基準已失效")

    bus.write(base.ADDR_TORQUE_ENABLE, 0)
    bus.write(base.ADDR_OPERATING_MODE, 4)
    set_speed(bus, FULL_PROFILE_VELOCITY, FULL_GOAL_PWM)
    bus.write(base.ADDR_GOAL_POSITION, pos)
    bus.write(base.ADDR_TORQUE_ENABLE, 1)
    print(f"torque on, 起點 {pos}, 上 {UPPER_GOAL}, 下 {lower_goal} ({travel_fraction:.0%} 行程)")

    for label, goal in (("上", UPPER_GOAL), ("下", lower_goal), ("上", UPPER_GOAL)):
        print(f"全速往{label} -> {goal}")
        move_and_wait(bus, goal, MOVE_TIMEOUT_S)
        time.sleep(PAUSE_S)
    print("完成")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, required=True)
    ap.add_argument("--yes", action="store_true")
    ap.add_argument("--max-voltage", type=float, default=base.MAX_SAFE_VOLTAGE)
    ap.add_argument("--fraction", type=float, default=DEFAULT_TRAVEL_FRACTION,
                    help="往下走幾成行程,0.1 到 0.85")
    args = ap.parse_args()
    if not 0.1 <= args.fraction <= 0.85:
        sys.exit("--fraction 要在 0.1 到 0.85 之間")
    if not args.yes:
        sys.exit("這個測試會全速轉動馬達,請加 --yes 確認。")

    bus = base.Bus(args.id)
    bus.open()
    exit_code = 0
    try:
        status = base.read_status(bus)
        problems = base.safety_problems(status, args.max_voltage)
        if problems:
            for p in problems:
                print(f"  [!!] {p}")
            exit_code = 1
        else:
            run_test(bus, args.fraction)
    except KeyboardInterrupt:
        print("\n使用者中斷")
        exit_code = 130
    except Exception as e:
        print(f"[錯誤] {e}")
        exit_code = 1
    finally:
        try:
            bus.write(base.ADDR_TORQUE_ENABLE, 0)
            print("torque off")
        except Exception as e:
            print(f"[!!] torque off 失敗: {e} ── 請直接關電源!")
        bus.close()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
