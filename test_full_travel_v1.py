#!/usr/bin/env python3
"""
test_full_travel_v1.py - 叉車全行程測試 (XL330-M288-T, ID 1)

流程:
  1. 目前位置當作「頂」(執行前叉子要在最上方)
  2. 慢速往下找底: 位置 0.5 秒不再變化 = 到底,記下位置
  3. 退回 底 - 100 步
  4. 全速: 往上到 頂 + 100 -> 往下到 底 - 100 -> 往上到 頂 + 100
  5. 結束或出錯都 torque off

方向: 位置數值增加 = 叉子往下 (2026-12-10 實測)

用法:
    python3 test_full_travel_v1.py --id 1 --max-voltage 7.0 --yes
"""

import argparse
import sys
import time

import test_servo_v1 as base  # 沿用已驗證的 Bus、暫存器位址、安全檢查

# ── 設定 ──
FIND_PROFILE_VELOCITY = 50    # 找底速度,50 * 0.229 = 11.5 rpm
FIND_GOAL_PWM = 300           # 找底出力,約 34%
FIND_MAX_STEPS = 12000        # 最多往下找這麼多步 (約 180 mm),找不到底就中止
FIND_TIMEOUT_S = 25.0
STALL_STEPS = 5               # 0.5 秒內移動少於這個步數 = 卡住/到底
STALL_TIME_S = 0.5
STALL_IGNORE_S = 0.5          # 起步後這段時間不判斷卡住

FULL_PROFILE_VELOCITY = 500   # 全速,500 * 0.229 = 114.5 rpm
FULL_GOAL_PWM = 600           # 約 68%
FULL_MOVE_TIMEOUT_S = 5.0

MARGIN_STEPS = 100            # 頂和底各留的安全距離 (約 1.5 mm)
ARRIVE_TOLERANCE = 20
POLL_S = 0.05


def set_speed(bus, profile_velocity, goal_pwm):
    bus.write(base.ADDR_PROFILE_VELOCITY, profile_velocity)
    bus.write(base.ADDR_GOAL_PWM, goal_pwm)
    print(f"  速度: Profile Velocity {profile_velocity}, Goal PWM {goal_pwm}")


def read_pos(bus):
    return bus.read(base.ADDR_PRESENT_POSITION, signed=True)


def move_and_wait(bus, goal, timeout_s):
    """移動到 goal,等到位。超時就丟錯 (由 main 負責 torque off)。"""
    bus.write(base.ADDR_GOAL_POSITION, goal)
    t0 = time.time()
    while True:
        pos = read_pos(bus)
        if abs(goal - pos) <= ARRIVE_TOLERANCE:
            print(f"  到位 goal={goal} pos={pos} ({time.time() - t0:.2f} s)")
            return pos
        if time.time() - t0 > timeout_s:
            raise RuntimeError(f"{timeout_s} 秒內沒到 {goal} (pos={pos}),可能卡住")
        time.sleep(POLL_S)


def find_bottom(bus, top_pos):
    """慢速往下,位置停止變化就是底。回傳底的位置。"""
    bus.write(base.ADDR_GOAL_POSITION, top_pos + FIND_MAX_STEPS)
    t0 = time.time()
    still_since = None
    last_pos = read_pos(bus)
    while True:
        time.sleep(POLL_S)
        pos = read_pos(bus)
        elapsed = time.time() - t0
        if abs(pos - last_pos) >= STALL_STEPS:
            last_pos = pos
            still_since = None
        elif elapsed > STALL_IGNORE_S:
            still_since = still_since or time.time()
            if time.time() - still_since >= STALL_TIME_S:
                bus.write(base.ADDR_GOAL_POSITION, pos)  # 立刻停止往下推
                print(f"  找到底: pos={pos} (離頂 {pos - top_pos} 步, {elapsed:.1f} s)")
                return pos
        if pos >= top_pos + FIND_MAX_STEPS - ARRIVE_TOLERANCE:
            raise RuntimeError(f"往下 {FIND_MAX_STEPS} 步還沒到底,中止")
        if elapsed > FIND_TIMEOUT_S:
            raise RuntimeError(f"找底超過 {FIND_TIMEOUT_S} 秒,中止 (pos={pos})")


def run_test(bus):
    print("[1] torque off, Operating Mode 4")
    bus.write(base.ADDR_TORQUE_ENABLE, 0)
    bus.write(base.ADDR_OPERATING_MODE, 4)
    set_speed(bus, FIND_PROFILE_VELOCITY, FIND_GOAL_PWM)
    top_pos = read_pos(bus)
    bus.write(base.ADDR_GOAL_POSITION, top_pos)  # torque on 時不跳
    bus.write(base.ADDR_TORQUE_ENABLE, 1)
    print(f"  torque on, 頂 = {top_pos}")

    print("[2] 慢速往下找底")
    bottom_pos = find_bottom(bus, top_pos)

    upper_goal = top_pos + MARGIN_STEPS
    lower_goal = bottom_pos - MARGIN_STEPS
    if lower_goal - upper_goal < 200:
        raise RuntimeError(f"行程太短 (頂 {top_pos}, 底 {bottom_pos}),不做全速測試")

    print(f"[3] 慢速退回 底 - {MARGIN_STEPS} = {lower_goal}")
    move_and_wait(bus, lower_goal, FIND_TIMEOUT_S)

    print("[4] 全速")
    set_speed(bus, FULL_PROFILE_VELOCITY, FULL_GOAL_PWM)
    print(f"  往上 -> {upper_goal}")
    move_and_wait(bus, upper_goal, FULL_MOVE_TIMEOUT_S)
    time.sleep(0.5)
    print(f"  往下 -> {lower_goal}")
    move_and_wait(bus, lower_goal, FULL_MOVE_TIMEOUT_S)
    time.sleep(0.5)
    print(f"  往上 -> {upper_goal}")
    move_and_wait(bus, upper_goal, FULL_MOVE_TIMEOUT_S)

    print(f"完成。頂 {top_pos}, 底 {bottom_pos}, 全行程 {bottom_pos - top_pos} 步")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, required=True)
    ap.add_argument("--yes", action="store_true", help="必須加,確認叉子在最上方且安全")
    ap.add_argument("--max-voltage", type=float, default=base.MAX_SAFE_VOLTAGE)
    args = ap.parse_args()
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
            run_test(bus)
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
