#!/usr/bin/env python3
"""
test_servo_v1.py - 叉車馬達 (XL330-M288-T) 接線測試

用法:
    python3 test_servo_v1.py --id 1 read          # 只讀,不寫任何暫存器,馬達不會動
    python3 test_servo_v1.py --id 1 move --yes    # 小幅轉動 +200 步再回原位

位址全部對照 ROBOTIS XL330-M288 e-Manual (Protocol 2.0 control table)。
不修改課程函式庫,只 import 它的 GPIO 半雙工 packet handler 與 BAUDRATE。
"""

import argparse
import sys
import time

from dynamixel_sdk import PortHandler, COMM_SUCCESS
from mbot_servo_library import initialize_GPIO, close_GPIO, GPIOPacketHandler
from mbot_servo_library.xseries_wrapper import BAUDRATE

PORT_NAME = "/dev/ttyAMA0"

# ── XL330-M288 control table (e-Manual) ── (address, size in bytes)
ADDR_MODEL_NUMBER = (0, 2)           # XL330-M288 = 1200
ADDR_FIRMWARE_VERSION = (6, 1)
ADDR_OPERATING_MODE = (11, 1)        # 3 = Position, 4 = Extended Position
ADDR_PWM_LIMIT = (36, 2)
ADDR_TORQUE_ENABLE = (64, 1)
ADDR_HARDWARE_ERROR_STATUS = (70, 1)
ADDR_GOAL_PWM = (100, 2)             # 位置模式下也會當作 PWM 上限
ADDR_PROFILE_VELOCITY = (112, 4)     # 單位 0.229 rpm
ADDR_GOAL_POSITION = (116, 4)
ADDR_PRESENT_PWM = (124, 2)
ADDR_PRESENT_CURRENT = (126, 2)      # 單位 1 mA
ADDR_PRESENT_POSITION = (132, 4)
ADDR_PRESENT_INPUT_VOLTAGE = (144, 2)  # 單位 0.1 V
ADDR_PRESENT_TEMPERATURE = (146, 1)    # 單位 1 °C

EXPECTED_MODEL = 1200
MAX_SAFE_VOLTAGE = 6.0     # XL330 額定 5 V,超過 6.0 V 立刻停止
MAX_SAFE_TEMP = 60         # °C,超過就不做轉動測試

# ── 轉動測試參數 ──
MOVE_STEPS = 200           # 約 3 mm (依叉車機構估計)
MOVE_GOAL_PWM = 300        # 約 34% (PWM 上限 885)
MOVE_PROFILE_VELOCITY = 50 # 50 * 0.229 = 11.5 rpm
ARRIVE_TOLERANCE = 10      # 步
MOVE_TIMEOUT_S = 3.0       # 超過就視為卡住,立刻 torque off
HOLD_S = 1.0


class Bus:
    def __init__(self, servo_id):
        self.id = servo_id
        self.port = PortHandler(PORT_NAME)
        self.pkt = GPIOPacketHandler()

    def open(self):
        initialize_GPIO()
        if not self.port.openPort():
            raise RuntimeError(f"無法開啟 {PORT_NAME}")
        if not self.port.setBaudRate(BAUDRATE):
            raise RuntimeError(f"無法設定 baud rate {BAUDRATE}")

    def close(self):
        self.port.closePort()
        close_GPIO()

    def read(self, addr, signed=False):
        address, size = addr
        fn = {1: self.pkt.read1ByteTxRx, 2: self.pkt.read2ByteTxRx,
              4: self.pkt.read4ByteTxRx}[size]
        value, result, error = fn(self.port, self.id, address)
        if result != COMM_SUCCESS:
            raise RuntimeError(f"讀取位址 {address} 失敗: {self.pkt.getTxRxResult(result)}")
        if error != 0:
            print(f"  [警告] 位址 {address} 回傳錯誤旗標: {self.pkt.getRxPacketError(error)}")
        if signed:
            bits = size * 8
            if value >= 1 << (bits - 1):
                value -= 1 << bits
        return value

    def write(self, addr, value):
        address, size = addr
        fn = {1: self.pkt.write1ByteTxRx, 2: self.pkt.write2ByteTxRx,
              4: self.pkt.write4ByteTxRx}[size]
        if value < 0:
            value += 1 << (size * 8)
        result, error = fn(self.port, self.id, address, value)
        if result != COMM_SUCCESS:
            raise RuntimeError(f"寫入位址 {address} 失敗: {self.pkt.getTxRxResult(result)}")
        if error != 0:
            raise RuntimeError(f"寫入位址 {address} 錯誤: {self.pkt.getRxPacketError(error)}")


def read_status(bus):
    s = {
        "model": bus.read(ADDR_MODEL_NUMBER),
        "firmware": bus.read(ADDR_FIRMWARE_VERSION),
        "voltage": bus.read(ADDR_PRESENT_INPUT_VOLTAGE) / 10.0,
        "temperature": bus.read(ADDR_PRESENT_TEMPERATURE),
        "hw_error": bus.read(ADDR_HARDWARE_ERROR_STATUS),
        "mode": bus.read(ADDR_OPERATING_MODE),
        "torque": bus.read(ADDR_TORQUE_ENABLE),
        "pwm_limit": bus.read(ADDR_PWM_LIMIT),
        "position": bus.read(ADDR_PRESENT_POSITION, signed=True),
    }
    print(f"  Model Number          : {s['model']}"
          f"  ({'XL330-M288 OK' if s['model'] == EXPECTED_MODEL else '不是 1200!'})")
    print(f"  Firmware Version      : {s['firmware']}")
    print(f"  Present Input Voltage : {s['voltage']:.1f} V")
    print(f"  Present Temperature   : {s['temperature']} °C")
    print(f"  Hardware Error Status : {s['hw_error']} (0b{s['hw_error']:08b})")
    print(f"  Operating Mode        : {s['mode']}")
    print(f"  Torque Enable         : {s['torque']}")
    print(f"  PWM Limit             : {s['pwm_limit']}")
    print(f"  Present Position      : {s['position']}")
    return s


def safety_problems(s, max_voltage=MAX_SAFE_VOLTAGE):
    problems = []
    if s["voltage"] > max_voltage:
        problems.append(f"電壓 {s['voltage']:.1f} V > {max_voltage} V,請立刻拔電!")
    if s["model"] != EXPECTED_MODEL:
        problems.append(f"型號 {s['model']} 不是 XL330-M288 ({EXPECTED_MODEL})")
    if s["hw_error"] != 0:
        problems.append(f"Hardware Error Status = {s['hw_error']}")
    if s["temperature"] > MAX_SAFE_TEMP:
        problems.append(f"溫度 {s['temperature']} °C 過高")
    return problems


def move_and_wait(bus, goal):
    bus.write(ADDR_GOAL_POSITION, goal)
    t0 = time.time()
    while True:
        pos = bus.read(ADDR_PRESENT_POSITION, signed=True)
        cur = bus.read(ADDR_PRESENT_CURRENT, signed=True)
        pwm = bus.read(ADDR_PRESENT_PWM, signed=True)
        print(f"    goal={goal} pos={pos} current={cur} mA pwm={pwm}")
        if abs(goal - pos) <= ARRIVE_TOLERANCE:
            return pos
        if time.time() - t0 > MOVE_TIMEOUT_S:
            raise RuntimeError(f"{MOVE_TIMEOUT_S} 秒內沒到位 (pos={pos}),可能卡住")
        time.sleep(0.05)


def do_move(bus):
    print("[1] torque off")
    bus.write(ADDR_TORQUE_ENABLE, 0)
    print("[2] Operating Mode = 4 (Extended Position)")
    bus.write(ADDR_OPERATING_MODE, 4)
    print(f"[3] Goal PWM = {MOVE_GOAL_PWM}, Profile Velocity = {MOVE_PROFILE_VELOCITY}")
    bus.write(ADDR_GOAL_PWM, MOVE_GOAL_PWM)
    bus.write(ADDR_PROFILE_VELOCITY, MOVE_PROFILE_VELOCITY)

    base = bus.read(ADDR_PRESENT_POSITION, signed=True)
    print(f"[4] 起始位置 = {base}")
    # 先把目標設成目前位置,torque on 時才不會跳到舊的 Goal Position
    bus.write(ADDR_GOAL_POSITION, base)
    print("[5] torque on")
    bus.write(ADDR_TORQUE_ENABLE, 1)

    print(f"[6] 移動 +{MOVE_STEPS} 步 → {base + MOVE_STEPS}")
    move_and_wait(bus, base + MOVE_STEPS)
    print(f"[7] 停 {HOLD_S} 秒")
    time.sleep(HOLD_S)
    print(f"[8] 回原位 → {base}")
    final = move_and_wait(bus, base)
    print(f"  完成。起始 {base},結束 {final},誤差 {final - base} 步")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, required=True)
    ap.add_argument("action", choices=["read", "move"])
    ap.add_argument("--yes", action="store_true", help="move 模式必須加,確認叉子安全")
    ap.add_argument("--max-voltage", type=float, default=MAX_SAFE_VOLTAGE,
                    help="電壓上限 (V),預設 6.0;使用者明確同意才放寬")
    args = ap.parse_args()

    if args.action == "move" and not args.yes:
        sys.exit("move 會讓馬達轉動,請加 --yes 確認。")

    bus = Bus(args.id)
    bus.open()
    exit_code = 0
    try:
        print(f"=== ID {args.id} @ {BAUDRATE} bps, {PORT_NAME} ===")
        status = read_status(bus)
        problems = safety_problems(status, args.max_voltage)
        for p in problems:
            print(f"  [!!] {p}")
        if status["voltage"] > args.max_voltage:
            exit_code = 2
        elif args.action == "move":
            if problems:
                print("有安全問題,不做轉動測試。")
                exit_code = 1
            else:
                do_move(bus)
    except KeyboardInterrupt:
        print("\n使用者中斷")
        exit_code = 130
    except Exception as e:
        print(f"[錯誤] {e}")
        exit_code = 1
    finally:
        if args.action == "move":
            try:
                bus.write(ADDR_TORQUE_ENABLE, 0)
                print("torque off")
            except Exception as e:
                print(f"[!!] torque off 失敗: {e} ── 請直接關電源!")
        bus.close()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
