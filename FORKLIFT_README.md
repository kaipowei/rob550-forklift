# MBot Forklift: User Guide

Driver: `forklift_v4.py` (current version).

## 1. Hardware

- One Dynamixel **XL330-M288-T** servo, ID 1, on `/dev/ttyAMA0` (Pi 5 UART, course `mbot_servo_lib` board).
- The servo turns a pinion (14 teeth, module 1.5, about 66 mm of fork travel per turn) that drives a rack on the fork carriage.
- The servo runs in **Extended Position Mode** (mode 4, multi-turn). In this mode the servo has **no position limits**, so the code keeps the fork between the calibrated top and bottom points.
- Direction: the motor position value goes **up** when the fork goes **down**.

## 2. Files

| File | What it is |
|---|---|
| `forklift_v4.py` | Driver: `Forklift` class and command line tool |
| `forklift_cal.json` | Top and bottom motor positions. Made by `calibrate`. Only valid until the next power loss. |
| `forklift_heights.json` | The 4 taught heights, in mm above the bottom point. Made by `teach`. Kept after power loss. |
| `forklift_v1.py` to `forklift_v3.py`, `test_*.py` | Older versions and tests. Keep them so we can go back. |

The driver needs the course servo library (`mbot_servo_lib`, see the course "mbot_servo_lib Guide"). It must run **on the robot**.

## 3. Heights

All heights are **mm above the bottom point**. The bottom point is the fork **touching the floor**.

| Name | Meaning | How it is set |
|---|---|---|
| `bottom` | Fork touching the floor (0 mm) | `calibrate` |
| `insert` | Fork slides into the box slot | `teach` |
| `carry` | Box lifted a little to drive | `teach` |
| `stack` | Box bottom higher than the box below | `teach` |
| `release` | Upper box sits on the lower box, fork is free in the slot | `teach` |
| `top` | Highest point | `calibrate` |

Box (from CAD): 100 x 100 x 120 mm (height). Two slots, each 35 mm wide and 10 mm tall, 5 to 15 mm above the box bottom, centers 45 mm apart. Note: when the fork is high, the box may block the lidar. When the fork is low, the box may block the camera.

## 4. Every power-up: calibrate

The servo loses its position when power is cut, so do this **after every power-up**:

```bash
cd ~/forklift
python3 forklift_v4.py calibrate
```

1. Torque turns off. Pull the fork by hand to the **top** point, press Enter.
2. Pull the fork down until it **touches the floor**, press Enter.

Always use the same bottom point (fork on the floor). If the bottom point moves, all taught heights move too.

After calibrate the servo LED is on. The LED turns off on power loss, and then the driver refuses to move until you calibrate again.

## 5. Once: teach the 4 heights

Do this once, or when you want to change a height. Calibrate first.

```bash
python3 forklift_v4.py teach
```

For `insert`, `carry`, `stack`, `release` in order: pull the fork by hand to the height and press Enter. Type `s` and Enter to skip one and keep its old value. Each height is saved right away. A box next to the fork helps.

## 6. Command line

```bash
python3 forklift_v4.py move carry --speed 30   # go to a named height, speed in mm/s (5 to 110)
python3 forklift_v4.py move 50                 # go to 50 mm above the bottom point
python3 forklift_v4.py status                  # current height and saved heights
python3 forklift_v4.py off                     # torque off: the fork can drop!
```

After `move`, torque **stays on** so a box will not drop. Run `off` to release it.

## 7. Use it in task code

Put your script in the same folder as `forklift_v4.py`:

```python
from forklift_v4 import Forklift

fork = Forklift()                       # opens the port and checks the servo
fork.move_to("insert")                  # blocks until the fork arrives
fork.move_to("carry", speed_mm_s=30)
print(fork.height_mm())
fork.close()                            # torque stays on
# fork.close(torque_off=True)           # torque off when done
```

`move_to` raises `RuntimeError` if the forklift is not calibrated, or if the fork does not arrive in time (stuck). Catch it in task code.

## 8. Copy files to the robot

Run this on **your laptop**, not on the robot (replace the address with your robot's):

```bash
scp forklift_v4.py mbot@<robot-ip>:~/forklift/
```

## 9. Troubleshooting

| Problem | What to do |
|---|---|
| `not calibrated since power-up` | Run `calibrate`. |
| `read 0 failed: Incorrect status packet` | Another program may be using the servo port. Check with `ps aux \| grep -E "forklift\|test_"` and close it. |
| `stuck: did not reach ...` | Something blocks the fork, or the gears slipped. Check the rack and pinion, then calibrate again. |
| `Hardware error` or `unsafe` | Use the `reboot.py` script in `mbot_servo_lib/tests`, or unplug and replug the servo. |
| Fork stops at the wrong height | The bottom point changed. Calibrate with the fork on the floor, or teach again. |
