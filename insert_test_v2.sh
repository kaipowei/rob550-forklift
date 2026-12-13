#!/usr/bin/env bash
# insert_test_v2.sh - (v2: set +u around ROS setup) from far away: go_to_tag -> lateral fix -> insert. Pipeline must already run
# (started with start_pipeline.sh, it reads the controller/navigation logs).
#
#   ./insert_test_v2.sh TAG [D] [COMP]      e.g.  ./insert_test_v2.sh 3 0.086
#     D    final distance tag face -> robot center, m (default 0.086)
#     COMP RTR stops ~2 cm short, so the goal is sent at D-COMP (default 0.02)
#
# Asks for Enter once, then runs alone. Ctrl+C stops the controller (and sends a zero /cmd_vel).
# After a Ctrl+C, restart the controller by hand (see the message it prints).
set -u
TAG=${1:?usage: ./insert_test_v2.sh TAG [D] [COMP]}
D=${2:-0.086}
COMP=${3:-0.02}
H=~/forklift/insert_helpers_v1.py
L=~/pipeline_logs/latest
OUT=$L/insert_$(date +%H%M%S)
STEP_T=0

set +u   # ROS setup scripts use unset variables
source /opt/ros/jazzy/setup.bash
source ~/mbot_ws/install/setup.bash
set -u

stop_robot() {
    pkill -INT -f "lib/mbot_nav/controller_node"
    python3 -c "
import rclpy, time
from geometry_msgs.msg import Twist
rclpy.init(); n = rclpy.create_node('ins_stop'); p = n.create_publisher(Twist, '/cmd_vel', 10)
t0 = time.time()
while time.time() - t0 < 0.5: p.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.05)
" 2>/dev/null
    echo "controller stopped. Restart it with:"
    echo "  source ~/mbot_ros_labs/install/setup.bash && ros2 run mbot_nav controller_node --ros-args -p use_localization:=true -p max_linear_vel:=0.2 -p max_angular_vel:=0.785"
}
cleanup() { kill $(jobs -p) 2>/dev/null; }
on_abort() { echo; echo "[abort] stopping robot"; stop_robot; cleanup; exit 130; }
trap on_abort INT TERM
trap cleanup EXIT

fail() { echo "[stop] $*"; stop_robot; exit 1; }
now() { date +%s.%N; }
elapsed() { python3 -c "print(f'{$(now) - $STEP_T:.1f}')"; }
counts() { echo "$(grep -c 'Plan complete' $L/4_controller.log) $(grep -c 'Received' $L/4_controller.log) $(grep -c 'Received goal' $L/3_navigation.log)"; }
pose() { tail -1 $OUT/run.csv | cut -d, -f2,3 | tr , ' '; }

# wait_run P0 R0 G0 GX GY YAW MAX_DIST_CM MAX_LAT_CM : until "Plan complete", stop on any error
wait_run() {
    local P0=$1 R0=$2 G0=$3 GX=$4 GY=$5 YAW=$6 MAXD=$7 MAXLAT=$8 i x y d lat
    for i in $(seq 6); do sleep 0.5; [ $(grep -c "Received goal" $L/3_navigation.log) -gt $G0 ] && break; done
    [ $(grep -c "Received goal" $L/3_navigation.log) -gt $G0 ] || fail "navigation did not receive the goal"
    for i in $(seq 80); do
        sleep 0.5
        read x y <<< "$(pose)"; [ -z "$x" ] && continue
        read d lat <<< $(python3 -c "import math;dx,dy=$GX-$x,$GY-$y;print(math.hypot(dx,dy)*100,(-dx*math.sin($YAW)+dy*math.cos($YAW))*100)")
        python3 -c "import sys;sys.exit(0 if $d > $MAXD or abs($lat) > $MAXLAT else 1)" && fail "off course (d $d cm, lateral $lat cm)"
        [ $i -eq 6 ] && [ $(grep -c Received $L/4_controller.log) -eq $R0 ] && fail "controller got no path"
        if [ $(grep -c "Plan complete" $L/4_controller.log) -gt $P0 ]; then
            sleep 1.5
            local n=$(( $(grep -c Received $L/4_controller.log) - R0 ))
            [ $n -eq 1 ] || echo "  [warn] controller received $n paths"
            return 0
        fi
    done
    fail "timeout (40 s)"
}
# step_line NAME : one line with tag angle / lateral / distance / time
step_line() {
    local r; r=$(python3 $H tag $TAG 10)
    if [ "$r" = "not_visible" ]; then
        printf "%-14s tag not visible                                 %5s s\n" "$1" "$(elapsed)"
    else
        read a lat dd <<< "$r"
        printf "%-14s angle %6.1f deg  lateral %6.1f cm  D %5.1f cm  %5s s\n" "$1" $a $lat $dd "$(elapsed)"
    fi
}

# --- checks ---
for p in "lib/mbot_nav/navigation_node" "lib/mbot_nav/controller_node" "slam_toolbox" "apriltag_node"; do
    pgrep -f "$p" > /dev/null || { echo "not running: $p  (start the pipeline first)"; exit 1; }
done
[ -f $L/4_controller.log ] && [ -f $L/3_navigation.log ] || { echo "no logs in $L: start the pipeline with start_pipeline.sh"; exit 1; }
mkdir -p $OUT
setsid python3 -u ~/forklift/record_run_v1.py $OUT/run.csv > /dev/null 2>&1 < /dev/null &
REC=$!
trap 'kill $(jobs -p) 2>/dev/null; kill -INT $REC 2>/dev/null' EXIT

STEP_T=$(now)
step_line "0 start"
echo "tag $TAG, final d = $D m (goal sent at d = $(python3 -c "print($D-$COMP)") m). Logs: $OUT"
read -p "Enter = run all steps (Ctrl+C = stop) " _

# --- 1. go_to_tag (40 cm) ---
STEP_T=$(now)
read P0 R0 G0 <<< $(counts)
cd ~/forklift
echo | python3 -u go_to_tag_v1.py $TAG > $OUT/go_to_tag.log 2>&1 &
for i in $(seq 30); do sleep 0.5; grep -q "^goal" $OUT/go_to_tag.log && break; grep -q "error" $OUT/go_to_tag.log && break; done
grep -q "^goal" $OUT/go_to_tag.log || fail "go_to_tag: $(tail -1 $OUT/go_to_tag.log)"
read GX GY YAWD DIST <<< $(grep "^goal" $OUT/go_to_tag.log | sed 's/goal *(\([-0-9.]*\), \([-0-9.]*\)) \([-0-9]*\) deg, \([0-9]*\) cm away/\1 \2 \3 \4/')
wait_run $P0 $R0 $G0 $GX $GY $(python3 -c "import math;print(math.radians($YAWD))") $((DIST + 15)) 1000
step_line "1 go_to_tag"

# --- 2a. lateral fix on the tag normal ---
STEP_T=$(now)
python3 $H goals $TAG $D $COMP $OUT > /dev/null || fail "could not compute goals"
read GX GY YAW <<< $(python3 -c "import json;g=json.load(open('$OUT/lateral.json'));print(g['x'],g['y'],g['yaw'])")
read P0 R0 G0 <<< $(counts)
python3 $H send $OUT/lateral.json || fail "send failed"
wait_run $P0 $R0 $G0 $GX $GY $YAW 15 1000
step_line "2a lateral fix"

# --- 2b. insert ---
STEP_T=$(now)
python3 $H latlog $OUT/insert.json $OUT/insert_lateral.csv > /dev/null 2>&1 &
read GX GY YAW <<< $(python3 -c "import json;g=json.load(open('$OUT/insert.json'));print(g['x'],g['y'],g['yaw'])")
read P0 R0 G0 <<< $(counts)
python3 $H send $OUT/insert.json || fail "send failed"
wait_run $P0 $R0 $G0 $GX $GY $YAW 50 4
read dd lat ye <<< $(python3 $H final $OUT/insert.json $D $COMP)
printf "%-14s map: yaw err %4.1f deg  lateral %6.1f cm  d %5.3f m   %5s s\n" "2b insert" $ye $lat $dd "$(elapsed)"
echo "done. Logs: $OUT"
