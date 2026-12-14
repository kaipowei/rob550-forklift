#!/usr/bin/env bash
# run_v1.sh - MuJoCo sim + the real MCL (localization_node) + the real A* (navigation_node).
#
#   bash run_v1.sh                 # 3D window; then type commands in the same terminal (see below)
#   bash run_v1.sh demo            # 3D window + the whole Event 3 run by itself (event3_run_v5.py)
#   bash run_v1.sh demo --pairs 7  # extra arguments go to event3_run_v5.py
#   VIDEO=out.mp4 HEADLESS=1 bash run_v1.sh demo      # no window, record a video
#
# Env: LAYOUT (default maps/event3_layout_v5.yaml), NOISE (1.0; 0 = perfect), START="x y yaw_deg",
#      VIDEO=file.mp4, HEADLESS=1
# The ROS traffic stays on this laptop (ROS_DOMAIN_ID 77, localhost only): a real robot never hears it.
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
LAYOUT=${LAYOUT:-$REPO/maps/event3_layout_v5.yaml}
VENV=$HOME/.venvs/rob550_mujoco
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MUJOCO_GL=${MUJOCO_GL:-egl}
source /opt/ros/jazzy/setup.bash
source "$HOME/rob550_mj_ws/install/setup.bash" || { echo "run setup_v1.sh first"; exit 1; }
PY=$VENV/bin/python
LOGS=$HOME/pipeline_logs/mj_$(date +%Y%m%d_%H%M%S)
mkdir -p "$LOGS"

if pgrep -f "mj_sim_v1.py" > /dev/null; then echo "a sim is already running (pkill -f mj_sim_v1.py)"; exit 1; fi

PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
    sleep 2
    for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
    echo; echo "---- sim result ----"; grep -E "WALL|wall contacts|STACKED|moved|video:|Error|Traceback" "$LOGS/sim.log" | tail -20
    echo "logs: $LOGS"
}
trap cleanup EXIT
start() { local log=$1; shift; setsid "$@" > "$LOGS/$log" 2>&1 < /dev/null & PIDS+=($!); }

ARGS=("$LAYOUT" --noise "${NOISE:-1.0}")
[ "${HEADLESS:-0}" = 1 ] && ARGS+=(--headless)
[ -n "${VIDEO:-}" ] && ARGS+=(--video "$(realpath -m "$VIDEO")")
start sim.log "$PY" "$HERE/mj_sim_v1.py" "${ARGS[@]}"
start localization.log ros2 run mbot_slam localization_node --ros-args -p publish_tf:=true
start navigation.log ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf -r /map:=/map_plan
sleep 4
pgrep -f "mj_sim_v1.py" > /dev/null || { echo "sim did not start:"; tail -20 "$LOGS/sim.log"; exit 1; }
# shellcheck disable=SC2086
"$PY" "$REPO/goto_test_v2.py" init ${START:-0 0 0}

if [ "${1:-}" = demo ]; then
    shift
    echo | "$PY" "$HERE/run_in_sim_v1.py" "$REPO/event3_run_v5.py" "$LAYOUT" "$@"
    sleep 2
else
    cat <<EOF

sim is running. In this shell you can now type, for example:
  sim ../../event3_run_v5.py ../../maps/event3_layout_v5.yaml
  sim ../../goto_test_v2.py go 0.3 0.3 90
  sim ../../stack_test_v10_1.py pick 3
  exit                      (stops everything)
EOF
    export PY HERE
    sim() { "$PY" "$HERE/run_in_sim_v1.py" "$@"; }
    export -f sim
    (cd "$HERE" && bash --norc -i)
fi
