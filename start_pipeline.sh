#!/usr/bin/env bash
# start_pipeline.sh - start the go-to-tag pipeline in the background.
# Logs: ~/pipeline_logs/<time>/NN_name.log   (~/pipeline_logs/latest points at the newest run)
# Stop: ~/forklift/stop_pipeline.sh
set -u

LOG_ROOT=~/pipeline_logs
RUN_DIR=$LOG_ROOT/$(date +%Y%m%d_%H%M%S)
mkdir -p "$RUN_DIR"
ln -sfn "$RUN_DIR" "$LOG_ROOT/latest"

# Refuse to start a second copy of anything.
PATTERNS=("ros2 launch mbot_bringup" "ros2 launch mbot_navigation" "mbot_nav/navigation_node"
          "mbot_nav/controller_node" "ros2 launch mbot_vision apriltag")
for p in "${PATTERNS[@]}"; do
    if pgrep -f "$p" > /dev/null; then
        echo "[start] already running: '$p'. Run stop_pipeline.sh first."
        exit 1
    fi
done

WS=~/mbot_ws/install/setup.bash
LABS=~/mbot_ros_labs/install/setup.bash

# run NAME WORKSPACE_SETUP COMMAND...  -> own process group, so stop can kill the whole tree
run() {
    local name=$1 setup=$2; shift 2
    setsid bash -c "source /opt/ros/jazzy/setup.bash && source $setup && exec $*" \
        > "$RUN_DIR/$name.log" 2>&1 < /dev/null &
    echo "$name $!" >> "$RUN_DIR/pids.txt"
    echo "[start] $name (pid $!)"
}

run 1_bringup    "$WS"   ros2 launch mbot_bringup mbot_bringup.launch.py
sleep 5
run 2_slam       "$WS"   ros2 launch mbot_navigation slam_toolbox_online_async_launch.py
sleep 5
run 3_navigation "$LABS" ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf
sleep 2
run 4_controller "$LABS" ros2 run mbot_nav controller_node --ros-args -p use_localization:=true \
                         -p max_linear_vel:=0.2 -p max_angular_vel:=0.785
sleep 2
run 5_apriltag   "$WS"   ros2 launch mbot_vision apriltag.launch.py

echo "[start] done. Logs in $RUN_DIR"
