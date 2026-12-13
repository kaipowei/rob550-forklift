#!/usr/bin/env bash
# stop_pipeline.sh - stop the pipeline. Controller and navigation go first,
# so no old path is sent again while the rest shuts down.
# Matches by command line, so it also stops nodes started by hand in a terminal.
set -u

# stop LABEL PATTERN : Ctrl+C (SIGINT), wait up to 5 s, then SIGTERM, then SIGKILL
stop() {
    local label=$1 pat=$2
    if ! pgrep -f "$pat" > /dev/null; then
        echo "[stop] $label: not running"
        return
    fi
    pkill -INT -f "$pat"
    for _ in $(seq 10); do
        pgrep -f "$pat" > /dev/null || { echo "[stop] $label: stopped"; return; }
        sleep 0.5
    done
    pkill -TERM -f "$pat"; sleep 1
    pkill -KILL -f "$pat" 2>/dev/null
    echo "[stop] $label: forced"
}

stop controller "mbot_nav/controller_node"
stop navigation "mbot_nav/navigation_node"
stop apriltag   "ros2 launch mbot_vision apriltag"
stop apriltag_children "apriltag_ros/apriltag_node|image_proc/rectify_node|camera_ros/camera_node"
stop slam       "ros2 launch mbot_navigation slam_toolbox"
stop slam_node  "async_slam_toolbox_node"
stop bringup    "ros2 launch mbot_bringup"
stop bringup_children "robot_state_publisher --ros-args|joint_state_publisher --ros-args|sllidar_ros2/sllidar_node"
echo "[stop] done (micro-ROS agent service and foxglove are left running)"
