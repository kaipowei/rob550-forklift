#!/usr/bin/env bash
# stop_nav_pipeline_v1.sh - stop what start_nav_pipeline_v1.sh started (and any manual copies of the same nodes).
set -u
stop() {   # stop LABEL PATTERN : SIGINT, wait up to 5 s, then SIGTERM, then SIGKILL
    local label=$1 pat=$2
    if ! pgrep -f "$pat" > /dev/null; then echo "[stop_nav] $label: not running"; return; fi
    pkill -INT -f "$pat"
    for _ in $(seq 10); do
        pgrep -f "$pat" > /dev/null || { echo "[stop_nav] $label: stopped"; return; }
        sleep 0.5
    done
    pkill -TERM -f "$pat"; sleep 1
    pkill -KILL -f "$pat" 2>/dev/null
    echo "[stop_nav] $label: forced"
}
stop navigation   "mbot_nav/navigation_node"
stop apriltag     "ros2 launch mbot_vision apriltag"
stop apriltag_children "apriltag_ros/apriltag_node|image_proc/rectify_node|camera_ros/camera_node"
stop localization "mbot_slam/localization_node"
stop lifecycle    "nav2_lifecycle_manager/lifecycle_manager"
stop map_servers  "nav2_map_server/map_server"
stop bringup      "ros2 launch mbot_bringup"
