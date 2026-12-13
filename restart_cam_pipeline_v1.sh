#!/usr/bin/env bash
# restart_cam_pipeline_v1.sh - camera-only pipeline for stack_test_v1.py (no SLAM, no map).
# Same as restart_pipeline_v1.sh, but:
#   - no slam_toolbox, no navigation_node
#   - controller_node runs in ODOMETRY mode (use_localization:=false, reads /odom)
#   - max_linear_vel 0.1 (slower for inserting)
# Stops everything from both pipelines first. Does not wait for readiness:
# stack_test_v1.py waits for /odom, tag and controller itself.
# Logs: ~/pipeline_logs/<time>/   (~/pipeline_logs/latest = newest)

CTRL=("mbot_nav/controller_node" "mbot_nav/navigation_node")
REST=("ros2 launch mbot_vision apriltag" "apriltag_ros/apriltag_node" "image_proc/rectify_node"
      "camera_ros/camera_node" "ros2 launch mbot_navigation slam_toolbox" "async_slam_toolbox_node"
      "ros2 launch mbot_bringup" "robot_state_publisher --ros-args" "joint_state_publisher --ros-args"
      "sllidar_ros2/sllidar_node")

any_running() { for p in "$@"; do pgrep -f "$p" > /dev/null && return 0; done; return 1; }

# --- stop ---
for p in "${CTRL[@]}"; do pkill -INT -f "$p"; done
for _ in $(seq 20); do any_running "${CTRL[@]}" || break; sleep 0.1; done
for p in "${CTRL[@]}"; do pkill -KILL -f "$p" 2>/dev/null; done
for p in "${REST[@]}"; do pkill -INT -f "$p"; done
for _ in $(seq 30); do any_running "${REST[@]}" || break; sleep 0.1; done
for p in "${REST[@]}"; do pkill -KILL -f "$p" 2>/dev/null; done
echo "[restart_cam] stopped"

# --- start ---
RUN_DIR=~/pipeline_logs/$(date +%Y%m%d_%H%M%S)
mkdir -p "$RUN_DIR"; ln -sfn "$RUN_DIR" ~/pipeline_logs/latest
WS=~/mbot_ws/install/setup.bash
LABS=~/mbot_ros_labs/install/setup.bash
run() {
    local name=$1 setup=$2; shift 2
    setsid bash -c "source /opt/ros/jazzy/setup.bash && source $setup && exec $*" \
        > "$RUN_DIR/$name.log" 2>&1 < /dev/null &
}
run 1_bringup    "$WS"   ros2 launch mbot_bringup mbot_bringup.launch.py
sleep 2
run 5_apriltag   "$WS"   ros2 launch mbot_vision apriltag.launch.py
sleep 2
run 4_controller "$LABS" ros2 run mbot_nav controller_node --ros-args -p use_localization:=false \
                         -p max_linear_vel:=0.1 -p max_angular_vel:=0.785
echo "[restart_cam] started (bringup, apriltag, controller in odom mode), logs in $RUN_DIR"
