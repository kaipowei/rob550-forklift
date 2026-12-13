#!/usr/bin/env bash
# restart_pipeline_v1.sh - fast stop + start of the pipeline (same nodes as start_pipeline.sh).
# Stops controller and navigation first, then everything else at the same time.
# Does not wait for readiness: insert_test_v3.py waits for TF / tag / navigation itself.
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
echo "[restart] stopped"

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
run 2_slam       "$WS"   ros2 launch mbot_navigation slam_toolbox_online_async_launch.py
run 5_apriltag   "$WS"   ros2 launch mbot_vision apriltag.launch.py
sleep 2
run 3_navigation "$LABS" ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf
run 4_controller "$LABS" ros2 run mbot_nav controller_node --ros-args -p use_localization:=true \
                         -p max_linear_vel:=0.2 -p max_angular_vel:=0.785
echo "[restart] started, logs in $RUN_DIR"
