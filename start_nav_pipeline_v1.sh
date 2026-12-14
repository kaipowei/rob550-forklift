#!/usr/bin/env bash
# start_nav_pipeline_v1.sh - background nodes for goto_test (MCL + A*, NO controller).
#
#   ~/forklift/start_nav_pipeline_v1.sh ~/forklift/maps/event3_slam_v1                                  # our MCL
#   LOC_WS=~/atman_ws/install/setup.bash ~/forklift/start_nav_pipeline_v1.sh ~/forklift/maps/event3_slam_v1  # Atman's MCL
#   TAGS=1 ...                                     # also start apriltag (needed by event3_run_v1.py on the robot)
#
# Needs next to the base name (in git: maps/; the plan map is made on the laptop by sim/layout_v1.py):
#   <base>.yaml       SLAM map (map_saver_cli)        -> /map       -> localization_node (MCL)
#   <base>_plan.yaml  SLAM map + crates              -> /map_plan  -> navigation_node (A*)
# Nodes: bringup, 2 map_servers + lifecycle manager, localization_node (publish_tf), navigation_node
# (pose_source tf, listens to /map_plan). No controller_node: goto_test drives /cmd_vel itself.
# Stop: ~/forklift/stop_nav_pipeline_v1.sh
# Logs: ~/pipeline_logs/<time>/NN_name.log (~/pipeline_logs/latest points at the newest run)
set -u
BASE=${1:?usage: start_nav_pipeline_v1.sh <map base, e.g. ~/maps/event3_slam_v1>}
for f in "$BASE.yaml" "${BASE}_plan.yaml"; do
    [ -f "$f" ] || { echo "[start_nav] missing $f"; exit 1; }
done

LOG_ROOT=~/pipeline_logs
RUN_DIR=$LOG_ROOT/$(date +%Y%m%d_%H%M%S)
mkdir -p "$RUN_DIR"
ln -sfn "$RUN_DIR" "$LOG_ROOT/latest"

PATTERNS=("ros2 launch mbot_bringup" "mbot_nav/navigation_node" "mbot_nav/controller_node"
          "mbot_slam/localization_node" "nav2_map_server/map_server" "async_slam_toolbox_node")
for p in "${PATTERNS[@]}"; do
    if pgrep -f "$p" > /dev/null; then
        echo "[start_nav] already running: '$p'. Run stop_nav_pipeline_v1.sh (or stop_pipeline.sh) first."
        exit 1
    fi
done

WS=~/mbot_ws/install/setup.bash
LABS=~/mbot_ros_labs/install/setup.bash
# MCL workspace: default ours; LOC_WS=~/atman_ws/install/setup.bash uses Atman's localization_node
# (branch atman, built alone, see README "Atman's MCL")
LOC=${LOC_WS:-$LABS}
[ -f "${LOC/#\~/$HOME}" ] || { echo "[start_nav] missing $LOC"; exit 1; }
echo "[start_nav] MCL from $LOC"

run() {   # run NAME WORKSPACE_SETUP COMMAND...  (own process group)
    local name=$1 setup=$2; shift 2
    setsid bash -c "source /opt/ros/jazzy/setup.bash && source $setup && exec $*" \
        > "$RUN_DIR/$name.log" 2>&1 < /dev/null &
    echo "$name $!" >> "$RUN_DIR/pids.txt"
    echo "[start_nav] $name (pid $!)"
}

run 1_bringup     "$WS"   ros2 launch mbot_bringup mbot_bringup.launch.py
sleep 5
run 2_map         "$WS"   ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$BASE.yaml
run 3_map_plan    "$WS"   ros2 run nav2_map_server map_server --ros-args -r __node:=map_server_plan \
                          -r map:=map_plan -p yaml_filename:=${BASE}_plan.yaml
sleep 1
run 4_lifecycle   "$WS"   ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
                          -r __node:=lifecycle_manager_maps -p autostart:=true \
                          -p "node_names:=[map_server,map_server_plan]"
sleep 2
run 5_localization "$LOC" ros2 run mbot_slam localization_node --ros-args -p publish_tf:=true
run 6_navigation  "$LABS" ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf -r /map:=/map_plan

if [ "${TAGS:-0}" = 1 ]; then
    run 7_apriltag "$WS" ros2 launch mbot_vision apriltag.launch.py
fi

echo "[start_nav] done. Logs in $RUN_DIR"
echo "[start_nav] next: set the start pose:  python3 ~/forklift/goto_test_v1.py init X Y YAW_DEG"
