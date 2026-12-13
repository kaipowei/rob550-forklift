#!/bin/bash
# build_v1.sh - build the ROS simulator workspace (laptop, ROS 2 Jazzy).
#
# Creates ~/rob550_sim_ws/src with symlinks to the REAL robot packages and the simulator,
# then builds. Change the paths below if your folders are elsewhere (teammates: edit these 3).
#
#   bash build_v1.sh
#   source ~/rob550_sim_ws/install/setup.bash
set -e
ROS2_WS=${ROS2_WS:-$HOME/GRAD/1st_Sem/ROB550/Botlab/code/mbot_ros2_ws}                  # mbot_interfaces, mbot_description
LABS=${LABS:-$HOME/GRAD/1st_Sem/ROB550/Botlab/code/mbot_ros_labs/mbot_ros_labs}         # mbot_nav (planner, controller)
SIM=$(cd "$(dirname "$0")" && pwd)/rob550_sim
WS=${WS:-$HOME/rob550_sim_ws}

mkdir -p "$WS/src"
ln -sfn "$ROS2_WS/mbot_interfaces" "$WS/src/mbot_interfaces"
ln -sfn "$ROS2_WS/mbot_description" "$WS/src/mbot_description"
ln -sfn "$LABS/mbot_nav" "$WS/src/mbot_nav"
ln -sfn "$SIM" "$WS/src/rob550_sim"

source /opt/ros/jazzy/setup.bash
cd "$WS"
# ROS Jazzy needs the system Python 3.12; force it in case another python3 (uv, conda) is first in PATH
PATH=/usr/bin:$PATH colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
echo "done. Now: source $WS/install/setup.bash"
