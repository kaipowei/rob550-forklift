#!/usr/bin/env bash
# setup_v1.sh - one time setup of the MuJoCo sim on a laptop with Ubuntu 24.04 + ROS 2 Jazzy.
# Makes: a python venv with MuJoCo (~/.venvs/rob550_mujoco) and a ROS workspace (~/rob550_mj_ws)
# with the COMMITTED version of mbot_nav and mbot_slam (uncommitted edits are not used).
#   bash setup_v1.sh            (teammates: LABS=... ROS2_WS=... bash setup_v1.sh)
set -e
ROS2_WS=${ROS2_WS:-$HOME/GRAD/1st_Sem/ROB550/Botlab/code/mbot_ros2_ws}           # mbot_interfaces
LABS=${LABS:-$HOME/GRAD/1st_Sem/ROB550/Botlab/code/mbot_ros_labs/mbot_ros_labs}  # git repo with mbot_nav, mbot_slam
WS=$HOME/rob550_mj_ws
VENV=$HOME/.venvs/rob550_mujoco

[ -x "$VENV/bin/python" ] || /usr/bin/python3 -m venv --system-site-packages "$VENV"
"$VENV/bin/pip" install -q mujoco "numpy<2"

mkdir -p "$WS/src"
ln -sfn "$ROS2_WS/mbot_interfaces" "$WS/src/mbot_interfaces"
rm -rf "$WS/src/mbot_nav" "$WS/src/mbot_slam"
git -C "$LABS" archive HEAD mbot_nav mbot_slam | tar -x -C "$WS/src"
git -C "$LABS" log -1 --oneline
source /opt/ros/jazzy/setup.bash
cd "$WS"
PATH=/usr/bin:$PATH colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
# Atman's localization_node (the one the real Event 3 runs use), in its own workspace
if git -C "$LABS" rev-parse -q --verify origin/atman >/dev/null; then
    AW=$HOME/rob550_atman_ws
    mkdir -p "$AW/src"; rm -rf "$AW/src/mbot_slam"
    git -C "$LABS" archive origin/atman mbot_slam | tar -x -C "$AW/src"
    source "$WS/install/setup.bash"
    cd "$AW"
    PATH=/usr/bin:$PATH colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
fi
echo "setup done"
