#!/usr/bin/env bash
# menu_in_sim_v1.sh LAYOUT - the match menu on the MuJoCo sim (see menu_in_sim_v1.py)
source /opt/ros/jazzy/setup.bash
source "$HOME/rob550_mj_ws/install/setup.bash" || { echo "run setup_v1.sh first"; exit 1; }
exec /usr/bin/python3 "$(cd "$(dirname "$0")" && pwd)/menu_in_sim_v1.py" "$@"
