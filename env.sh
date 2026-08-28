#!/usr/bin/env bash
# Launches the simulation, the exploration framework and the frontier assigner.
# Resolve the workspace from this script's location so the paths do not
# depend on where the workspace was cloned.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

gnome-terminal -- bash -c "source ${WS}/devel/setup.bash; roslaunch cure_planner three_mir.launch; exec bash"
sleep 3
gnome-terminal -- bash -c "source ${WS}/devel/setup.bash; roslaunch cure_planner d_exploration.launch; exec bash"
sleep 2
gnome-terminal -- bash -c "source ${WS}/devel/setup.bash; roslaunch cure_planner frontier_assigner.launch; exec bash"
