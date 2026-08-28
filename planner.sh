#!/usr/bin/env bash
# Launches the per-robot trajectory optimizer, one terminal per robot.
# Resolve the workspace from this script's location so the paths do not
# depend on where the workspace was cloned.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

for i in 1 2 3 4; do
  gnome-terminal -- bash -c "source ${WS}/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_${i}; exec bash"
  sleep 1
done
