gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner new_env.launch"
sleep 5
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner d_exploration.launch "
# sleep 2
# gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner frontier_assigner.launch "
