gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_1"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_2"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_3"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_4"
