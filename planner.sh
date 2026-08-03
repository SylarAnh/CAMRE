gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_1"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_2"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_3"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_4"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch exploration_manager single_drone_subcluster_exploration.xml drone_id:=1 world_name:=larger_garage odom_prefix:=/robot drone_num:=4"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch exploration_manager single_drone_subcluster_exploration.xml drone_id:=2 world_name:=larger_garage odom_prefix:=/robot drone_num:=4"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch exploration_manager single_drone_subcluster_exploration.xml drone_id:=3 world_name:=larger_garage odom_prefix:=/robot drone_num:=4"
sleep 1
gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch exploration_manager single_drone_subcluster_exploration.xml drone_id:=4 world_name:=larger_garage odom_prefix:=/robot drone_num:=4"