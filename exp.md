source devel/setup.bash
roslaunch brs_experiment real_vehicle.launch planner:=BRS scene:=1
roslaunch brs_experiment real_vehicle.launch planner:=HA scene:=1

rostopic pub -1 /execution_enable std_msgs/Bool "data: true"