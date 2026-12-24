#!/bin/bash
# Bench test of the ROS 2 nodes in the ros2_car container, no motors:
#   docker exec ros2_car bash /root/auto/bench/ros_bench.sh 2 95      (task, seconds)
TASK=${1:-2}; RUN=${2:-95}
B=/root/auto/bench
source /opt/ros/jazzy/setup.bash; source /root/car_ws/install/setup.bash
export ROS_DOMAIN_ID=42   # tests use their own ROS domain, so they never reach the real car
cd $B; rm -f pose.txt
python3 -u course_sim.py > tty.txt 2> sim_err.txt & SIM=$!
sleep 1; TTY=$(head -1 tty.txt)
ros2 launch car_ros car.launch.py task:=$TASK port:=$TTY camera:=false web:=0 speed:=250.0 > launch_out.txt 2>&1 & L=$!
python3 fake_lane_node.py > /dev/null 2>&1 & F=$!
sleep 6; ros2 run car_ros command start
sleep $RUN
ros2 node list > nodes.txt; ros2 topic list > topics.txt
kill -INT $L; sleep 4; kill $L $F $SIM 2>/dev/null; pkill -f 'car_ros/lib/car_ros' 2>/dev/null; sleep 1
grep -E "Driving|Obstacle|In the|STOPPED|Course end|Lane end|PAUSED|Error|Traceback|WARN|ERROR" launch_out.txt | cut -c1-200 | head -30
grep -v ^POSE sim_err.txt
grep ^POSE sim_err.txt | tail -1
