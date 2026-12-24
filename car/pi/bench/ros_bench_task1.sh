#!/bin/bash
# Task 1 bench test with the real lane detection node on a saved picture, no motors:
#   docker exec ros2_car bash /root/auto/bench/ros_bench_task1.sh <picture under /root/auto>
B=/root/auto/bench; PIC=$1
source /opt/ros/jazzy/setup.bash; source /root/car_ws/install/setup.bash
export ROS_DOMAIN_ID=42   # tests use their own ROS domain, so they never reach the real car
cd $B; rm -f pose.txt
python3 -u course_sim.py > tty.txt 2> sim_err.txt & SIM=$!
sleep 1; TTY=$(head -1 tty.txt)
ros2 launch car_ros car.launch.py task:=1 port:=$TTY image:=$PIC web:=0 > launch1_out.txt 2>&1 & L=$!
sleep 8; ros2 run car_ros command start
sleep 4; python3 $B/ros_graph.py
ros2 topic hz /lane/measurement --window 20 > hz.txt 2>&1 & H=$!; sleep 4; kill $H
sleep 2; ros2 run car_ros command stop
sleep 2; kill -INT $L; sleep 4; kill $L $SIM 2>/dev/null; pkill -f 'car_ros/lib/car_ros' 2>/dev/null; sleep 1
grep -E "Driving|STOPPED|PAUSED|Traceback|ERROR|WARN|lane 1|Error" launch1_out.txt | cut -c1-200 | head -12
tail -2 hz.txt
