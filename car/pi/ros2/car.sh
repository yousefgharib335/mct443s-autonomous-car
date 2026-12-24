#!/bin/bash
# Run the ROS 2 car from the Pi's own terminal. ROS 2 Jazzy lives in the Docker
# container ros2_car (Ubuntu 26.10 has no ROS 2 packages).
#   ./ros2/car.sh task1 [speed]   start all nodes for Task 1 (default speed 400), then
#   ./ros2/car.sh task2 [speed]   type start, stop or quit in the same window
#   ./ros2/car.sh start | stop    the same from a second window
#   ./ros2/car.sh nodes | topics  list the running nodes or topics
#   ./ros2/car.sh graph           save ros2_node_graph.png (while the nodes run)
# The car stops on stop, quit, Ctrl+C, or when this window or the SSH connection closes.
docker start ros2_car > /dev/null || exit 1
SETUP="source /opt/ros/jazzy/setup.bash && source /root/car_ws/install/setup.bash"
ros() { docker exec -it ros2_car bash -c "$SETUP && $1"; }
inside() { docker exec $2 ros2_car bash -c "$SETUP && $1"; }
drive() {
  # The nodes run inside Docker in the background. A console node inside Docker sends
  # each word to the controller at once; this script reads the keyboard and passes the
  # words on. However this script ends (quit, Ctrl+C, the window or SSH closing),
  # stop_all stops the console and the nodes. The controller also stops the car by
  # itself if the console's heartbeat goes quiet.
  inside "echo \$\$ > /tmp/car_nodes.pid; exec ros2 launch car_ros car.launch.py task:=$1 speed:=$2.0 console:=true" &
  trap stop_all EXIT
  trap exit HUP INT TERM PIPE
  sleep 4
  exec 3> >(inside "echo \$\$ > /tmp/car_console.pid; exec /root/car_ws/install/car_ros/lib/car_ros/console" -i)
  while read -r word; do
    echo "$word" >&3
    [ "$word" = quit ] && break
  done
}
stop_all() {
  trap - EXIT HUP INT TERM PIPE
  echo "Stopping the nodes..."
  docker exec ros2_car bash -c 'cd /tmp; kill -INT $(cat car_console.pid) $(cat car_nodes.pid)
    for i in $(seq 20); do kill -0 $(cat car_nodes.pid) || break; sleep 0.5; done
    kill $(cat car_nodes.pid); rm -f car_console.pid car_nodes.pid' > /dev/null 2>&1
}
case "$1" in
  task1) drive 1 "${2:-400}" ;;
  task2) drive 2 "${2:-250}" ;;
  start|stop) ros "ros2 run car_ros command $1" ;;
  nodes) ros "ros2 node list" ;;
  topics) ros "ros2 topic list" ;;
  graph) ros "python3 /root/auto/bench/ros_graph.py" ;;
  build) ros "cd /root/car_ws && colcon build --symlink-install" ;;
  *) sed -n 2,9p "$0" ;;
esac
