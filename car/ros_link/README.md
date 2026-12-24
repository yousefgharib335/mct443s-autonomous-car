# ros_link (old, replaced)

This folder held the first ROS link between the Pi and the ESP32 (esp_link_node.py and
pi_link.ino). It is replaced by the ROS 2 package in `car/pi/ros2/car_ros`: its
`robot_driver` node talks to the ESP32 sketch `car/esp32/task2_ultrasonic` over USB
serial, and four more nodes do lane detection, obstacle detection, localization and
motion control. See `car/README.md`. The old files can be deleted.
