#!/bin/bash
source /opt/ros/noetic/setup.bash


# gnome-terminal -- bash -c "sudo chmod +666 /dev/ttyUSB0; exec bash"
sleep 5
source /home/pi/Ready2Perceive/src/ws_livox/devel/setup.bash
gnome-terminal -- bash -c "roslaunch livox_ros_driver2 msg_MID360.launch; exec bash"
sleep 2

source /home/pi/Ready2Perceive/src/fast_lio_reloca/devel/setup.bash
gnome-terminal -- bash -c "roslaunch fast_lio reloc_mid360.launch; exec bash" 

source /home/pi/Ready2Perceive/src/serial/devel/setup.bash
gnome-terminal -- bash -c "rosrun tf_to_serial tf_to_serial; exec bash"
sleep 2

# gnome-terminal -- bash -c "roslaunch position position.launch; exec bash" 
# sleep 2

echo "ROS launch file started successfully!"
