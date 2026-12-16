#!/bin/bash
# Source our Environment
source /opt/ros/humble/setup.bash
cd /home/usmsm/Jacob_Ladder
source install/setup.bash

# Onboard DDS profile (shared memory + loopback only): discovery must not
# depend on the WiFi mode. See config/fastdds_onboard_profile.xml.
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/usmsm/Jacob_Ladder/config/fastdds_onboard_profile.xml

# Run the ROS 2 PX4 translation_node
ros2 run translation_node translation_node_bin
