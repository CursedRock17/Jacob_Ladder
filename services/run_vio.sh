#!/bin/bash
# Boot-time VIO: RealSense D435i -> cuVSLAM -> /fmu/in/vehicle_visual_odometry.
# Run by vio.service. Uses `ros2 run`, not `ros2 launch`, so the node's exit
# code reaches systemd: the node exits non-zero when the camera pipeline dies,
# and systemd restarts it.
source /opt/ros/humble/setup.bash
cd /home/usmsm/Jacob_Ladder
source install/setup.bash

# Onboard DDS profile (shared memory + loopback only): discovery must not
# depend on the WiFi mode. See config/fastdds_onboard_profile.xml.
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/usmsm/Jacob_Ladder/config/fastdds_onboard_profile.xml

exec ros2 run oak_d_visual_odometry cuvslam_publisher_px4_node --ros-args \
    -r __node:=oak_d_cuvslam_px4_publisher \
    --params-file "$(ros2 pkg prefix oak_d_visual_odometry)/share/oak_d_visual_odometry/config/cuvslam_params.yaml"
