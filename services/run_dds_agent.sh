#!/bin/bash
# Source our Environment
source /opt/ros/humble/setup.bash
cd /home/usmsm/Jacob_Ladder
source install/setup.bash

# Onboard DDS profile (shared memory + loopback only): discovery must not
# depend on the WiFi mode. See config/fastdds_onboard_profile.xml.
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/usmsm/Jacob_Ladder/config/fastdds_onboard_profile.xml

# Run the Micro XRCE DDS Agent.
# XRCE_DEV selects the serial link to the flight controller:
#   /dev/ttyUSB0  — USB-TTL adapter (default)
#   /dev/ttyTHS1  — Jetson 40-pin header UART: pins 8 (TX) / 10 (RX) / 6 (GND)
# Override via the environment (e.g. a `systemctl edit dds_agent` drop-in with
# `Environment=XRCE_DEV=/dev/ttyTHS1`); see DRONE_SETUP.md.
MicroXRCEAgent serial --dev "${XRCE_DEV:-/dev/ttyTHS1}" -b "${XRCE_BAUD:-921600}"
