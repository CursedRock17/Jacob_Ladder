#!/bin/bash
# Shared path resolution for every script in this repo.
#
# Nothing in this repo may hardcode a home directory: the workspace root is
# derived from THIS file's own location, so a clone works under any username,
# at any path, on the host or inside the container.
#
# Source it from any script in a subdirectory:
#     source "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../jl_env.sh"
#
# Everything is overridable from the environment:
#   JL_WS_ROOT     workspace root            (default: dir holding this file)
#   JL_PX4_DIR     PX4-Autopilot checkout    (default: first sibling/home match)
#   JL_ROS_DISTRO  ROS 2 distro to source    (default: $ROS_DISTRO, else humble)
#   JL_VENV        Python venv to activate   (default: $JL_WS_ROOT/.venv)

_jl_env_file="${BASH_SOURCE[0]:-$0}"
: "${JL_WS_ROOT:=$(cd "$(dirname "$(readlink -f "$_jl_env_file")")" && pwd)}"
unset _jl_env_file
export JL_WS_ROOT

: "${JL_ROS_DISTRO:=${ROS_DISTRO:-humble}}"
export JL_ROS_DISTRO

# PX4-Autopilot is a separate checkout; look in the usual spots relative to the
# workspace before falling back to a sibling directory.
if [ -z "${JL_PX4_DIR:-}" ]; then
    for _jl_candidate in \
        "$JL_WS_ROOT/PX4-Autopilot" \
        "$(dirname "$JL_WS_ROOT")/PX4-Autopilot" \
        "$HOME/PX4-Autopilot"; do
        if [ -d "$_jl_candidate" ]; then
            JL_PX4_DIR="$_jl_candidate"
            break
        fi
    done
    unset _jl_candidate
    : "${JL_PX4_DIR:=$(dirname "$JL_WS_ROOT")/PX4-Autopilot}"
fi
export JL_PX4_DIR

: "${JL_VENV:=$JL_WS_ROOT/.venv}"
export JL_VENV

# Onboard DDS profile: shared memory + loopback only, so ROS 2 / XRCE discovery
# on the Jetson does not depend on the WiFi mode. A participant binds to the
# IPs that exist when it starts, and the Jetson switches between its hotspot
# and client WiFi; processes started on one network went silent after a
# switch (the "disappearing /fmu topics"). EVERY onboard process must use the
# same profile, or it cannot discover the others. The XRCE agent's participant
# needs PX4 UXRCE_DDS_PTCFG = 2 to pick up the px4_participant profile in the
# same file. Details: config/fastdds_onboard_profile.xml.
#
# Jetson only (/etc/nv_tegra_release): SITL and laptops keep the stock
# transports. Set JL_ONBOARD_DDS=0 to opt out, 1 to force it on.
if [ "${JL_ONBOARD_DDS:-$([ -f /etc/nv_tegra_release ] && echo 1 || echo 0)}" = "1" ]; then
    : "${FASTRTPS_DEFAULT_PROFILES_FILE:=$JL_WS_ROOT/config/fastdds_onboard_profile.xml}"
    export FASTRTPS_DEFAULT_PROFILES_FILE
fi

# Source /opt/ros/<distro> and the workspace overlay, if they exist.
# Safe under `set -e`: a missing file is skipped, not an error.
# Also safe under `set -u`: the ROS setup files read unset variables
# (AMENT_TRACE_SETUP_FILES and friends), so nounset is relaxed while they run
# and restored to whatever the caller had afterwards.
jl_source_ros() {
    local _jl_nounset=0
    case "$-" in *u*) _jl_nounset=1 ;; esac
    set +u

    if [ -f "/opt/ros/$JL_ROS_DISTRO/setup.bash" ]; then
        # shellcheck disable=SC1090
        source "/opt/ros/$JL_ROS_DISTRO/setup.bash"
    fi
    if [ -f "$JL_WS_ROOT/install/setup.bash" ]; then
        # shellcheck disable=SC1091
        source "$JL_WS_ROOT/install/setup.bash"
    else
        echo "jl_env: $JL_WS_ROOT/install/setup.bash missing — build the workspace first" >&2
    fi

    [ "$_jl_nounset" -eq 1 ] && set -u
    return 0
}

# Activate a Python venv if one is present (services need the ultralytics /
# depthai wheels that live there).
jl_source_venv() {
    local venv="${1:-$JL_VENV}"
    if [ -f "$venv/bin/activate" ]; then
        # shellcheck disable=SC1091
        source "$venv/bin/activate"
    fi
    return 0
}
