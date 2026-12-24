#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")" && pwd -P)"
test -r /opt/ros/jazzy/setup.bash || { echo 'ROS 2 Jazzy와 RViz 2가 필요합니다.' >&2; exit 2; }
parent="${SIMULATION_SCRATCH:-/tmp}"
mkdir -p "$parent"
session="$(mktemp -d "$parent/rviz.XXXXXXXX")"
export HOME="$session/home" TMPDIR="$session/temporary" XDG_RUNTIME_DIR="$session/session"
export XDG_CONFIG_HOME="$HOME/.config" XDG_CACHE_HOME="$HOME/.cache"
export ROS_HOME="$session/ros" ROS_LOG_DIR="$session/logs"
export ROS_DOMAIN_ID=178 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 QT_X11_NO_MITSHM=1 QT_QPA_PLATFORM=xcb
mkdir -p "$HOME" "$TMPDIR" "$ROS_HOME" "$ROS_LOG_DIR" "$XDG_CONFIG_HOME" "$XDG_CACHE_HOME"
mkdir -m 700 "$XDG_RUNTIME_DIR"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH PYTHONHOME ROS_DISTRO ROS_VERSION
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER
unset SESSION_MANAGER
source /opt/ros/jazzy/setup.bash
cd "$session"
exec /usr/bin/python3 -sB "$root/show.py" "$@"
