#!/usr/bin/env bash
set -eo pipefail
cd "${JDBOT_WS:-$HOME/jdbot_ws}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
source /opt/ros/humble/setup.bash
source install/setup.bash
# rmw_fastrtps on Humble adds SHM when ROS_LOCALHOST_ONLY=1. For the
# system service use a loopback-only UDP profile instead. Keep CLI defaults.
if [[ "${JDBOT_LOOPBACK_UDP:-0}" == 1 ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/jdbot-k3-ros2/web/fastdds-loopback.xml"
  [[ -s "$FASTRTPS_DEFAULT_PROFILES_FILE" ]] || { echo "Missing Fast DDS profile"; exit 1; }
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export ROS_LOCALHOST_ONLY=0
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export JDBOT_MAPS="${JDBOT_MAPS:-$PWD/maps}"
# CP2102 may re-enumerate as ttyUSB1 after a USB reconnect. Keep the installed
# driver configuration intact and override only the serial port for this web service.
port="${JDBOT_LIDAR_PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
if [[ -z "${JDBOT_LIDAR_PARAMS:-}" && ( -e "$port" || -n "${JDBOT_LIDAR_PORT:-}" ) ]]; then
  [[ "$port" =~ ^/dev/[a-zA-Z0-9_./-]+$ ]] || { echo "Invalid lidar port"; exit 1; }
  config="$PWD/install/jdbot_base_bringup/share/jdbot_base_bringup/config/ydlidar_jdbot.yaml"
  cache="${XDG_CACHE_HOME:-$HOME/.cache}/jdbot_web"
  mkdir -p "$cache"
  tmp=$(mktemp "$cache/params.XXXXXX")
  sed -E "s|^([[:space:]]*port:).*|\1 $port|" "$config" > "$tmp"
  export JDBOT_LIDAR_PARAMS="$cache/ydlidar.yaml"
  mv "$tmp" "$JDBOT_LIDAR_PARAMS"
fi
exec install/jdbot_web/lib/jdbot_web/jdbot_web
