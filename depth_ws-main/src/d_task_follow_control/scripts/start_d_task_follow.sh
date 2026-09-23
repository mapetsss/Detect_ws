#!/bin/bash

set -eo pipefail

readonly RADAR_INTERFACE="${RADAR_INTERFACE:-enp1s0}"
readonly RADAR_HOST_CIDR="${RADAR_HOST_CIDR:-192.168.2.50/24}"
readonly RADAR_READY_TIMEOUT_S="${RADAR_READY_TIMEOUT_S:-120}"
readonly REQUIRED_DEVICES=(
  "/dev/i2c-2"
  "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
  "/dev/serial/by-id/usb-muselab-tech.com_CMSIS-DAP-MuseLab_0001A0000002-if00"
)

missing_devices=()
for device in "${REQUIRED_DEVICES[@]}"; do
  if [[ ! -e "${device}" ]]; then
    missing_devices+=("${device}")
  fi
done

if (( ${#missing_devices[@]} > 0 )); then
  echo "Startup warning - missing devices: ${missing_devices[*]}" >&2
fi
if ! ip -4 -o address show dev "${RADAR_INTERFACE}" 2>/dev/null \
  | grep -Fq "inet ${RADAR_HOST_CIDR} "; then
  echo "Startup warning - missing radar address: ${RADAR_INTERFACE} ${RADAR_HOST_CIDR}" >&2
fi

# ROS nodes report hardware health; the launch gate keeps mission nodes stopped
# until radar localization has produced continuously healthy odometry.
source /opt/ros/humble/setup.bash
source /home/banana/fastlio_ws/install/setup.bash
source /home/banana/depth_ws-main/install/setup.bash

exec ros2 launch d_task_follow_control d_task_follow.launch.py \
  radar_ready_timeout_s:="${RADAR_READY_TIMEOUT_S}"
