#!/usr/bin/env bash
# Expose the core board's USB serial port on TCP so COSMOS, running in Docker,
# can reach it (plugin.txt connects to host.docker.internal:8081).
#
# Usage: serial-bridge.sh [DEVICE]
#   DEVICE  serial device, default: the Usagi Core found in /dev/serial/by-id
#
# Environment:
#   PORT  TCP port to listen on (default 8081, must match the plugin's bridge_port)
#   BIND  address to listen on (default: the docker0 address if present, else
#         127.0.0.1, which is what Docker Desktop on macOS/Windows needs)
#
# One client at a time. The device is only opened while COSMOS is connected,
# which raises DTR, which is what makes the firmware start sending.
# Unplugging the board or restarting COSMOS is handled by looping.

set -euo pipefail

PORT=${PORT:-8081}

if [[ -z "${BIND:-}" ]]; then
  BIND=$(ip -4 -o addr show docker0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 || true)
  BIND=${BIND:-127.0.0.1}
fi

find_device() {
  if [[ -n "${1:-}" ]]; then
    echo "$1"
    return
  fi
  # udev names CDC devices after the USB manufacturer/product strings in bsp/mod.rs.
  local dev
  for dev in /dev/serial/by-id/usb-Usagi_Avionica_Usagi_Core_*-if00; do
    [[ -e "$dev" ]] && echo "$dev" && return
  done
  return 0
}

echo "Listening on $BIND:$PORT"
while true; do
  dev=$(find_device "${1:-}")
  if [[ -z "$dev" || ! -e "$dev" ]]; then
    echo "Waiting for device${1:+ $1}..."
    while dev=$(find_device "${1:-}"); [[ -z "$dev" || ! -e "$dev" ]]; do sleep 1; done
  fi
  echo "Bridging $dev"
  # Exits when the client disconnects or the device goes away.
  # The baud rate is meaningless for USB CDC but must not be 0: B0 tells the
  # kernel to drop DTR, and the firmware only sends while DTR is set. socat's
  # `rawer` clears it to 0, and the tty keeps its settings between opens, so
  # set raw mode with cfmakeraw and give an explicit rate.
  socat TCP-LISTEN:"$PORT",bind="$BIND",reuseaddr FILE:"$dev",cfmakeraw,b115200 || sleep 1
done
