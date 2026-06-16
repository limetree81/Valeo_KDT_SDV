#!/usr/bin/env bash
set -eo pipefail

IFACE=can1
FORWARD_FRAME=010#F401000002010000
STOP_FRAME=010#0000000004010000

if ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "FAIL: can1 not found"
  exit 1
fi

stop_robot() {
  cansend "$IFACE" "$STOP_FRAME" || true
  echo
  echo "Stop command sent"
}

trap 'stop_robot; exit 0' INT TERM

echo "Sending forward command on can1. Press Ctrl-C to stop."
while true; do
  cansend "$IFACE" "$FORWARD_FRAME"
  sleep 0.05
done
