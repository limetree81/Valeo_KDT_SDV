#!/usr/bin/env bash
set -eo pipefail

IFACE=can1

if ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "FAIL: can1 not found"
  exit 1
fi

sudo ip link set "$IFACE" down || true
sudo ip link set "$IFACE" type can bitrate 500000 restart-ms 100
sudo ip link set "$IFACE" up

DETAILS=$(ip -details link show "$IFACE")
echo "$DETAILS"

if echo "$DETAILS" | grep -q "state ERROR-ACTIVE"; then
  echo "PASS: can1 state ERROR-ACTIVE"
else
  echo "WARN: can1 is not ERROR-ACTIVE"
fi
