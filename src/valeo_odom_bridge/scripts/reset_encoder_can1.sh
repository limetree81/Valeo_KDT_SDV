#!/usr/bin/env bash
set -eo pipefail

IFACE=can1

if ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "FAIL: can1 not found"
  exit 1
fi

cansend "$IFACE" 010#0000000004030100
echo "Encoder reset command sent"
