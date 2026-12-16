#!/usr/bin/env bash
set -euo pipefail

RTT_PORT=9090
RTT_POLL_MS=1
SWD_SPEED_KHZ=4000

if ! command -v openocd >/dev/null 2>&1; then
  echo "Error: openocd not found. Install with: sudo apt install openocd" >&2
  exit 1
fi

echo "Starting RTT server on 127.0.0.1:${RTT_PORT} (SWD=${SWD_SPEED_KHZ}kHz, poll=${RTT_POLL_MS}ms) ..."
exec openocd \
  -f interface/stlink.cfg \
  -f target/stm32f1x.cfg \
  -c "adapter speed ${SWD_SPEED_KHZ}" \
  -c "init" \
  -c "rtt setup 0x20000000 0x5000 \"SEGGER RTT\"" \
  -c "rtt polling_interval ${RTT_POLL_MS}" \
  -c "rtt start" \
  -c "rtt server start ${RTT_PORT} 0"
