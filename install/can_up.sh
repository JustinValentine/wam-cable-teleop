#!/bin/sh
# Brings a CAN interface up at the arms' 1 Mbit/s:  sudo can_up.sh can0
set -e
ip link set "$1" down 2>/dev/null || true
ip link set "$1" txqueuelen 100
ip link set "$1" type can restart-ms 100 bitrate 1000000
ip link set "$1" up
