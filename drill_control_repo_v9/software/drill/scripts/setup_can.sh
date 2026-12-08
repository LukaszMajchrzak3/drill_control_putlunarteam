#!/usr/bin/env bash
set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-500000}"

if [[ "$IFACE" == vcan* ]]; then
  echo "[setup_can] Konfiguracja wirtualnego interfejsu ${IFACE}..."
  sudo modprobe vcan || true
  if ! ip link show "$IFACE" >/dev/null 2>&1; then
    sudo ip link add dev "$IFACE" type vcan
  fi
  sudo ip link set up "$IFACE"
  ip -details link show "$IFACE"
else
  echo "[setup_can] Konfiguracja fizycznego interfejsu ${IFACE} (bitrate=${BITRATE} bps)..."
  sudo ip link set "$IFACE" down 2>/dev/null || true
  sudo ip link set "$IFACE" type can bitrate "$BITRATE"
  sudo ip link set up "$IFACE"
  ip -details link show "$IFACE"
fi
