#!/usr/bin/env bash
set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-500000}"

SUDO=""
if [[ "${EUID}" -ne 0 ]]; then
  SUDO="sudo"
fi

if [[ "$IFACE" == vcan* ]]; then
  echo "[setup_can] Konfiguracja wirtualnego interfejsu ${IFACE}..."
  if ! ip link show "$IFACE" >/dev/null 2>&1; then
    $SUDO modprobe vcan
    $SUDO ip link add dev "$IFACE" type vcan
  fi
  $SUDO ip link set up "$IFACE"
  ip -details link show "$IFACE"
else
  if ! [[ "$BITRATE" =~ ^[0-9]+$ ]] || [[ "$BITRATE" -le 0 ]]; then
    echo "[setup_can] Blad: nieprawidlowy bitrate '${BITRATE}' (oczekiwana dodatnia liczba calkowita)" >&2
    exit 1
  fi
  if ! ip link show "$IFACE" >/dev/null 2>&1; then
    echo "[setup_can] Blad: interfejs ${IFACE} nie istnieje" >&2
    exit 1
  fi
  echo "[setup_can] Konfiguracja fizycznego interfejsu ${IFACE} (bitrate=${BITRATE} bps)..."
  $SUDO ip link set "$IFACE" down 2>/dev/null || true
  $SUDO ip link set "$IFACE" txqueuelen 1000 type can bitrate "$BITRATE"
  $SUDO ip link set up "$IFACE"
  ip -details link show "$IFACE"
fi
