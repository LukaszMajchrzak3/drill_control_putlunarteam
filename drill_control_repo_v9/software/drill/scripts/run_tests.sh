#!/usr/bin/env bash
set -euo pipefail

IFACE="${1:-vcan0}"
MODE="${2:-auto}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DRILL_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
SOFTWARE_DIR="$(cd "${DRILL_DIR}/.." && pwd)"

if [[ "$MODE" == "auto" ]]; then
  if command -v colcon >/dev/null 2>&1 && [[ -f /opt/ros/humble/setup.bash ]]; then
    MODE="--native"
  else
    MODE="--docker"
  fi
fi

if [[ "$MODE" == "--docker" ]]; then
  echo "[run_tests] Tryb Docker w katalogu: ${DRILL_DIR}"
  docker build -f "${DRILL_DIR}/Dockerfile" -t drill_driver:humble "${SOFTWARE_DIR}"
  docker run --rm --network=host drill_driver:humble \
    python3 /ros2_ws/scripts/run_dod_tests.py --interface "${IFACE}"
elif [[ "$MODE" == "--native" ]]; then
  echo "[run_tests] Tryb natywny w katalogu: ${SOFTWARE_DIR}"
  set +u
  source /opt/ros/humble/setup.bash
  set -u
  WS_DIR="$(mktemp -d /tmp/drill_ws_XXXXXX)"
  mkdir -p "${WS_DIR}/src"
  ln -s "${SOFTWARE_DIR}/ambition_interfaces" "${WS_DIR}/src/ambition_interfaces"
  ln -s "${DRILL_DIR}" "${WS_DIR}/src/drill_control"
  (
    cd "${WS_DIR}"
    colcon build --packages-up-to drill_control --cmake-args -DCMAKE_BUILD_TYPE=Release
  )
  set +u
  source "${WS_DIR}/install/setup.bash"
  set -u
  python3 "${DRILL_DIR}/scripts/run_dod_tests.py" --interface "${IFACE}"
  rm -rf "${WS_DIR}"
else
  echo "Uzycie: $0 [vcan0|can0] [--docker|--native]"
  exit 1
fi
