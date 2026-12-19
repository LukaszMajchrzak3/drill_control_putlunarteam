#!/usr/bin/env bash
set -euo pipefail

IFACE="${1:-vcan0}"
MODE="${2:-auto}"
ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DRILL_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if ! ip link show "${IFACE}" >/dev/null 2>&1; then
  echo "[run_tests] Blad: interfejs ${IFACE} nie istnieje. Uruchom najpierw: ${SCRIPT_DIR}/setup_can.sh ${IFACE}" >&2
  exit 1
fi

if [[ "$MODE" == "auto" ]]; then
  if command -v colcon >/dev/null 2>&1 && [[ -f "${ROS_SETUP}" ]]; then
    MODE="--native"
  else
    MODE="--docker"
  fi
fi

if [[ "$MODE" == "--docker" ]]; then
  echo "[run_tests] Tryb Docker (kontekst: ${DRILL_DIR})"
  docker build --build-arg "ROS_DISTRO=${ROS_DISTRO_NAME}" -f "${DRILL_DIR}/Dockerfile" -t "drill_driver:${ROS_DISTRO_NAME}" "${DRILL_DIR}"
  docker run --rm --network=host -v /tmp:/tmp "drill_driver:${ROS_DISTRO_NAME}" \
    python3 /ros2_ws/scripts/run_dod_tests.py --interface "${IFACE}"
elif [[ "$MODE" == "--native" ]]; then
  echo "[run_tests] Tryb natywny (pakiet: ${DRILL_DIR}, ROS=${ROS_DISTRO_NAME})"
  set +u
  source "${ROS_SETUP}"
  set -u
  WS_DIR="$(mktemp -d /tmp/drill_ws_XXXXXX)"
  trap 'rm -rf "${WS_DIR}"' EXIT
  mkdir -p "${WS_DIR}/src"
  ln -s "${DRILL_DIR}" "${WS_DIR}/src/drill_control"
  (
    cd "${WS_DIR}"
    colcon build --packages-select drill_control --cmake-args -DCMAKE_BUILD_TYPE=Release
    colcon test --packages-select drill_control
    colcon test-result --verbose
  )
  set +u
  source "${WS_DIR}/install/setup.bash"
  set -u
  python3 "${DRILL_DIR}/scripts/run_dod_tests.py" --interface "${IFACE}"
else
  echo "Uzycie: $0 [vcan0|can0] [--docker|--native]"
  exit 1
fi
