#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="/home/ceci/unitree-go2-slam-toolbox-main"
MAP_PATH="${1:-${PROJECT_ROOT}/maps/go2_xt16_dlio_map_clean_$(date +%Y%m%d_%H%M%S).pcd}"
LEAF_SIZE="${LEAF_SIZE:-0.10}"
SAVE_MODE="${SAVE_MODE:-offline}"

cd "${PROJECT_ROOT}"

case "${SAVE_MODE}" in
  offline|replay|local)
    source scripts/env_go2_dlio_replay_local.sh
    ;;
  live|go2)
    source scripts/env_go2_cyclone.sh
    source install/setup.bash
    ;;
  current)
    source install/setup.bash
    ;;
  *)
    echo "[ERROR] Unknown SAVE_MODE=${SAVE_MODE}" >&2
    echo "        Use SAVE_MODE=offline, SAVE_MODE=live, or SAVE_MODE=current." >&2
    exit 2
    ;;
esac

if [[ "${RMW_IMPLEMENTATION:-}" == "rmw_cyclonedds_cpp" ]]; then
  CYCLONE_IFACE="$(echo "${CYCLONEDDS_URI:-}" | sed -n 's/.*NetworkInterface name="\([^"]*\)".*/\1/p')"
  if [[ -n "${CYCLONE_IFACE}" ]] && ! ip link show "${CYCLONE_IFACE}" >/dev/null 2>&1; then
    echo "[ERROR] CycloneDDS interface is not available: ${CYCLONE_IFACE}" >&2
    echo "        Available interfaces:" >&2
    ip -o link show | awk -F': ' '{print "        " $2}' | sed 's/@.*//' >&2
    echo "" >&2
    echo "        If this is a live GO2 run, connect the 123 wired interface first." >&2
    echo "        If this is offline replay, use a matching local replay environment instead of GO2 CycloneDDS." >&2
    exit 2
  fi
fi

mkdir -p "$(dirname "${MAP_PATH}")"

echo "============================================================"
echo " Saving cleaned DLIO map"
echo " Mode:    ${SAVE_MODE}"
echo " Service: /save_map_clean_pcd"
echo " Path:    ${MAP_PATH}"
echo " Leaf:    ${LEAF_SIZE}"
echo "============================================================"

ros2 service call /save_map_clean_pcd direct_lidar_inertial_odometry/srv/SavePCD \
  "{leaf_size: ${LEAF_SIZE}, save_path: '${MAP_PATH}'}"

ls -lh "${MAP_PATH}" || true
