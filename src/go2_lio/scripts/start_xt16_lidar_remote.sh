#!/usr/bin/env bash
set -e

NETWORK_ENV="${NETWORK_ENV:-/home/ceci/GO2_Project/go2_bridge_ws/scripts/go2_network.env}"

# Preserve explicit caller overrides while loading the shared network config.
jetson_user_override="${JETSON_USER:-}"
jetson_host_override="${JETSON_HOST:-}"
if [ -f "${NETWORK_ENV}" ]; then
  # shellcheck disable=SC1090
  source "${NETWORK_ENV}"
fi

JETSON_USER="${jetson_user_override:-${JETSON_USER:-unitree}}"
# The lidar must use the wired 192.168.123.x network, not JETSON_IP on Wi-Fi.
JETSON_HOST="${jetson_host_override:-${JETSON_LIDAR_IP:-192.168.123.18}}"
HESAI_WS="${HESAI_WS:-/home/unitree/hesai_ws}"
REMOTE_START_SCRIPT="${REMOTE_START_SCRIPT:-/home/unitree/go2_bridge_ws/scripts/start_hesai_lidar.sh}"

echo "============================================================"
echo " Starting XT-16 Hesai lidar on Jetson"
echo " Network config: ${NETWORK_ENV}"
echo " Jetson: ${JETSON_USER}@${JETSON_HOST}"
echo " XT-16: ${XT16_IP:-192.168.123.20}"
echo " Hesai WS: ${HESAI_WS}"
echo " Remote script: ${REMOTE_START_SCRIPT}"
echo "============================================================"

echo ""
echo "[2.1] Local PC time:"
LOCAL_EPOCH="$(date +%s)"
date -Ins
echo "local_epoch=${LOCAL_EPOCH}"

echo ""
echo "[2.2] Jetson time before sync:"
JETSON_EPOCH_BEFORE="$(
  ssh "${JETSON_USER}@${JETSON_HOST}" "date +%s" | tr -d '\r'
)"
ssh "${JETSON_USER}@${JETSON_HOST}" \
  "date -Ins; echo jetson_epoch=\$(date +%s); timedatectl | sed -n '1,12p'" || true

if ! [[ "${JETSON_EPOCH_BEFORE}" =~ ^[0-9]+$ ]]; then
  echo "[ERROR] Could not read Jetson epoch before synchronization." >&2
  echo "        Do NOT start Hesai driver because /lidar_points timestamps may be wrong." >&2
  exit 2
fi

DIFF_BEFORE=$((LOCAL_EPOCH - JETSON_EPOCH_BEFORE))
if [ "${DIFF_BEFORE}" -lt 0 ]; then
  ABS_DIFF_BEFORE=$((-DIFF_BEFORE))
else
  ABS_DIFF_BEFORE="${DIFF_BEFORE}"
fi

echo ""
echo "[2.3] Time difference before sync:"
echo "time_diff_sec=${ABS_DIFF_BEFORE}"

if [ "${ABS_DIFF_BEFORE}" -le 3 ]; then
  echo "[OK] Jetson time is already synchronized. Skip sudo time sync."
else
  echo ""
  echo "[2.4] Sync Jetson time from local PC epoch:"
  echo "Setting Jetson epoch to: ${LOCAL_EPOCH}"
  echo "    SSH may ask for the Jetson login password."
  echo "    Configure an SSH key and passwordless sudo for /usr/bin/date for unattended startup."

  if ssh "${JETSON_USER}@${JETSON_HOST}" \
    "sudo -n /usr/bin/date -s '@${LOCAL_EPOCH}' && date -Ins && echo jetson_epoch=\$(date +%s)"; then
    echo "[OK] Jetson time synced without password."
  else
    echo "[ERROR] Jetson time differs by ${ABS_DIFF_BEFORE} seconds, but passwordless sudo failed." >&2
    echo "        Please manually sync Jetson time or configure passwordless sudo for /usr/bin/date." >&2
    echo "        Do NOT start Hesai driver with wrong Jetson time." >&2
    exit 2
  fi
fi

echo ""
echo "[2.5] Verify Jetson time after sync:"
LOCAL_EPOCH_AFTER="$(date +%s)"
JETSON_EPOCH_AFTER="$(
  ssh "${JETSON_USER}@${JETSON_HOST}" "date +%s" | tr -d '\r'
)"

echo "local_epoch_after=${LOCAL_EPOCH_AFTER}"
echo "jetson_epoch_after=${JETSON_EPOCH_AFTER}"

if ! [[ "${JETSON_EPOCH_AFTER}" =~ ^[0-9]+$ ]]; then
  echo "[ERROR] Could not read Jetson epoch after synchronization." >&2
  echo "        Do NOT start Hesai driver because /lidar_points timestamps may be wrong." >&2
  exit 2
fi

DIFF=$((LOCAL_EPOCH_AFTER - JETSON_EPOCH_AFTER))
if [ "${DIFF}" -lt 0 ]; then
  ABS_DIFF=$((-DIFF))
else
  ABS_DIFF="${DIFF}"
fi

echo "time_diff_sec=${ABS_DIFF}"

if [ "${ABS_DIFF}" -gt 3 ]; then
  echo "[ERROR] Jetson time is still not synchronized with local PC." >&2
  echo "        Difference is ${ABS_DIFF} seconds." >&2
  echo "        Do NOT start Hesai driver because /lidar_points timestamps will be wrong." >&2
  exit 2
fi

echo "[OK] Jetson time is synchronized with local PC."

echo ""
echo "[3] Start Hesai XT-16 driver:"
if ! ssh "${JETSON_USER}@${JETSON_HOST}" "
  set -e
  test -d '${HESAI_WS}'
  test -f '${REMOTE_START_SCRIPT}'
  bash '${REMOTE_START_SCRIPT}'
"; then
  echo "ERROR: XT-16 startup failed." >&2
  echo "The lidar driver was not started by this wrapper." >&2
  echo "Check SSH access and the Jetson-side control script." >&2
  exit 1
fi
