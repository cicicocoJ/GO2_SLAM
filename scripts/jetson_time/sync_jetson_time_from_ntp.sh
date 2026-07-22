#!/usr/bin/env bash
set -euo pipefail

JETSON_USER="${JETSON_USER:-unitree}"
JETSON_HOST="${JETSON_HOST:-192.168.123.18}"
TIMEOUT_SEC="${TIMEOUT_SEC:-120}"

REMOTE="${JETSON_USER}@${JETSON_HOST}"
SUDO_READY="0"
SUDO_PASSWORD=""

int_ge() {
  python3 - "$1" "$2" <<'PY'
import sys
sys.exit(0 if int(sys.argv[1]) >= int(sys.argv[2]) else 1)
PY
}

remote_cmd() {
  ssh -o ConnectTimeout=5 "${REMOTE}" "$1"
}

prepare_sudo() {
  if remote_cmd "sudo -n true" >/dev/null 2>&1; then
    SUDO_READY="passwordless"
    return
  fi

  echo "Jetson sudo requires a password."
  read -r -s -p "Enter Jetson sudo password for ${REMOTE}: " SUDO_PASSWORD
  echo ""

  if printf '%s\n' "${SUDO_PASSWORD}" | ssh -o ConnectTimeout=5 "${REMOTE}" "sudo -S -p '' true" >/dev/null 2>&1; then
    SUDO_READY="password"
    return
  fi

  echo "[ERROR] Jetson sudo authentication failed." >&2
  exit 2
}

remote_sudo() {
  local cmd="$1"
  local quoted
  quoted="$(printf '%q' "${cmd}")"

  if [ "${SUDO_READY}" = "passwordless" ]; then
    ssh -o ConnectTimeout=5 "${REMOTE}" "sudo -n bash -lc ${quoted}"
  else
    printf '%s\n' "${SUDO_PASSWORD}" | \
      ssh -o ConnectTimeout=5 "${REMOTE}" "sudo -S -p '' bash -lc ${quoted}"
  fi
}

write_marker() {
  local iso_time
  iso_time="$(remote_cmd "date -Ins" | tr -d '\r')"

  ssh -o ConnectTimeout=5 "${REMOTE}" "cat > /tmp/go2_time_sync_ok" <<EOF
mode=ntp
synchronized_at=${iso_time}
ntp_synchronized=yes
EOF
}

echo "============================================================"
echo " Sync Jetson time from NTP"
echo " Jetson: ${REMOTE}"
echo " Timeout: ${TIMEOUT_SEC} sec"
echo "============================================================"

echo ""
echo "[1] Preflight checks"
remote_cmd "true" >/dev/null
remote_cmd "test -e /lib/systemd/system/systemd-timesyncd.service -o -e /usr/lib/systemd/system/systemd-timesyncd.service"
remote_cmd "ip route show default | grep -q '^default '"
prepare_sudo

echo ""
echo "[2] Enable and restart systemd-timesyncd"
remote_sudo "timedatectl set-ntp true"
remote_sudo "systemctl enable systemd-timesyncd >/dev/null"
remote_sudo "systemctl restart systemd-timesyncd"

echo ""
echo "[3] Wait for NTP synchronization"
for elapsed in $(seq 1 "${TIMEOUT_SEC}"); do
  NTP_SYNC="$(remote_cmd "timedatectl show -p NTPSynchronized --value" | tr -d '\r')"
  YEAR="$(remote_cmd "date +%Y" | tr -d '\r')"
  ISO_TIME="$(remote_cmd "date -Ins" | tr -d '\r')"

  echo "elapsed=${elapsed}s ntp_synchronized=${NTP_SYNC} year=${YEAR} jetson_time=${ISO_TIME}"

  if [ "${NTP_SYNC}" = "yes" ] && int_ge "${YEAR}" 2025; then
    write_marker
    echo "[OK] Jetson NTP synchronized successfully."
    exit 0
  fi

  sleep 1
done

remote_cmd "rm -f /tmp/go2_time_sync_ok" || true

echo "[ERROR] Jetson NTP synchronization timed out after ${TIMEOUT_SEC} sec." >&2
echo ""
echo "[DEBUG] ip route"
remote_cmd "ip route" || true
echo ""
echo "[DEBUG] timedatectl status"
remote_cmd "timedatectl status" || true
echo ""
echo "[DEBUG] systemctl status systemd-timesyncd"
remote_cmd "systemctl status systemd-timesyncd --no-pager" || true

exit 3
