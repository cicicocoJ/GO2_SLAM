#!/usr/bin/env bash
set -euo pipefail

JETSON_USER="${JETSON_USER:-unitree}"
JETSON_HOST="${JETSON_HOST:-192.168.123.18}"
MAX_TIME_DIFF_SEC="${MAX_TIME_DIFF_SEC:-0.30}"
MEASURE_COUNT="${MEASURE_COUNT:-5}"

REMOTE="${JETSON_USER}@${JETSON_HOST}"
SUDO_READY="0"
SUDO_PASSWORD=""

float_ok() {
  python3 - "$1" <<'PY'
import math
import sys
try:
    value = float(sys.argv[1])
except Exception:
    sys.exit(1)
sys.exit(0 if math.isfinite(value) else 1)
PY
}

int_ge() {
  python3 - "$1" "$2" <<'PY'
import sys
sys.exit(0 if int(sys.argv[1]) >= int(sys.argv[2]) else 1)
PY
}

abs_le() {
  python3 - "$1" "$2" <<'PY'
import sys
sys.exit(0 if abs(float(sys.argv[1])) <= float(sys.argv[2]) else 1)
PY
}

float_gt() {
  python3 - "$1" "$2" <<'PY'
import sys
sys.exit(0 if float(sys.argv[1]) > float(sys.argv[2]) else 1)
PY
}

median() {
  python3 - "$@" <<'PY'
import statistics
import sys
values = [float(v) for v in sys.argv[1:]]
print(f"{statistics.median(values):.9f}")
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

measure_offset() {
  local t0 remote_time t1
  t0="$(date +%s.%N)"
  remote_time="$(remote_cmd "date +%s.%N" | tr -d '\r')"
  t1="$(date +%s.%N)"

  if ! float_ok "${t0}" || ! float_ok "${remote_time}" || ! float_ok "${t1}"; then
    echo "[ERROR] Invalid time sample: t0=${t0} remote=${remote_time} t1=${t1}" >&2
    return 1
  fi

  python3 - "${t0}" "${remote_time}" "${t1}" <<'PY'
import sys
t0 = float(sys.argv[1])
remote = float(sys.argv[2])
t1 = float(sys.argv[3])
mid = (t0 + t1) / 2.0
offset = remote - mid
rtt = t1 - t0
print(f"{t0:.9f} {remote:.9f} {t1:.9f} {mid:.9f} {offset:.9f} {rtt:.9f}")
PY
}

write_marker() {
  local median_offset="$1"
  local median_rtt="$2"
  local threshold="$3"
  local iso_time
  iso_time="$(remote_cmd "date -Ins" | tr -d '\r')"

  ssh -o ConnectTimeout=5 "${REMOTE}" "cat > /tmp/go2_time_sync_ok" <<EOF
mode=laptop_ssh
synchronized_at=${iso_time}
threshold_sec=${threshold}
median_offset_sec=${median_offset}
median_rtt_sec=${median_rtt}
EOF
}

set_jetson_time_once() {
  local target_epoch
  target_epoch="$(date +%s.%N)"
  echo "target_epoch=${target_epoch}"
  remote_sudo "timedatectl set-ntp false >/dev/null 2>&1 || true"
  remote_sudo "/usr/bin/date -s '@${target_epoch}' >/dev/null"
}

collect_measurements() {
  OFFSETS=()
  ABS_OFFSETS=()
  RTTS=()

  for i in $(seq 1 "${MEASURE_COUNT}"); do
    read -r T0 REMOTE_TIME T1 MIDPOINT OFFSET RTT < <(measure_offset)
    OFFSET_ABS="$(python3 - "${OFFSET}" <<'PY'
import sys
print(f"{abs(float(sys.argv[1])):.9f}")
PY
)"
    OFFSETS+=("${OFFSET}")
    ABS_OFFSETS+=("${OFFSET_ABS}")
    RTTS+=("${RTT}")

    echo "sample=${i} laptop_t0=${T0} jetson_time=${REMOTE_TIME} laptop_t1=${T1}"
    echo "sample=${i} laptop_midpoint=${MIDPOINT} offset_sec=${OFFSET} offset_abs_sec=${OFFSET_ABS} ssh_rtt_sec=${RTT}"
  done

  MEDIAN_ABS_OFFSET="$(median "${ABS_OFFSETS[@]}")"
  MEDIAN_RTT="$(median "${RTTS[@]}")"
}

echo "============================================================"
echo " Sync Jetson time from laptop over SSH"
echo " Jetson: ${REMOTE}"
echo " Max diff: ${MAX_TIME_DIFF_SEC} sec"
echo " Measurement count: ${MEASURE_COUNT}"
echo "============================================================"

echo ""
echo "[1] Preflight checks"
remote_cmd "true" >/dev/null
remote_cmd "date +%s.%N" >/dev/null

LAPTOP_YEAR="$(date +%Y)"
if ! int_ge "${LAPTOP_YEAR}" 2025; then
  echo "[ERROR] Laptop year is ${LAPTOP_YEAR}; refusing to sync Jetson from an invalid laptop clock." >&2
  exit 2
fi

prepare_sudo

echo ""
echo "[2] Initial RTT midpoint measurements"
collect_measurements
echo "median_offset_abs_sec=${MEDIAN_ABS_OFFSET}"
echo "median_rtt_sec=${MEDIAN_RTT}"

if float_gt "${MEDIAN_RTT}" "0.15"; then
  echo "[WARN] SSH mode cannot reliably guarantee 50 ms synchronization."
fi

JETSON_YEAR="$(remote_cmd "date +%Y" | tr -d '\r')"
if int_ge "${JETSON_YEAR}" 2025 && abs_le "${MEDIAN_ABS_OFFSET}" "${MAX_TIME_DIFF_SEC}"; then
  write_marker "${MEDIAN_ABS_OFFSET}" "${MEDIAN_RTT}" "${MAX_TIME_DIFF_SEC}"
  echo "[OK] Jetson time is already acceptable for SSH-based laptop sync."
  exit 0
fi

echo ""
echo "[3] Main time set"
set_jetson_time_once
sleep 0.2

echo ""
echo "[4] Verify after main time set"
collect_measurements
echo "median_offset_abs_sec=${MEDIAN_ABS_OFFSET}"
echo "median_rtt_sec=${MEDIAN_RTT}"

if float_gt "${MEDIAN_RTT}" "0.15"; then
  echo "[WARN] SSH mode cannot reliably guarantee 50 ms synchronization."
fi

JETSON_YEAR="$(remote_cmd "date +%Y" | tr -d '\r')"
if ! int_ge "${JETSON_YEAR}" 2025 || ! abs_le "${MEDIAN_ABS_OFFSET}" "${MAX_TIME_DIFF_SEC}"; then
  echo ""
  echo "[5] Fallback retry"
  set_jetson_time_once
  sleep 0.2

  echo ""
  echo "[6] Verify after fallback retry"
  collect_measurements
  echo "median_offset_abs_sec=${MEDIAN_ABS_OFFSET}"
  echo "median_rtt_sec=${MEDIAN_RTT}"

  if float_gt "${MEDIAN_RTT}" "0.15"; then
    echo "[WARN] SSH mode cannot reliably guarantee 50 ms synchronization."
  fi
fi

JETSON_YEAR="$(remote_cmd "date +%Y" | tr -d '\r')"

echo ""
echo "[7] Final status"
echo "laptop_time=$(date -Ins)"
echo "jetson_time=$(remote_cmd "date -Ins" | tr -d '\r')"
echo "jetson_year=${JETSON_YEAR}"
echo "median_offset_abs_sec=${MEDIAN_ABS_OFFSET}"
echo "median_rtt_sec=${MEDIAN_RTT}"
echo "threshold_sec=${MAX_TIME_DIFF_SEC}"

if int_ge "${JETSON_YEAR}" 2025 && abs_le "${MEDIAN_ABS_OFFSET}" "${MAX_TIME_DIFF_SEC}"; then
  write_marker "${MEDIAN_ABS_OFFSET}" "${MEDIAN_RTT}" "${MAX_TIME_DIFF_SEC}"
  echo "[OK] Jetson time is acceptable for rosbag recording over SSH-based sync."
  exit 0
fi

remote_cmd "rm -f /tmp/go2_time_sync_ok" || true
echo "[ERROR] Jetson time sync failed." >&2
echo "[ERROR] Required: year >= 2025 and median offset <= ${MAX_TIME_DIFF_SEC} sec." >&2
exit 3
