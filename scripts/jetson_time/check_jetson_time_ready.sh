#!/usr/bin/env bash
set -euo pipefail

MARKER="/tmp/go2_time_sync_ok"

echo "============================================================"
echo " Check Jetson time readiness"
echo "============================================================"

YEAR="$(date +%Y)"

echo ""
echo "[1] Current Jetson time"
date -Ins
timedatectl status || true

echo ""
echo "[2] Time sync marker"
if [ -r "${MARKER}" ]; then
  cat "${MARKER}"
else
  echo "[ERROR] Missing readable marker: ${MARKER}" >&2
  echo "请先在笔记本运行以下两个脚本之一：" >&2
  echo "  scripts/jetson_time/sync_jetson_time_from_laptop.sh" >&2
  echo "  scripts/jetson_time/sync_jetson_time_from_ntp.sh" >&2
  exit 2
fi

if ! python3 - "${YEAR}" <<'PY'
import sys
sys.exit(0 if int(sys.argv[1]) >= 2025 else 1)
PY
then
  echo "[ERROR] Jetson year is invalid: ${YEAR}" >&2
  echo "请先在笔记本运行以下两个脚本之一：" >&2
  echo "  scripts/jetson_time/sync_jetson_time_from_laptop.sh" >&2
  echo "  scripts/jetson_time/sync_jetson_time_from_ntp.sh" >&2
  exit 2
fi

echo ""
echo "[OK] Jetson time is ready for GO2 XT-16 rosbag recording."
