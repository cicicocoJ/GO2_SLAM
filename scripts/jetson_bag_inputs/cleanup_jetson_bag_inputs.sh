#!/usr/bin/env bash
set -euo pipefail

SELF_TEST=0
if [ "${1:-}" = "--self-test" ]; then
  SELF_TEST=1
fi

declare -A PROTECTED_PIDS=()

collect_ancestor_pids() {
  local pid="$$"

  while [ "${pid}" -gt 1 ] 2>/dev/null; do
    echo "${pid}"
    pid="$(ps -o ppid= -p "${pid}" 2>/dev/null | tr -d ' ')"
    [ -n "${pid}" ] || break
  done
}

init_protected_pids() {
  local pid
  while read -r pid; do
    [ -n "${pid}" ] || continue
    PROTECTED_PIDS["${pid}"]=1
  done < <(collect_ancestor_pids)
}

is_protected_pid() {
  local pid="$1"
  [ "${pid}" != "$$" ] || return 0
  [ "${pid}" != "${PPID}" ] || return 0
  [ -z "${PROTECTED_PIDS[${pid}]:-}" ] || return 0
  return 1
}

is_protected_cmdline() {
  local cmdline="$1"

  [[ "${cmdline}" != *"go2_xt16_bag_inputs.launch.py"* ]] || return 0
  [[ "${cmdline}" != *"sshd"* ]] || return 0
  [[ "${cmdline}" != *"_ros2_daemon"* ]] || return 0
  return 1
}

terminate_matching_processes() {
  local label="$1"
  local pattern="$2"
  local grace_sec="${3:-3}"

  local pid
  local cmdline
  local -a pids=()

  mapfile -t pids < <(pgrep -f -- "${pattern}" || true)

  for pid in "${pids[@]}"; do
    [ -n "${pid}" ] || continue
    [ -r "/proc/${pid}/cmdline" ] || continue

    cmdline="$(tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null || true)"
    [ -n "${cmdline}" ] || continue

    if is_protected_pid "${pid}"; then
      echo "[SKIP] Protected ancestor/current process: pid=${pid} ${cmdline}"
      continue
    fi

    if is_protected_cmdline "${cmdline}"; then
      echo "[SKIP] Protected process: pid=${pid} ${cmdline}"
      continue
    fi

    echo "[TERM] ${label}: pid=${pid} ${cmdline}"
    if [ "${SELF_TEST}" = "0" ]; then
      kill -TERM "${pid}" 2>/dev/null || true
    fi
  done

  sleep "${grace_sec}"

  for pid in "${pids[@]}"; do
    [ -n "${pid}" ] || continue
    [ -d "/proc/${pid}" ] || continue
    [ -r "/proc/${pid}/cmdline" ] || continue

    cmdline="$(tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null || true)"
    [ -n "${cmdline}" ] || continue

    if is_protected_pid "${pid}" || is_protected_cmdline "${cmdline}"; then
      continue
    fi

    echo "[KILL] ${label}: pid=${pid} ${cmdline}"
    if [ "${SELF_TEST}" = "0" ]; then
      kill -KILL "${pid}" 2>/dev/null || true
    fi
  done
}

print_remaining() {
  echo ""
  echo "===== Remaining Hesai driver ====="
  pgrep -af '(/hesai_ros_driver_node([[:space:]]|$)|ros2 run hesai_ros_driver hesai_ros_driver_node)' || true

  echo ""
  echo "===== Remaining IMU converter ====="
  pgrep -af '/lowstate_to_imu([[:space:]]|$)' || true

  echo ""
  echo "===== Remaining twist bridge executable ====="
  pgrep -af '(/go2_twist_bridge/twist_bridge([[:space:]]|$)|ros2 run go2_twist_bridge twist_bridge)' || true

  echo ""
  echo "===== Remaining lidar static TF ====="
  pgrep -af '/static_transform_publisher.*base_link.*hesai_lidar' || true

  echo ""
  echo "===== Remaining teleop keyboard ====="
  pgrep -af 'teleop_twist_keyboard/teleop_twist_keyboard' || true

  echo ""
  echo "===== Remaining rosbag record ====="
  pgrep -af 'ros2 bag record' || true
}

self_test() {
  echo "============================================================"
  echo " Cleanup rule self-test"
  echo "============================================================"

  local harmless_launch_cmd="/usr/bin/python3 /opt/ros/foxy/bin/ros2 launch go2_driver go2_xt16_bag_inputs.launch.py start_twist_bridge:=false"
  local real_bridge_wrapper="/usr/bin/python3 /opt/ros/foxy/bin/ros2 run go2_twist_bridge twist_bridge"
  local real_bridge_exec="/home/unitree/unitree-go2-slam-toolbox-main/install/go2_twist_bridge/lib/go2_twist_bridge/twist_bridge"

  if [[ "${harmless_launch_cmd}" =~ (ros2 run go2_twist_bridge twist_bridge|/go2_twist_bridge/twist_bridge([[:space:]]|$)) ]]; then
    echo "[FAIL] launch cmdline would be classified as twist bridge"
    return 1
  fi
  echo "[OK] launch cmdline with start_twist_bridge:=false is not classified as twist bridge"

  if [[ "${real_bridge_wrapper}" =~ (ros2 run go2_twist_bridge twist_bridge|/go2_twist_bridge/twist_bridge([[:space:]]|$)) ]]; then
    echo "[OK] ros2 run go2_twist_bridge twist_bridge is classified as twist bridge"
  else
    echo "[FAIL] twist bridge wrapper was not classified"
    return 1
  fi

  if [[ "${real_bridge_exec}" =~ (ros2 run go2_twist_bridge twist_bridge|/go2_twist_bridge/twist_bridge([[:space:]]|$)) ]]; then
    echo "[OK] go2_twist_bridge executable path is classified as twist bridge"
  else
    echo "[FAIL] twist bridge executable path was not classified"
    return 1
  fi
}

init_protected_pids

if [ "${SELF_TEST}" = "1" ]; then
  self_test
  exit $?
fi

echo "============================================================"
echo " Cleanup GO2 XT-16 bag input nodes"
echo "============================================================"

terminate_matching_processes \
  "Hesai driver" \
  '(/hesai_ros_driver_node([[:space:]]|$)|ros2 run hesai_ros_driver hesai_ros_driver_node)' \
  3

terminate_matching_processes \
  "IMU converter" \
  '/lowstate_to_imu([[:space:]]|$)' \
  3

terminate_matching_processes \
  "Twist bridge" \
  '(/go2_twist_bridge/twist_bridge([[:space:]]|$)|ros2 run go2_twist_bridge twist_bridge)' \
  3

terminate_matching_processes \
  "LiDAR static TF" \
  '/static_transform_publisher.*base_link.*hesai_lidar' \
  3

terminate_matching_processes \
  "Teleop keyboard" \
  'teleop_twist_keyboard/teleop_twist_keyboard' \
  3

terminate_matching_processes \
  "rosbag record" \
  'ros2 bag record' \
  3

print_remaining

echo ""
echo "[OK] Cleanup completed."
